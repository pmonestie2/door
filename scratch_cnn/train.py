"""Train or fine-tune all CNN weights on the Mac; never deploy to the door."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import random

import torch
from torch import nn
from torch.utils.data import DataLoader
from torchvision.datasets import ImageFolder

from objectives import ObstructionLoss, full_recall_metrics
from model import CLASSES, DATA_ROOT, Classifier, Preprocess, ScratchCNN


def load_dataset(path, size, training=False, lighting="rgb"):
    """Returns:
        ImageFolder: Labeled images with deterministic class ordering.

    Raises:
        ValueError: If either expected class is absent or extra classes are present.
    """
    data = ImageFolder(path, transform=Preprocess(size, training, lighting=lighting),
                       is_valid_file=lambda name: not Path(name).name.startswith('.')
                       and Path(name).suffix.lower() in ('.jpg', '.jpeg', '.png'))
    if data.classes != CLASSES:
        raise ValueError(f'Expected exactly these class folders: {CLASSES}')
    return data


@torch.inference_mode()
def evaluate(model, loader, device, threshold):
    """Returns:
        dict: Unweighted loss, classification counts, and full-recall calibration.
    """
    model.eval()
    loss_sum = hits = misses = alarms = clears = 0
    all_logits, all_targets = [], []
    for images, labels in loader:
        targets = (labels == 0).float().to(device)
        logits = model(images.to(device))
        loss_sum += nn.functional.binary_cross_entropy_with_logits(logits, targets, reduction='sum').item()
        all_logits.append(logits.cpu())
        all_targets.append(targets.cpu())
        predicted = logits.sigmoid() >= threshold
        actual = targets.bool()
        hits += int((predicted & actual).sum())
        misses += int((~predicted & actual).sum())
        alarms += int((predicted & ~actual).sum())
        clears += int((~predicted & ~actual).sum())
    return dict(loss=loss_sum / len(loader.dataset), obstructed_detected=hits,
                obstructed_missed=misses, clear_false_alarm=alarms, clear_correct=clears,
                obstructed_recall=hits / (hits + misses),
                calibration=full_recall_metrics(torch.cat(all_logits), torch.cat(all_targets)))


def train(data_root, output, epochs=40, batch_size=8, learning_rate=.001,
          size=384, patience=8, threshold=.5, seed=42, device=None, pool_size=4,
          lighting='rgb', positive_weight_multiplier=1.0, loss_name='bce',
          selection='full_recall', lr_schedule='constant', initial_checkpoint=None):
    """Train every layer and select a separate candidate using the requested objective.

    Returns:
        Path: The best checkpoint in the new output directory.

    Raises:
        ValueError: If parameters or datasets are invalid or data splits overlap.
        FileExistsError: If the output directory already exists.
    """
    if (selection not in ("loss", "full_recall") or lr_schedule not in ("constant", "cosine")
            or pool_size not in (4, 8) or epochs < 1 or batch_size < 1 or size < 64 or patience < 1
            or learning_rate <= 0 or not 0 < threshold < 1
            or not 0 < positive_weight_multiplier < float("inf")):
        raise ValueError('Invalid training parameters')
    device = device or ("mps" if torch.backends.mps.is_available() else "cpu")
    random.seed(seed)
    torch.manual_seed(seed)
    torch.set_num_threads(2)
    training = load_dataset(data_root / 'samples', size, training=True, lighting=lighting)
    validation = load_dataset(data_root / 'validation', size, lighting=lighting)
    hashes = {hashlib.sha256(Path(path).read_bytes()).digest() for path, _ in training.samples}
    if any(hashlib.sha256(Path(path).read_bytes()).digest() in hashes for path, _ in validation.samples):
        raise ValueError('Training and validation contain identical images')
    counts = torch.bincount(torch.tensor(training.targets), minlength=2)
    output.mkdir(parents=True, exist_ok=False)
    loader = DataLoader(training, batch_size=batch_size, shuffle=True,
                        generator=torch.Generator().manual_seed(seed + 1))
    valid_loader = DataLoader(validation, batch_size=batch_size)
    training_eval_loader = DataLoader(
        load_dataset(data_root / "samples", size, lighting=lighting), batch_size=batch_size)
    initial = None
    if initial_checkpoint is not None:
        initial = torch.load(initial_checkpoint, map_location='cpu', weights_only=True)
        if (initial['architecture'] != 'scratch_cnn_v2' or initial['input_size'] != size
                or initial.get('pool_size', 4) != pool_size or initial.get('lighting', 'rgb') != lighting
                or initial['preprocessing'] != 'letterbox_imagenet_v2'):
            raise ValueError('Fine-tuning must preserve checkpoint architecture and preprocessing')
        model = Classifier(initial_checkpoint).model.to(device)
        threshold = initial['threshold']
    else:
        model = ScratchCNN(pool_size=pool_size).to(device)
    # Label 0 is obstructed: map it to the positive binary target, 1.
    positive_weight = float(counts[1] / counts[0]) * positive_weight_multiplier
    loss_fn = ObstructionLoss(positive_weight, loss_name).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=learning_rate)
    scheduler = None
    if lr_schedule == "cosine":
        scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
            optimizer, epochs, eta_min=learning_rate * .1)
    config = dict(initial_checkpoint=str(Path(initial_checkpoint).resolve()) if initial_checkpoint else None,
                  loss_name=loss_name, selection=selection, lr_schedule=lr_schedule,
                  positive_weight_multiplier=positive_weight_multiplier, positive_weight=positive_weight,
                  pool_size=pool_size, lighting=lighting, epochs=epochs, batch_size=batch_size, learning_rate=learning_rate,
                  input_size=size, patience=patience, threshold=threshold, seed=seed, device=device,
                  parameters=sum(p.numel() for p in model.parameters()),
                  training_counts=dict(zip(CLASSES, counts.tolist())),
                  training_files=[str(Path(p).resolve()) for p, _ in training.samples],
                  validation_files=[str(Path(p).resolve()) for p, _ in validation.samples])
    (output / 'config.json').write_text(json.dumps(config, indent=2) + '\n')
    print(f'Training {config["parameters"]:,} parameters on {device}: {config["training_counts"]}', flush=True)
    best_recall_key = (float('inf'),) * 3
    best_loss = float('inf')
    best_selection_key = (float('inf'), float('inf'))
    best_epoch = 0
    history = []
    checkpoint = output / 'best.pt'
    if initial is not None:
        baseline = evaluate(model, valid_loader, device, threshold)
        (output / 'baseline.json').write_text(json.dumps(baseline, indent=2) + '\n')
        print('Starting checkpoint:', json.dumps(baseline), flush=True)
        calibration = baseline['calibration']
        training_metrics = evaluate(model, training_eval_loader, device, calibration['threshold'])
        best_selection_key = ((training_metrics['obstructed_missed'], calibration['false_alarms'],
                               training_metrics['clear_false_alarm'], -calibration['normalized_gap'])
                              if selection == 'full_recall' else (baseline['loss'], 0))
        best_loss = baseline['loss']
        best_recall_key = (baseline['obstructed_missed'], baseline['clear_false_alarm'], baseline['loss'])
        torch.save(initial, output / 'best_loss.pt')
        torch.save(initial, output / 'best_recall.pt')
        selected = dict(initial, epoch=0, selection=selection)
        if selection == 'full_recall':
            selected['threshold'] = calibration['threshold']
        torch.save(selected, checkpoint)
    for epoch in range(1, epochs + 1):
        model.train()
        loss_sum = 0
        for images, labels in loader:
            targets = (labels == 0).float().to(device)
            optimizer.zero_grad()
            logits = model(images.to(device))
            loss = loss_fn(logits, targets)
            loss.backward()
            optimizer.step()
            loss_sum += loss.item() * len(labels)
        metrics = evaluate(model, valid_loader, device, threshold)
        row = dict(epoch=epoch, training_loss=loss_sum / len(training), validation=metrics)
        history.append(row)
        print(json.dumps(row), flush=True)
        saved = dict(architecture='scratch_cnn_v2', preprocessing='letterbox_imagenet_v2',
                     classes=CLASSES, input_size=size, threshold=threshold, epoch=epoch,
                     pool_size=pool_size, lighting=lighting,
                     state_dict={key: value.detach().cpu() for key, value in model.state_dict().items()})
        if metrics['loss'] < best_loss:
            best_loss = metrics['loss']
            torch.save(saved, output / 'best_loss.pt')
        calibration = metrics['calibration']
        training_metrics = evaluate(model, training_eval_loader, device, calibration['threshold'])
        row['training_evaluation'] = training_metrics
        selection_key = ((training_metrics['obstructed_missed'], calibration['false_alarms'],
                          training_metrics['clear_false_alarm'], -calibration['normalized_gap'])
                         if selection == 'full_recall' else (metrics['loss'], 0))
        if selection_key < best_selection_key:
            best_selection_key, best_epoch = selection_key, epoch
            selected_state = dict(saved)
            if selection == 'full_recall':
                selected_state['threshold'] = calibration['threshold']
            selected_state['selection'] = selection
            torch.save(selected_state, checkpoint)
        recall_key = (metrics['obstructed_missed'], metrics['clear_false_alarm'], metrics['loss'])
        if recall_key < best_recall_key:
            best_recall_key = recall_key
            torch.save(saved, output / 'best_recall.pt')
        (output / 'history.json').write_text(json.dumps(history, indent=2) + '\n')
        if scheduler is not None:
            scheduler.step()
        if epoch - best_epoch >= patience:
            print(f'Early stopping; best epoch was {best_epoch}', flush=True)
            break
    selected = Classifier(checkpoint)
    threshold = selected.threshold
    report = dict(best_epoch=best_epoch, threshold=threshold, selection=selection,
                  validation_use='Checkpoint and threshold selection on validation; not independent testing.')
    for name, folder in (('training', 'samples'), ('validation', 'validation')):
        dataset = load_dataset(data_root / folder, size, lighting=lighting)
        report[name] = evaluate(selected.model, DataLoader(dataset, batch_size=batch_size), 'cpu', threshold)
        predictions = [dict(file=str(Path(path).resolve()), actual=CLASSES[label], **selected.predict(path))
                       for path, label in dataset.samples]
        (output / f'{name}-predictions.json').write_text(json.dumps(predictions, indent=2) + '\n')
    (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'Saved candidate: {checkpoint}', flush=True)
    return checkpoint


def main():
    """Parse explicit training settings and create a separate experiment directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root', type=Path, default=DATA_ROOT)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--epochs', type=int, default=40)
    parser.add_argument('--batch-size', type=int, default=8)
    parser.add_argument('--learning-rate', type=float, default=.001)
    parser.add_argument('--size', type=int, default=384)
    parser.add_argument('--patience', type=int, default=8)
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--loss', choices=('bce', 'focal', 'asymmetric_focal', 'bce_rank', 'bce_smooth'), default='bce')
    parser.add_argument('--selection', choices=('loss', 'full_recall'), default='full_recall')
    parser.add_argument('--lr-schedule', choices=('constant', 'cosine'), default='constant')
    parser.add_argument('--positive-weight-multiplier', type=float, default=1.0)
    parser.add_argument('--pool-size', type=int, choices=(4, 8), default=4)
    parser.add_argument('--lighting', choices=('rgb', 'gray', 'local_gray'), default='rgb')
    parser.add_argument('--device', choices=('cpu', 'mps'), default=None)
    parser.add_argument('--initial-checkpoint', type=Path, help='Fine-tune this checkpoint instead of random initialization')
    args = parser.parse_args()
    output = args.output or args.data_root / 'scratch-cnn-runs' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    train(args.data_root, output, epochs=args.epochs, batch_size=args.batch_size,
          learning_rate=args.learning_rate, size=args.size, patience=args.patience,
          threshold=args.threshold, seed=args.seed, device=args.device,
          pool_size=args.pool_size, lighting=args.lighting,
          positive_weight_multiplier=args.positive_weight_multiplier,
          loss_name=args.loss, selection=args.selection, lr_schedule=args.lr_schedule,
          initial_checkpoint=args.initial_checkpoint)



if __name__ == '__main__':
    main()
