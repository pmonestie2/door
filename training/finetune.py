"""Continue training a saved MobileNet head on all current training images."""
import argparse
import json
from pathlib import Path

import torch
from torch import nn

from classifier import CLASSES, DATA_ROOT, Classifier, load_dataset, preprocessing
from improve_margin import features, measure
from retrain_fixed import counts, predictions


def calibrate(head, x, y, vx, vy):
    """Returns:
        dict: A cutoff preserving known obstruction recall and its error counts.
    """
    result = measure(head, x, y, vx, vy)
    with torch.inference_mode():
        training_scores = head(x).softmax(1)[:, 0]
        validation_scores = head(vx).softmax(1)[:, 0]
        cutoff = min(result['threshold'], float(training_scores[y == 0].min()) * .99)
        result.update(threshold=cutoff,
                      false_alarms=int((validation_scores[vy == 1] >= cutoff).sum()),
                      misses=int((validation_scores[vy == 0] < cutoff).sum()),
                      training_misses=int((training_scores[y == 0] < cutoff).sum()),
                      training_false_alarms=int((training_scores[y == 1] >= cutoff).sum()),
                      training_errors=int(((training_scores >= cutoff) != (y == 0)).sum()))
    return result


def main():
    """Fine-tune the existing head and save a separate recall-first candidate.

    Raises:
        ValueError: If training and validation overlap or parameters are invalid.
        FileExistsError: If the output directory already exists.
    """
    import hashlib
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--initial-checkpoint', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--data-root', type=Path, default=DATA_ROOT)
    parser.add_argument('--device', choices=('cpu', 'mps'), default='mps')
    parser.add_argument('--updates', type=int, default=50)
    parser.add_argument('--learning-rate', type=float, default=.0003)
    parser.add_argument('--positive-weight', type=float, default=74 / 9,
                        help='Keep the deployed head training loss ratio by default')
    args = parser.parse_args()
    if args.updates < 1 or args.learning_rate <= 0 or args.positive_weight <= 0:
        raise ValueError('Training settings must be positive')
    torch.set_num_threads(2)
    torch.manual_seed(7)
    saved = torch.load(args.initial_checkpoint, map_location='cpu', weights_only=True)
    classifier = Classifier(args.initial_checkpoint)
    model = classifier.model.to(args.device).eval()
    training = load_dataset(args.data_root / 'samples')
    validation = load_dataset(args.data_root / 'validation')
    training.transform = validation.transform = preprocessing(
        size=saved['input_size'], normalization=saved.get('normalization', 'rgb'))
    hashes = {hashlib.sha256(Path(p).read_bytes()).digest() for p, _ in training.samples}
    if any(hashlib.sha256(Path(p).read_bytes()).digest() in hashes for p, _ in validation.samples):
        raise ValueError('Training and validation images overlap')
    args.output.mkdir(parents=True, exist_ok=False)
    print('Extracting features on', args.device, flush=True)
    x, y = features(model, training)
    vx, vy = features(model, validation)
    head = model.classifier
    baseline_rows = predictions(head, vx, validation, saved['threshold'])
    (args.output / 'baseline-predictions.json').write_text(json.dumps(baseline_rows, indent=2) + '\n')
    baseline = counts(baseline_rows, saved['threshold'])
    print('Starting checkpoint:', baseline, flush=True)
    optimizer = torch.optim.AdamW(head.parameters(), lr=args.learning_rate, weight_decay=.1)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.updates, eta_min=args.learning_rate * .1)
    loss_fn = nn.CrossEntropyLoss(weight=torch.tensor([args.positive_weight, 1.], device=args.device),
                                  label_smoothing=.1)
    best_key = (float('inf'),) * 4
    history = []
    for step in range(args.updates + 1):
        if step:
            optimizer.zero_grad()
            loss = loss_fn(head(x), y)
            loss.backward()
            optimizer.step()
            scheduler.step()
        metrics = dict(calibrate(head, x, y, vx, vy), update=step)
        history.append(metrics)
        key = (metrics['misses'], metrics['false_alarms'],
               metrics['training_false_alarms'], -metrics['normalized_gap'])
        if key < best_key:
            best_key, selected = key, metrics
            checkpoint = dict(saved, threshold=metrics['threshold'],
                              state_dict={k: v.detach().cpu().clone() for k, v in model.state_dict().items()})
            torch.save(checkpoint, args.output / 'model.pt')
    final = Classifier(args.output / 'model.pt')
    report = dict(initial_checkpoint=str(args.initial_checkpoint.resolve()), baseline=baseline,
                  selected=selected, device=args.device, learning_rate=args.learning_rate,
                  weight_decay=.1, label_smoothing=.1, positive_weight=args.positive_weight,
                  updates=args.updates, validation_use='Threshold and checkpoint tuning; not independent testing.')
    for name, dataset in (('training', training), ('validation', validation)):
        rows = [dict(file=str(Path(path).resolve()), actual=CLASSES[label], **final.predict(path))
                for path, label in dataset.samples]
        (args.output / (name + '-predictions.json')).write_text(json.dumps(rows, indent=2) + '\n')
        report[name] = counts(rows, final.threshold)
    (args.output / 'history.json').write_text(json.dumps(history, indent=2) + '\n')
    (args.output / 'model.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2), flush=True)
    print('Saved candidate:', args.output / 'model.pt', flush=True)


if __name__ == '__main__':
    main()
