"""Retrain with production settings, holding class weights and threshold fixed."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import torch
from torch import nn

from classifier import CLASSES, DATA_ROOT, DEFAULT_MODEL, Classifier, load_dataset, preprocessing
from improve_margin import features


def fit_head(x, labels, settings, weights):
    """Returns:
        nn.Linear: A freshly initialized head trained for the fixed update count.
    """
    torch.manual_seed(settings['seed'])
    head = nn.Linear(x.shape[1], len(CLASSES)).to(x.device)
    optimizer = torch.optim.AdamW(head.parameters(), lr=settings['learning_rate'],
                                  weight_decay=settings['weight_decay'])
    loss_fn = nn.CrossEntropyLoss(weight=weights,
                                 label_smoothing=settings['label_smoothing'])
    for _ in range(settings['epoch']):
        optimizer.zero_grad()
        loss = loss_fn(head(x), labels)
        loss.backward()
        optimizer.step()
    return head.eval()


@torch.inference_mode()
def predictions(head, values, dataset, threshold):
    """Returns:
        list: Per-image labels and scores at the unchanged production cutoff.
    """
    scores = head(values).softmax(1)[:, 0].cpu().tolist()
    return [dict(file=str(Path(path).resolve()), actual=CLASSES[label],
                 label='obstructed' if score >= threshold else 'unobstructed',
                 obstructed_score=score, threshold=threshold)
            for (path, label), score in zip(dataset.samples, scores)]


def counts(rows, threshold):
    """Returns:
        dict: Detection and false-alarm counts at a specified fixed cutoff.
    """
    positives = [r for r in rows if r['actual'] == 'obstructed']
    negatives = [r for r in rows if r['actual'] == 'unobstructed']
    return dict(threshold=threshold, obstructed_detected=sum(r['obstructed_score'] >= threshold for r in positives),
                obstructed_total=len(positives),
                false_alarms=sum(r['obstructed_score'] >= threshold for r in negatives),
                clear_total=len(negatives))


def main():
    """Reproduce the production head, then change only its training examples.

    Raises:
        ValueError: If baseline metadata, labels, split integrity, or reproduction fails.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--baseline-report', type=Path, default=DEFAULT_MODEL.with_name('model-report.json'))
    parser.add_argument('--data-root', type=Path, default=DATA_ROOT)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--device', choices=('cpu', 'mps'))
    args = parser.parse_args()
    torch.set_num_threads(2)
    device = args.device or ('mps' if torch.backends.mps.is_available() else 'cpu')
    output = args.output or args.data_root / 'FT_MOBILENET' / (datetime.now().strftime('%Y%m%d-%H%M%S') + '-fixed-production')
    settings = json.loads(args.baseline_report.read_text())
    digest = hashlib.sha256(args.baseline.read_bytes()).hexdigest()
    if digest != settings['model_sha256']:
        raise ValueError('Production report does not match the baseline weights')
    saved = torch.load(args.baseline, map_location='cpu', weights_only=True)
    threshold = saved['threshold']
    classifier = Classifier(args.baseline)
    model = classifier.model.to(device).eval()
    train = load_dataset(args.data_root / 'samples')
    valid = load_dataset(args.data_root / 'validation')
    train.transform = valid.transform = preprocessing(size=settings['size'], normalization=settings['normalization'])
    hashes = {hashlib.sha256(Path(p).read_bytes()).digest() for p, _ in train.samples}
    if any(hashlib.sha256(Path(p).read_bytes()).digest() in hashes for p, _ in valid.samples):
        raise ValueError('Training and validation images overlap')
    positions = {str(Path(p).resolve()): i for i, (p, _) in enumerate(train.samples)}
    old_indices = [positions[str(Path(p).resolve())] for p in settings['training_files']]
    old_labels = torch.tensor([train.samples[i][1] for i in old_indices], device=device)
    expected_labels = [CLASSES.index(Path(p).parent.name) for p in settings['training_files']]
    if old_labels.cpu().tolist() != expected_labels:
        raise ValueError('Original training labels changed; cannot reproduce the control')
    class_counts = torch.bincount(old_labels, minlength=2)
    weights = class_counts.sum() / (2 * class_counts.float())
    output.mkdir(parents=True, exist_ok=False)
    print('Extracting frozen production features on', device, flush=True)
    x, y = features(model, train)
    vx, vy = features(model, valid)
    original = predictions(model.classifier, vx, valid, threshold)
    index = torch.tensor(old_indices, device=device)
    reproduced = fit_head(x[index], old_labels, settings, weights)
    control = predictions(reproduced, vx, valid, threshold)
    difference = max(abs(a['obstructed_score'] - b['obstructed_score']) for a, b in zip(original, control))
    if difference > .0001:
        raise ValueError(f'Original training reproduction differs by {difference}; comparison stopped')
    head = fit_head(x, y, settings, weights)
    candidate = predictions(head, vx, valid, threshold)
    training = predictions(head, x, train, threshold)
    model.classifier.load_state_dict(head.state_dict())
    checkpoint = dict(saved)
    checkpoint['state_dict'] = {name: value.detach().cpu() for name, value in model.state_dict().items()}
    torch.save(checkpoint, output / 'model.pt')
    for name, rows in [('production-validation', original), ('control-validation', control),
                       ('validation', candidate), ('training', training)]:
        (output / (name + '-predictions.json')).write_text(json.dumps(rows, indent=2) + '\n')
    report = dict(device=device, baseline_sha256=digest, settings={key: settings[key] for key in
                  ('seed', 'learning_rate', 'weight_decay', 'label_smoothing', 'epoch', 'size', 'normalization', 'pooling')},
                  class_weights=weights.cpu().tolist(), class_weights_policy='Fixed numerical production weights, not recomputed for the new class ratio.',
                  training_counts={name: train.targets.count(i) for i, name in enumerate(CLASSES)},
                  original_training_counts=dict(zip(CLASSES, class_counts.cpu().tolist())),
                  threshold=threshold, control_max_score_difference=difference,
                  production=counts(original, threshold), candidate=counts(candidate, threshold),
                  production_at_half=counts(original, .5), candidate_at_half=counts(candidate, .5),
                  training=counts(training, threshold),
                  training_files=[str(Path(p).resolve()) for p, _ in train.samples],
                  validation_files=[str(Path(p).resolve()) for p, _ in valid.samples],
                  validation_use='Evaluation only in this run; no checkpoint or threshold selection. This validation set was used by earlier experiments.')
    (output / 'comparison.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: value for key, value in report.items() if not key.endswith('_files')}, indent=2), flush=True)
    print('Saved candidate:', output / 'model.pt', flush=True)


if __name__ == '__main__':
    main()
