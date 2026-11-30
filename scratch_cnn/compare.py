"""Compare validation recall and threshold tradeoffs for scratch-CNN checkpoints."""
import argparse
import json
from pathlib import Path

import torch

from model import DATA_ROOT, Classifier


def compare(checkpoint, data_root=DATA_ROOT):
    """Returns:
        dict: Validation errors at 0.5 and at the highest full-recall threshold.
    """
    classifier = Classifier(checkpoint)
    rows = []
    for label in ('obstructed', 'unobstructed'):
        for path in sorted((data_root / 'validation' / label).iterdir()):
            if not path.name.startswith('.') and path.suffix.lower() in ('.jpg', '.jpeg', '.png'):
                rows.append(dict(file=path.name, actual=label,
                                 score=classifier.predict(path)['obstructed_score']))
    positives = [r['score'] for r in rows if r['actual'] == 'obstructed']
    negatives = [r['score'] for r in rows if r['actual'] == 'unobstructed']
    threshold = min(positives)
    return dict(checkpoint=str(checkpoint), obstructed_count=len(positives), clear_count=len(negatives),
                missed_at_half=sum(s < .5 for s in positives),
                false_alarms_at_half=sum(s >= .5 for s in negatives),
                full_recall_threshold=threshold,
                false_alarms_at_full_recall=sum(s >= threshold for s in negatives),
                separation_gap=threshold - max(negatives), predictions=rows)


def main():
    """Print validation comparisons; thresholds are tuned on this set, not tested independently."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoints', type=Path, nargs='+')
    parser.add_argument('--data-root', type=Path, default=DATA_ROOT)
    args = parser.parse_args()
    torch.set_num_threads(2)
    for checkpoint in args.checkpoints:
        result = compare(checkpoint, args.data_root)
        print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
