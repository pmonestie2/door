"""Run either obstruction model on a photo without changing the door's selection."""

import argparse
import json
from pathlib import Path

from .proxy import MODEL_NAMES, ObstructionModel


def main():
    """Print a prediction using the saved selection or an explicit model option."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--model", choices=MODEL_NAMES)
    args = parser.parse_args()
    print(json.dumps(ObstructionModel(model_name=args.model).predict(args.image.read_bytes())))


if __name__ == "__main__":
    main()
