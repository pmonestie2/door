"""Classify one image using a scratch-CNN checkpoint."""
import argparse
import json
import torch
from model import Classifier


def main():
    """Load the specified candidate and print its result without touching door control."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoint')
    parser.add_argument('image')
    args = parser.parse_args()
    torch.set_num_threads(2)
    print(json.dumps(Classifier(args.checkpoint).predict(args.image)))


if __name__ == '__main__':
    main()
