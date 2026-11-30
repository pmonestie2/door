"""Training imports for the shared scratch-CNN architecture and preprocessing."""
from pathlib import Path
import sys

# Support the existing direct-script training commands as well as package imports.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from obstruction_model.scnn import CLASSES, Classifier, Preprocess, ScratchCNN

DATA_ROOT = Path.home() / "Documents/code/CATDOOR_TRAINING"
