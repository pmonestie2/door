"""One thread-safe inference interface for the door's supported classifiers."""

from io import BytesIO
import math
from pathlib import Path
import threading


DIRECTORY = Path(__file__).resolve().parent
DEFAULT_MODEL = "SCNN"
MODEL_NAMES = ("FT_MOBILENET", "SCNN")
SELECTION_FILE = DIRECTORY / "selected-model.txt"


class ObstructionModel:
    def __init__(self, model_name=None, selection_file=SELECTION_FILE):
        """Use an explicit model or the saved selection, loading weights on first use.

        Raises:
            ValueError: If the selected model name is unsupported.
        """
        self._selection_file = Path(selection_file)
        if model_name is None:
            try:
                model_name = self._selection_file.read_text().strip()
            except FileNotFoundError:
                model_name = DEFAULT_MODEL
        self._validate_name(model_name)
        self._name = model_name
        self._classifier = None
        self._lock = threading.Lock()

    @staticmethod
    def _validate_name(name):
        """Reject unsupported model names before loading or saving anything.

        Raises:
            ValueError: If the name is not one of the supported models.
        """
        if name not in MODEL_NAMES:
            raise ValueError("Model must be FT_MOBILENET or SCNN")

    @staticmethod
    def _load_classifier(name):
        """Returns:
            Classifier: A CPU classifier with its checkpoint's preprocessing and cutoff.
        """
        import torch
        torch.set_num_threads(2)
        if name == "SCNN":
            from .scnn import Classifier
            return Classifier(DIRECTORY / "scnn.pt")
        from .inference import Classifier
        return Classifier(DIRECTORY / "model.pt")

    def _get_classifier(self):
        """Returns:
            Classifier: The cached active classifier; caller must hold the lock.
        """
        if self._classifier is None:
            self._classifier = self._load_classifier(self._name)
        return self._classifier

    @staticmethod
    def _validate_result(result):
        """Returns:
            dict: A finite, internally consistent prediction and closing decision.

        Raises:
            ValueError: If the score, cutoff, or label is invalid or inconsistent.
        """
        score, threshold = float(result["obstructed_score"]), float(result["threshold"])
        expected = "obstructed" if score >= threshold else "unobstructed"
        if (not math.isfinite(score) or not math.isfinite(threshold)
                or not 0 <= score <= 1 or not 0 < threshold < 1
                or result["label"] != expected):
            raise ValueError("Invalid obstruction model result")
        return dict(label=expected, obstructed_score=score, threshold=threshold,
                    clear_to_close=expected == "unobstructed")

    def predict(self, image):
        """Returns:
            dict: The active model's prediction, cutoff, name, and closing decision.

        Raises:
            ValueError: If image bytes or model output are invalid.
            OSError: If the checkpoint or image cannot be read.
        """
        if not image:
            raise ValueError("Cannot run inference without an image")
        with self._lock:
            result = self._validate_result(self._get_classifier().predict(BytesIO(image)))
            return dict(result, model=self._name)

    def _warm_classifier(self, classifier):
        """Exercise preprocessing and prediction without taking a phone photo."""
        from PIL import Image
        image = BytesIO()
        Image.new("RGB", (384, 384), (124, 116, 104)).save(image, format="JPEG")
        image.seek(0)
        self._validate_result(classifier.predict(image))

    def warm_up(self):
        """Load and warm the active classifier while serializing model access."""
        with self._lock:
            self._warm_classifier(self._get_classifier())

    def status(self):
        """Returns:
            dict: Active and available model names, readiness, and loaded cutoff.
        """
        with self._lock:
            return dict(model=self._name, available=list(MODEL_NAMES),
                        loaded=self._classifier is not None,
                        threshold=self._classifier.threshold if self._classifier is not None else None)

    def select(self, name):
        """Warm a replacement before saving and activating it for every subsequent check.

        Raises:
            ValueError: If the name, checkpoint, or warm-up result is invalid.
            OSError: If loading the model or saving the selection fails.
        """
        self._validate_name(name)
        with self._lock:
            if name == self._name and self._classifier is not None:
                return
            classifier = self._load_classifier(name)
            self._warm_classifier(classifier)
            temporary = self._selection_file.with_suffix(".tmp")
            temporary.write_text(name + "\n")
            temporary.replace(self._selection_file)
            self._name, self._classifier = name, classifier
