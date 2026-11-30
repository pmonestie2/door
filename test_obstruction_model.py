"""Model selection, persistence, and failure handling without loading torch."""

from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from obstruction_model.proxy import ObstructionModel


class ModelSelectionTests(unittest.TestCase):
    def setUp(self):
        """Isolate saved selections and replace weight loading with small fakes."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.selection = Path(temporary.name) / "selection.txt"
        self.proxy = ObstructionModel(model_name="FT_MOBILENET", selection_file=self.selection)
        self.mobile = Mock(threshold=.9)
        self.mobile.predict.return_value = dict(label="unobstructed", obstructed_score=.1, threshold=.9)
        self.scnn = Mock(threshold=.57)
        self.scnn.predict.return_value = dict(label="obstructed", obstructed_score=.8, threshold=.57)
        loader = patch.object(self.proxy, "_load_classifier", side_effect=
                              lambda name: self.scnn if name == "SCNN" else self.mobile)
        self.load = loader.start()
        self.addCleanup(loader.stop)

    def test_default_is_scnn_without_saved_selection(self):
        """Use SCNN when no explicit or persisted model has been selected."""
        self.assertEqual(ObstructionModel(selection_file=self.selection).status()["model"], "SCNN")

    def test_switch_use_matching_model_and_cutoff(self):
        """Switching changes both inference and its reported model and threshold."""
        self.assertEqual(self.proxy.status()["model"], "FT_MOBILENET")
        self.assertTrue(self.proxy.predict(b"photo")["clear_to_close"])
        self.proxy.select("SCNN")
        result = self.proxy.predict(b"photo")
        self.assertEqual(result["model"], "SCNN")
        self.assertEqual(result["threshold"], .57)
        self.assertFalse(result["clear_to_close"])
        self.assertEqual(self.selection.read_text(), "SCNN\n")
        self.assertEqual(ObstructionModel(selection_file=self.selection).status()["model"], "SCNN")
        self.proxy.select("FT_MOBILENET")
        self.assertEqual(self.selection.read_text(), "FT_MOBILENET\n")

    def test_explicit_option_does_not_change_saved_selection(self):
        """A one-off command-line choice must not change the controller's setting."""
        self.selection.write_text("FT_MOBILENET\n")
        selected = ObstructionModel(model_name="SCNN", selection_file=self.selection)
        self.assertEqual(selected.status()["model"], "SCNN")
        self.assertEqual(self.selection.read_text(), "FT_MOBILENET\n")

    def test_failed_warmup_keeps_previous_model_and_selection(self):
        """Loading alone is insufficient; a broken replacement never becomes active."""
        self.proxy.select("FT_MOBILENET")
        self.scnn.predict.side_effect = RuntimeError("bad checkpoint")
        with self.assertRaisesRegex(RuntimeError, "bad checkpoint"):
            self.proxy.select("SCNN")
        self.assertEqual(self.selection.read_text(), "FT_MOBILENET\n")
        self.assertTrue(self.proxy.predict(b"photo")["clear_to_close"])
        self.assertEqual(self.proxy.status()["model"], "FT_MOBILENET")

    def test_failed_save_keeps_previous_model(self):
        """Persistence failures must not silently activate the new model."""
        self.proxy.predict(b"photo")
        with patch.object(Path, "replace", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                self.proxy.select("SCNN")
        self.assertEqual(self.proxy.predict(b"photo")["model"], "FT_MOBILENET")

    def test_invalid_selection_does_not_load_weights(self):
        """Only the two declared model names may be selected."""
        for name in (None, "unknown", "../../other.pt", []):
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.proxy.select(name)
        self.load.assert_not_called()

    def test_invalid_output_never_allows_closing(self):
        """Reject nonfinite or contradictory results from either classifier."""
        for score, threshold, label in ((float("nan"), .9, "unobstructed"),
                                        (.95, .9, "unobstructed"), (.1, 0, "unobstructed")):
            self.mobile.predict.return_value = dict(label=label, obstructed_score=score, threshold=threshold)
            with self.subTest(score=score), self.assertRaises(ValueError):
                self.proxy.predict(b"photo")

    def test_switch_waits_for_inflight_prediction(self):
        """An in-flight result retains its original model identity during a switch."""
        entered, release, selected = threading.Event(), threading.Event(), threading.Event()
        results = []

        def predict(image):
            """Returns:
                dict: The old model's result after the test releases inference.
            """
            entered.set()
            release.wait(2)
            return dict(label="unobstructed", obstructed_score=.1, threshold=.9)

        def select():
            """Switch only after the prediction releases the model lock."""
            self.proxy.select("SCNN")
            selected.set()

        self.mobile.predict.side_effect = predict
        prediction = threading.Thread(target=lambda: results.append(self.proxy.predict(b"photo")))
        switch = threading.Thread(target=select)
        prediction.start()
        self.assertTrue(entered.wait(1))
        switch.start()
        try:
            self.assertFalse(selected.wait(.03))
        finally:
            release.set()
            prediction.join(2)
            switch.join(2)
        self.assertTrue(selected.is_set())
        self.assertEqual(results[0]["model"], "FT_MOBILENET")
        self.assertEqual(self.proxy.predict(b"photo")["model"], "SCNN")
