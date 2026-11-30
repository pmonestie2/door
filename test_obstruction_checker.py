"""Fresh-photo selection and classifier integration tests without a phone."""

import threading
import unittest
from unittest.mock import Mock, patch

import obstruction_checker


class InferenceTests(unittest.TestCase):
    def setUp(self):
        """Use an isolated checker and logger without loading real weights."""
        warmup_patch = patch("obstruction_checker.threading.Thread.start")
        warmup_patch.start()
        self.addCleanup(warmup_patch.stop)
        self.log = Mock()
        self.checker = obstruction_checker.ObstructionChecker(log_message=self.log)
        self.checker.inference = obstruction_checker.ObstructionModel(model_name="FT_MOBILENET")
        warmup_patch.stop()

    def test_reuses_requested_upload_classification_without_running_it_twice(self):
        """A closing check consumes only its requested upload's completed inference."""
        result = dict(label="obstructed", obstructed_score=.9, threshold=.8,
                      clear_to_close=False, checked_at="2026-10-07T09:00:00+00:00")
        with patch.object(obstruction_checker, "pull_photo", return_value={
                "filename": "cam_n5x_26_280_02_00_00_obs.jpg", "inference": result}) as capture, \
                patch.object(self.checker, "inference_result") as inference:
            self.assertFalse(self.checker.close_check_via_pic())
            capture.assert_called_once_with()
            inference.assert_not_called()
            latest = self.checker.latest_result()
            self.assertEqual(latest, result)
            latest["obstructed_score"] = 0
            self.assertEqual(self.checker.latest_result()["obstructed_score"], .9)

    def test_unclassified_upload_cannot_allow_closing(self):
        """A saved filename alone is insufficient evidence to close."""
        with patch.object(obstruction_checker, "pull_photo", return_value={"filename": "pending.jpg"}):
            with self.assertRaises(KeyError):
                self.checker.close_check_via_pic()

    def test_timeout_discards_late_result_and_allows_fresh_retry(self):
        """A stalled check returns promptly without stacking workers or using late success."""
        release = threading.Event()
        started = threading.Event()

        def stalled_check():
            """Returns:
                dict: A late success after the test releases the stalled worker.
            """
            started.set()
            release.wait(2)
            return {"clear_to_close": True, "checked_at": "2026-10-06T18:00:00+00:00"}

        with patch.object(self.checker, "_request_classified_photo", side_effect=stalled_check) as capture:
            try:
                with self.assertRaisesRegex(TimeoutError, "timed out"):
                    self.checker.close_check_via_pic(timeout=0.02)
                self.assertTrue(started.is_set())
                with self.assertRaisesRegex(TimeoutError, "still running"):
                    self.checker.close_check_via_pic(timeout=0.02)
                self.assertEqual(capture.call_count, 1)
            finally:
                release.set()
                self.checker._check_thread.join(2)
        self.assertIsNone(self.checker.latest_result())
        with patch.object(self.checker, "_request_classified_photo", return_value={
                "clear_to_close": False, "checked_at": "2026-10-06T18:01:00+00:00"}) as capture:
            self.assertFalse(self.checker.close_check_via_pic(timeout=1))
            capture.assert_called_once_with()

    def test_capture_failure_does_not_run_inference(self):
        """Missing captures cannot fall back to an old photo."""
        with patch.object(obstruction_checker, "pull_photo", side_effect=TimeoutError), \
                patch.object(self.checker, "inference_result") as inference:
            with self.assertRaises(TimeoutError):
                self.checker.close_check_via_pic()
            inference.assert_not_called()

    def test_only_unobstructed_model_result_allows_closing(self):
        """Pass the requested bytes to the model and reject obstructions or unknown labels."""
        for label in ("obstructed", "unobstructed", "unknown"):
            with self.subTest(label=label), patch.object(self.checker.inference, "_get_classifier") as get_model:
                get_model.return_value.predict.return_value = {"label": label, "obstructed_score": 0.05 if label == "unobstructed" else 0.25, "threshold": 0.15}
                if label == "unknown":
                    with self.assertRaises(ValueError):
                        self.checker.run_inference(b"photo")
                else:
                    self.assertEqual(self.checker.run_inference(b"photo"), label == "unobstructed")
                image = get_model.return_value.predict.call_args.args[0]
                self.assertEqual(image.getvalue(), b"photo")

    def test_nonfinite_score_is_rejected(self):
        """Do not publish invalid scores or allow closing from invalid model output."""
        with patch.object(self.checker.inference, "_get_classifier") as get_model:
            get_model.return_value.predict.return_value = {
                "label": "unobstructed", "obstructed_score": float("nan"), "threshold": .8}
            with self.assertRaises(ValueError):
                self.checker.inference_result(b"photo")

    def test_empty_input_does_not_load_model(self):
        """Reject empty data before loading the classifier."""
        with patch.object(self.checker.inference, "_get_classifier") as get_model:
            with self.assertRaises(ValueError):
                self.checker.run_inference(b"")
            get_model.assert_not_called()

    def test_model_failure_propagates_to_closing_guard(self):
        """A failed prediction must not allow closing."""
        with patch.object(self.checker.inference, "_get_classifier") as get_model:
            get_model.return_value.predict.side_effect = OSError("unreadable image")
            with self.assertRaises(OSError):
                self.checker.run_inference(b"bad image")

    def test_warmup_and_inference_reuse_model_and_logger(self):
        """Warm-up and later checks share the instance model without loading another."""
        model = Mock()
        model.predict.return_value = {'label': 'unobstructed', 'obstructed_score': .1, 'threshold': .8}
        model.threshold = .8
        self.checker.inference._classifier = model
        self.checker.warm_up()
        self.assertTrue(self.checker.run_inference(b'photo'))
        self.assertEqual(model.predict.call_count, 2)
        self.log.assert_any_call('warming up obstruction model')
        self.log.assert_any_call('inference: model=FT_MOBILENET result=unobstructed score=0.100000 threshold=0.800000')

    def test_constructor_starts_background_warmup(self):
        """Construction schedules warm-up on a daemon thread."""
        with patch.object(obstruction_checker.threading, 'Thread') as thread:
            checker = obstruction_checker.ObstructionChecker(log_message=self.log)
        thread.assert_called_once_with(target=checker.warm_up, name='model-warmup', daemon=True)
        thread.return_value.start.assert_called_once_with()
