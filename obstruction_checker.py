"""Check a fresh phone photo with the trained obstruction classifier."""

import threading
import time

from pull_photo import pull_photo
from obstruction_model.proxy import ObstructionModel


CLOSE_CHECK_TIMEOUT = 40


class ObstructionChecker:
    def __init__(self, log_message=print):
        """Initialize model state and start warming the model in a background thread."""
        self.log = log_message
        self.inference = ObstructionModel()
        self._check_lock = threading.Lock()
        self._check_thread = None
        self._last_result = None
        threading.Thread(target=self.warm_up, name="model-warmup", daemon=True).start()

    def select_model(self, name):
        """Warm and activate a model for website checks and automatic closing.

        Raises:
            ValueError: If the model or its warm-up result is invalid.
            OSError: If loading the model or saving the selection fails.
        """
        self.inference.select(name)
        self.log("obstruction model selected: %s" % name)

    def run_inference(self, image):
        """Returns:
            bool: Whether the image is classified as unobstructed.

        Raises:
            ValueError: If the image or model result is invalid.
            OSError: If the model or image cannot be read.
        """
        return self.inference_result(image)["clear_to_close"]

    def inference_result(self, image):
        """Returns:
            dict: Classification, obstruction score, threshold, and closing decision.

        Raises:
            ValueError: If no image bytes were supplied or the model output is invalid.
            OSError: If the model or image cannot be read.
        """
        result = self.inference.predict(image)
        self.log("inference: model=%s result=%s score=%.6f threshold=%.6f" %
                 (result["model"], result["label"], result["obstructed_score"], result["threshold"]))
        return result

    def warm_up(self):
        """Warm the inference proxy in the background; log readiness or failure."""
        started = time.monotonic()
        self.log("warming up obstruction model")
        try:
            self.inference.warm_up()
        except Exception as error:
            self.log("model warm-up failed: %s" % error)
            return
        self.log("obstruction model %s loaded in %.1f seconds" %
                 (self.inference.status()["model"], time.monotonic() - started))

    def close_check_via_pic(self, timeout=CLOSE_CHECK_TIMEOUT):
        """Returns:
            bool: Whether a fresh photo check completed and allows closing.

        Raises:
            TimeoutError: If the check exceeds its deadline or another check is running.
            ValueError: If the image or model result is invalid.
            OSError: If capture or inference fails.
        """
        return self.check_photo(timeout=timeout)["clear_to_close"] is True

    def latest_result(self):
        """Returns:
            dict or None: Latest completed check, excluding warm-up and timed-out results.
        """
        with self._check_lock:
            return dict(self._last_result) if self._last_result is not None else None

    def check_photo(self, timeout=CLOSE_CHECK_TIMEOUT):
        """Bound the whole capture/inference wait and discard results after timeout.

        Returns:
            dict: This fresh check's score, threshold, decision, and completion time.

        Raises:
            TimeoutError: If the deadline expires or a previous timed-out check still runs.
            ValueError: If the timeout is not positive or the image is invalid.
            OSError: If capture or inference fails.
        """
        if timeout <= 0:
            raise ValueError("Check timeout must be positive")
        with self._check_lock:
            if self._check_thread is not None and self._check_thread.is_alive():
                raise TimeoutError("Previous photo/inference check is still running; keeping door open")
            completed = threading.Event()
            result = {}

            def check():
                """Store this attempt's result without operating the door."""
                try:
                    result["inference"] = self._request_classified_photo()
                except Exception as error:
                    result["error"] = error
                finally:
                    completed.set()

            self._check_thread = threading.Thread(target=check, name="close-photo-check", daemon=True)
            self._check_thread.start()
        if not completed.wait(timeout):
            raise TimeoutError("Photo/inference check timed out after %.1f seconds; keeping door open" % timeout)
        if "error" in result:
            raise result["error"]
        inference = dict(result["inference"])
        with self._check_lock:
            if self._last_result is None or inference["checked_at"] >= self._last_result["checked_at"]:
                self._last_result = inference
        return dict(inference)

    def _request_classified_photo(self):
        """Request a photo and reuse the classification performed by its upload handler.

        Returns:
            dict: Classification details and completion time for the requested image.

        Raises:
            TimeoutError: If the phone does not supply the requested photo in time.
            OSError: If the server or saved photo cannot be accessed.
            ValueError: If the response or image is invalid.
            KeyError: If the response lacks a completed classification.
        """
        metadata = pull_photo()
        return dict(metadata["inference"])
