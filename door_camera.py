"""Persistent storage for phone snapshots; independent of door control and inference."""

from datetime import datetime, timezone
from collections import deque
from copy import deepcopy
from pathlib import Path
import os
import math
import re
import time
import threading
import uuid

MAX_IMAGE_BYTES = 2 * 1024 * 1024
IMAGE_RETENTION_HOURS = 72
IMAGE_PURGE_INTERVAL = 60  # Seconds between age-based cleanup scans.
DEFAULT_DIRECTORY = Path(__file__).with_name("camera_images")
INFERENCE_HISTORY_LIMIT = 20


def validate_phone_diagnostics(value):
    """Returns:
        dict: A bounded copy of optional phone diagnostics from old or new apps.

    Raises:
        ValueError: If diagnostics contain excessive fields, nested data, or invalid scalars.
    """
    if not isinstance(value, dict) or len(value) > 48:
        raise ValueError("Invalid phone diagnostics")
    for key, item in value.items():
        if not isinstance(key, str) or len(key) > 64:
            raise ValueError("Invalid diagnostic field")
        if item is None or isinstance(item, bool):
            continue
        if isinstance(item, str) and len(item) <= 8192:
            continue
        if isinstance(item, (int, float)) and abs(item) <= 1e15 and math.isfinite(item):
            continue
        raise ValueError("Invalid diagnostic value")
    return dict(value)


class CameraImages:
    def __init__(self, directory=DEFAULT_DIRECTORY):
        """Configure JPEG storage; model scores are kept in memory, never sidecars."""
        self.directory = Path(directory)
        self.latest_metadata = None
        self.inference_history = deque(maxlen=INFERENCE_HISTORY_LIMIT)
        self.lock = threading.Lock()
        self._next_purge = 0
        self.restore_inferences()

    def restore_inferences(self):
        """Rebuild recent results from classified filenames; scores were not persisted."""
        results = []
        pattern = (r"cam_n5x_(\d{2}_\d{3}_\d{2}_\d{2}_\d{2})_"
                   r"(?:([A-Za-z0-9][A-Za-z0-9_-]{0,63})_)?(obs|clear)\.jpg")
        for path in self.directory.glob("*.jpg"):
            match = re.fullmatch(pattern, path.name)
            if match is None or path.is_symlink():
                continue
            try:
                received = path.stat().st_mtime
                captured = datetime.strptime(match[1], "%y_%j_%H_%M_%S").astimezone()
            except (FileNotFoundError, ValueError):
                continue
            if received < time.time() - IMAGE_RETENTION_HOURS * 3600:
                continue
            result = dict(filename=path.name, captured_at=captured.isoformat(),
                          inference=dict(model=match[2] or "Unknown", checked_at=None,
                                         label="obstructed" if match[3] == "obs" else "unobstructed",
                                         obstructed_score=None, threshold=None))
            results.append((received, path.name, result))
        results.sort(key=lambda item: (item[0], item[1]), reverse=True)
        self.inference_history.extend(item[2] for item in results[:INFERENCE_HISTORY_LIMIT])

    def save(self, image, captured_at, request_id=None):
        """Returns:
            dict: Temporary filename and UTC capture/receipt timestamps for an upload.

        Raises:
            ValueError: If the timestamp, request ID, or JPEG framing is invalid.
            OSError: If the image cannot be saved.
        """
        if not 4 <= len(image) <= MAX_IMAGE_BYTES or not (
                image.startswith(b"\xff\xd8") and image.endswith(b"\xff\xd9")):
            raise ValueError("Expected a JPEG no larger than 2 MiB")
        if request_id is not None and (len(request_id) != 32 or any(c not in "0123456789abcdef" for c in request_id)):
            raise ValueError("Invalid capture request ID")
        captured = datetime.fromisoformat(captured_at.replace("Z", "+00:00"))
        if captured.tzinfo is None:
            raise ValueError("Capture time must include a timezone")
        received = datetime.now(timezone.utc)
        name = uuid.uuid4().hex + ".jpg"
        metadata = dict(filename=name, captured_at=captured.astimezone(timezone.utc).isoformat(),
                        received_at=received.isoformat())
        if request_id is not None:
            metadata["request_id"] = request_id
        with self.lock:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory / name
            with path.open("xb") as output:
                output.write(image)
            os.utime(path, (received.timestamp(), received.timestamp()))
            self.latest_metadata = metadata
        return dict(metadata)

    def rename_classified(self, metadata, inference):
        """Rename a saved upload after classification, preserving its receipt time.

        Returns:
            dict: Final filename, timestamps, and this photo's inference result.

        Raises:
            ValueError: If the classification, model name, or path is invalid.
            OSError: If renaming the image fails.
        """
        labels = {"obstructed": "obs", "unobstructed": "clear"}
        if inference.get("label") not in labels:
            raise ValueError("Invalid image classification")
        model = inference.get("model")
        if not isinstance(model, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", model):
            raise ValueError("Invalid inference model name")
        original = metadata["filename"]
        if Path(original).name != original:
            raise ValueError("Invalid image filename")
        captured = datetime.fromisoformat(metadata["captured_at"]).astimezone()
        stem = captured.strftime("cam_n5x_%y_%j_%H_%M_%S")
        label = labels[inference["label"]]
        with self.lock:
            name = f"{stem}_{model}_{label}.jpg"
            target = self.directory / name
            if target.exists():
                raise FileExistsError(name)
            (self.directory / original).rename(target)
            result = dict(metadata, filename=name, inference=dict(inference))
            self.inference_history.appendleft(result)
            if self.latest_metadata is not None and self.latest_metadata["filename"] == original:
                self.latest_metadata = result
        return result

    def recent_inferences(self):
        """Returns:
            list[dict]: Recent classified uploads, newest first, including restored results.
        """
        with self.lock:
            return deepcopy(list(self.inference_history))

    def read_image(self, filename):
        """Returns:
            bytes: The requested stored JPEG.

        Raises:
            ValueError: If the name is not a plain JPEG filename.
            OSError: If the capture is missing or unreadable.
        """
        if not re.fullmatch(r"[A-Za-z0-9_-]+\.jpg", filename):
            raise ValueError("Invalid image filename")
        with self.lock:
            path = self.directory / filename
            if path.is_symlink():
                raise ValueError("Invalid image path")
            return path.read_bytes()

    def _images(self):
        """Returns:
            list[Path]: Capture JPEGs in legacy, temporary, or classified naming formats.
        """
        pattern = (r"(?:[0-9a-f]{32}|\d{8}T\d{12}Z_[0-9a-f]{8}|"
                   r"cam_n5x_\d{2}_\d{3}_\d{2}_\d{2}_\d{2}_"
                   r"(?:[A-Za-z0-9][A-Za-z0-9_-]{0,63}_)?(?:obs|clear))\.jpg")
        return [path for path in self.directory.glob("*.jpg") if re.fullmatch(pattern, path.name)]

    def prune(self):
        """Delete captures older than 72 hours by receipt mtime, at most once a minute."""
        with self.lock:
            if time.monotonic() < self._next_purge:
                return
            cutoff = time.time() - IMAGE_RETENTION_HOURS * 3600
            for path in self._images():
                try:
                    if path.stat().st_mtime < cutoff:
                        path.unlink()
                except FileNotFoundError:
                    pass  # A training-sample collection may move captures concurrently.
            self._next_purge = time.monotonic() + IMAGE_PURGE_INTERVAL

    def latest(self):
        """Returns:
            tuple[dict, bytes]: Latest JPEG and metadata, reconstructed by mtime after restart.

        Raises:
            FileNotFoundError: If no capture remains in storage.
        """
        with self.lock:
            metadata = self.latest_metadata
            if metadata is None or not (self.directory / metadata["filename"]).is_file():
                path = max(self._images(), key=lambda p: p.stat().st_mtime_ns, default=None)
                if path is None:
                    raise FileNotFoundError("No camera image received yet")
                received = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc)
                metadata = dict(filename=path.name, captured_at=None, received_at=received.isoformat())
                self.latest_metadata = metadata
            image = (self.directory / metadata["filename"]).read_bytes()
        return dict(metadata), image


class CameraCommands:
    def __init__(self, clock=None):
        """Track one outstanding capture and a bounded history of request results."""
        import time
        self.clock = time.monotonic if clock is None else clock
        self.condition = threading.Condition()
        self.requests = {}

    def _expire(self):
        """Mark unanswered requests as timed out; call while holding the condition."""
        for item in self.requests.values():
            if item["status"] in ("waiting", "capturing") and self.clock() >= item["deadline"]:
                item["status"] = "timed_out"

    def request_capture(self):
        """Returns:
            dict: A new request ID and waiting status, valid for thirty seconds.

        Raises:
            RuntimeError: If another capture is still outstanding.
        """
        return self._request("capture")

    def request_status(self):
        """Returns:
            dict: An on-demand phone status request, without taking a photo.

        Raises:
            RuntimeError: If another phone request is outstanding.
        """
        return self._request("status")

    def _request(self, command):
        """Returns:
            dict: A queued command and its request ID.

        Raises:
            RuntimeError: If another phone request is outstanding.
        """
        with self.condition:
            self._expire()
            if any(item["status"] in ("waiting", "capturing") for item in self.requests.values()):
                raise RuntimeError("A camera request is already pending")
            request_id = uuid.uuid4().hex
            item = dict(request_id=request_id, command=command, status="waiting", deadline=self.clock() + 30)
            self.requests[request_id] = item
            while len(self.requests) > 100:
                del self.requests[next(iter(self.requests))]
            self.condition.notify_all()
            return dict(request_id=request_id, status="waiting")

    def wait_for_command(self, timeout=20, disconnected=None):
        """Returns:
            dict or None: One unclaimed capture command, or None after the wait expires.
        """
        import time
        stop = time.monotonic() + timeout
        with self.condition:
            while True:
                if disconnected is not None and disconnected():
                    return None
                self._expire()
                for item in self.requests.values():
                    if item["status"] == "waiting":
                        item["status"] = "capturing"
                        return dict(command=item["command"], request_id=item["request_id"])
                remaining = stop - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(min(remaining, 1))

    def complete(self, request_id, metadata):
        """Match a saved photo to its active request; expired requests remain timed out."""
        with self.condition:
            self._expire()
            item = self.requests.get(request_id)
            if item is not None and item["status"] == "capturing" and item["command"] == "capture":
                item.update(status="complete", image=metadata)

    def fail(self, request_id, error):
        """Fail an active capture immediately if saving or classifying its upload fails."""
        with self.condition:
            self._expire()
            item = self.requests.get(request_id)
            if item is not None and item["status"] == "capturing" and item["command"] == "capture":
                item.update(status="failed", error=str(error))

    def complete_status(self, request_id, metrics):
        """Accept fresh metrics only for an active status request.

        Raises:
            ValueError: If the request is unknown, expired, or not a status request.
        """
        with self.condition:
            self._expire()
            item = self.requests.get(request_id)
            if not item or item["status"] != "capturing" or item["command"] != "status":
                raise ValueError("No active phone status request")
            item.update(status="complete", metrics=metrics,
                        received_at=datetime.now(timezone.utc).isoformat())

    def status(self, request_id):
        """Returns:
            dict or None: A request's status and matching image metadata, if known.
        """
        with self.condition:
            self._expire()
            item = self.requests.get(request_id)
            return {key: value for key, value in item.items() if key != "deadline"} if item else None


class CameraSettings:
    def __init__(self, flash_enabled=True):
        """Keep desired settings and the phone's latest acknowledgement in memory."""
        self.lock = threading.Lock()
        self.desired = None
        self.actual = None
        self.last_seen = None
        self.diagnostics = None
        self.diagnostics_received_at = None
        self.flash_enabled = flash_enabled

    def exchange(self, mode=None, interval_seconds=None, diagnostics=None):
        """Returns:
            dict: Desired settings, reported settings, and the phone's last contact.

        Raises:
            ValueError: If reported settings are invalid.
        """
        if diagnostics is not None:
            diagnostics = validate_phone_diagnostics(diagnostics)
            if mode is None:
                raise ValueError("Diagnostics require reported phone settings")
        with self.lock:
            if mode is not None:
                self.validate(mode, interval_seconds)
                self.actual = dict(mode=mode, interval_seconds=interval_seconds)
                self.last_seen = datetime.now(timezone.utc).isoformat()
            if diagnostics is not None:
                self.diagnostics = diagnostics
                self.diagnostics_received_at = self.last_seen
            return dict(desired=self.desired, actual=self.actual, last_seen=self.last_seen,
                        diagnostics=deepcopy(self.diagnostics),
                        diagnostics_received_at=self.diagnostics_received_at,
                        flash_enabled=self.flash_enabled)

    @staticmethod
    def validate(mode, interval_seconds):
        """Reject unsupported modes and intervals.

        Raises:
            ValueError: If mode or interval is invalid.
        """
        if mode not in ("push", "pull") or type(interval_seconds) is not int or not 1 <= interval_seconds <= 60:
            raise ValueError("Choose push or pull and an integer interval from 1 to 60 seconds")

    def update(self, mode, interval_seconds):
        """Queue settings until the running Android app acknowledges them.

        Raises:
            ValueError: If mode or interval is invalid.
        """
        self.validate(mode, interval_seconds)
        with self.lock:
            self.desired = dict(mode=mode, interval_seconds=interval_seconds)
