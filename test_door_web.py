"""Live door status checks with no hardware or camera activity."""

from concurrent.futures import ThreadPoolExecutor
import json
import threading
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from door_web import start_server
from door_camera import CameraImages


class LiveDoorStatusTests(unittest.TestCase):
    def setUp(self):
        """Serve a fake controller with mutable movement and pause state."""
        self.door = SimpleNamespace(lock=False, open=True, closing_remaining=None,
                                    website_override=None, close_requested=False,
                                    schedule_description=lambda: "disabled")
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.images = CameraImages(directory.name)
        storage = patch("door_web.CameraImages", return_value=self.images)
        storage.start()
        self.addCleanup(storage.stop)
        self.server = start_server(self.door, host="127.0.0.1", port=0)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.base = "http://127.0.0.1:" + str(self.server.server_port)

    def test_recent_inferences_link_to_exact_images_and_keep_last_twenty(self):
        """Uploaded classifications retain their own score and image as newer ones arrive."""
        def classify(image):
            """Returns:
                dict: A deterministic fake classification based on the uploaded byte.
            """
            score = image[2] / 100
            return dict(model="SCNN", label="unobstructed", obstructed_score=score,
                        threshold=.5, clear_to_close=True)

        self.door.obstruction_checker = SimpleNamespace(inference_result=classify)
        filenames = []
        for index in range(21):
            request = Request(self.base + "/camera", data=b"\xff\xd8" + bytes([index]) + b"\xff\xd9",
                              headers={"Content-Type": "image/jpeg",
                                       "X-Captured-At": f"2026-10-13T12:00:{index:02d}+00:00"})
            with urlopen(request, timeout=2) as response:
                filenames.append(json.load(response)["filename"])
        with urlopen(self.base + "/inferences", timeout=2) as response:
            page = response.read().decode()
        self.assertNotIn(filenames[0], page)
        self.assertEqual(page.count('>View image</a>'), 20)
        self.assertLess(page.index(filenames[20]), page.index(filenames[1]))
        self.assertIn("0.200000", page)
        self.assertIn("unobstructed", page)
        with urlopen(self.base + "/camera/images/" + filenames[1], timeout=2) as response:
            self.assertEqual(response.read(), b"\xff\xd8\x01\xff\xd9")
        for filename in ("../door.py", "%2e%2e%2fdoor.py", "missing.jpg"):
            with self.assertRaises(HTTPError) as error:
                urlopen(self.base + "/camera/images/" + filename, timeout=2)
            self.assertEqual(error.exception.code, 404)

    def status(self):
        """Returns:
            dict: Fresh door status from the running HTTP server.
        """
        with urlopen(self.base + "/status", timeout=2) as response:
            self.assertEqual(response.headers["Cache-Control"], "no-store")
            return json.load(response)

    def test_status_tracks_pause_resume_and_completion(self):
        """Resuming motor movement must replace the paused label before travel finishes."""
        self.assertEqual(self.status()["state"], "Open")
        self.door.closing_remaining = 7.25
        self.assertEqual(self.status()["state"], "Closing paused: checking path")
        self.door.lock = True
        self.assertEqual(self.status()["state"], "Moving / settling")
        self.door.open = False
        self.door.closing_remaining = None
        self.assertEqual(self.status()["state"], "Moving / settling")
        self.door.lock = False
        self.assertEqual(self.status()["state"], "Closed")
        self.door.website_override = "open"
        self.assertEqual(self.status()["control"], "Website hold: open")

    def test_status_responds_while_close_request_waits_for_photo(self):
        """A blocked command must not block the independent status endpoint."""
        entered = threading.Event()
        release = threading.Event()

        def close_door(source):
            """Simulate waiting for a photo without operating hardware."""
            self.assertEqual(source, "website")
            self.door.closing_remaining = 7.25
            entered.set()
            release.wait(5)

        def request_close():
            """Returns:
                dict: Command response after the simulated photo wait ends.
            """
            request = Request(self.base + "/close", data=b"{}",
                              headers={"Content-Type": "application/json"})
            with urlopen(request, timeout=6) as response:
                return json.load(response)

        self.door.close_door = close_door
        with ThreadPoolExecutor(max_workers=1) as worker:
            pending = worker.submit(request_close)
            try:
                self.assertTrue(entered.wait(2))
                self.assertFalse(pending.done())
                self.assertEqual(self.status()["state"], "Closing paused: checking path")
                self.door.lock = True
                self.assertEqual(self.status()["state"], "Moving / settling")
            finally:
                release.set()
            pending.result(timeout=2)


if __name__ == "__main__":
    unittest.main()
