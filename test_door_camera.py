"""Image storage checks; no hardware or web-server tests."""

from pathlib import Path
from datetime import datetime
import os
import time
import tempfile
import unittest
from unittest.mock import patch

from door_camera import CameraImages, CameraCommands, MAX_IMAGE_BYTES


class CameraImagesTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name) / "images"
        self.storage = CameraImages(self.directory)
        # Framing checks do not claim to decode JPEGs.
        self.image = b"\xff\xd8example\xff\xd9"

    def test_latest_survives_restart_without_json_files(self):
        saved = self.storage.save(self.image, "2026-10-05T08:00:00-07:00")
        metadata, image = CameraImages(self.directory).latest()
        self.assertEqual(image, self.image)
        self.assertEqual(metadata["filename"], saved["filename"])
        self.assertEqual(metadata["received_at"], saved["received_at"])
        self.assertIsNone(metadata["captured_at"])
        self.assertEqual(self.storage.latest()[0]["captured_at"], "2026-10-05T15:00:00+00:00")

    def test_history_restores_twenty_classifications_without_inventing_scores(self):
        """Restart recovers newest classified images, excluding temporary uploads."""
        from door_ui import inference_history_page

        self.directory.mkdir()
        for index in range(22):
            path = self.directory / f"cam_n5x_26_289_12_00_{index:02d}_FT_MOBILENET_obs.jpg"
            path.write_bytes(self.image)
            os.utime(path, (time.time() - 100 + index, time.time() - 100 + index))
        (self.directory / ('a' * 32 + '.jpg')).write_bytes(self.image)
        restored = CameraImages(self.directory)
        results = restored.recent_inferences()
        self.assertEqual(len(results), 20)
        self.assertIn('_21_', results[0]['filename'])
        self.assertIn('_02_', results[-1]['filename'])
        self.assertEqual(results[0]['inference']['model'], 'FT_MOBILENET')
        self.assertEqual(results[0]['inference']['label'], 'obstructed')
        self.assertIsNone(results[0]['inference']['obstructed_score'])
        self.assertIsNone(results[0]['inference']['threshold'])
        self.assertEqual(restored.read_image(results[0]['filename']), self.image)
        page = inference_history_page(results)
        self.assertEqual(page.count('<img '), 20)
        self.assertIn('Unavailable', page)
        self.assertIn('(captured)', page)
        self.assertEqual(list(self.directory.glob("*.json")), [])

    def test_push_preserves_recent_images_without_sidecars(self):
        names = [self.storage.save(self.image, "2026-10-05T15:00:00Z")["filename"]
                 for _ in range(7)]
        for name in names:
            self.assertTrue((self.directory / name).exists())
            self.assertFalse((self.directory / name).with_suffix(".json").exists())
        self.assertEqual(len(list(self.directory.glob("*.jpg"))), 7)
        self.assertEqual(self.storage.latest()[0]["filename"], names[-1])

    @patch("door_camera.IMAGE_RETENTION_HOURS", 72)
    def test_expiry_uses_receipt_age_for_all_capture_names(self):
        """Expire push, pull, pending, and legacy JPEGs while preserving unrelated files."""
        self.directory.mkdir()
        old_names = ["cam_n5x_26_276_10_00_00_clear.jpg", "a" * 32 + ".jpg",
                     "20261003T100000000000Z_aaaaaaaa.jpg",
                     "cam_n5x_26_276_10_00_00_FT_MOBILENET_clear.jpg",
                     "cam_n5x_26_276_10_00_01_SCNN_obs.jpg"]
        for name in old_names + ["reference.jpg", "cam_n5x_26_280_10_00_00_obs.jpg"]:
            path = self.directory / name
            path.write_bytes(self.image)
            age = 73 * 3600 if name != "cam_n5x_26_280_10_00_00_obs.jpg" else 71 * 3600
            os.utime(path, (time.time()-age, time.time()-age))
        self.storage.prune()
        for name in old_names:
            self.assertFalse((self.directory / name).exists())
        self.assertTrue((self.directory / "reference.jpg").exists())
        self.assertTrue((self.directory / "cam_n5x_26_280_10_00_00_obs.jpg").exists())

    def test_classification_renames_and_preserves_upload_order(self):
        """Preserve every image and handle classifications finishing out of order."""
        captured = "2026-10-07T09:00:00+00:00"
        first = self.storage.save(self.image, captured)
        second = self.storage.save(self.image, "2026-10-07T09:00:01+00:00")
        inference = dict(model="FT_MOBILENET", label="unobstructed", obstructed_score=.1, threshold=.9)
        newer = self.storage.rename_classified(second, inference)
        older = self.storage.rename_classified(first, inference)
        stem = datetime.fromisoformat(captured).astimezone().strftime("cam_n5x_%y_%j_%H_%M_%S")
        self.assertEqual(newer["filename"], stem[:-2] + "01_FT_MOBILENET_clear.jpg")
        self.assertEqual(older["filename"], stem + "_FT_MOBILENET_clear.jpg")
        self.assertEqual(self.storage.latest()[0]["filename"], newer["filename"])
        self.assertEqual(CameraImages(self.directory).latest()[0]["filename"], newer["filename"])
        self.assertEqual(len(list(self.directory.glob("*.jpg"))), 2)
        self.assertFalse((self.directory / first["filename"]).exists())
        self.assertEqual(list(self.directory.glob("*.json")), [])

    def test_model_name_comes_from_this_images_inference(self):
        """Name each image with its own model, including when classifiers differ."""
        captured = "2026-10-07T09:00:00+00:00"
        for model, label, suffix in (("SCNN", "obstructed", "obs"),
                                     ("FT_MOBILENET", "unobstructed", "clear")):
            with self.subTest(model=model):
                saved = self.storage.save(self.image, captured)
                renamed = self.storage.rename_classified(saved, dict(model=model, label=label))
                self.assertTrue(renamed["filename"].endswith(f"_{model}_{suffix}.jpg"))
                self.assertEqual(CameraImages(self.directory).latest()[0]["filename"], renamed["filename"])

    def test_invalid_model_keeps_original_image(self):
        """Reject missing or unsafe model names without moving the saved upload."""
        saved = self.storage.save(self.image, "2026-10-07T09:00:00+00:00")
        for model in (None, "", "../SCNN", "model/name", 42):
            with self.subTest(model=model), self.assertRaises(ValueError):
                self.storage.rename_classified(saved, dict(model=model, label="obstructed"))
        self.assertTrue((self.directory / saved["filename"]).exists())

    def test_rejects_bad_images_and_capture_times(self):
        for image, captured in ((b"not JPEG", "2026-10-05T15:00:00Z"),
                                (self.image, "invalid"),
                                (self.image, "2026-10-05T15:00:00"),
                                (b"\xff\xd8" + b"x" * MAX_IMAGE_BYTES + b"\xff\xd9",
                                 "2026-10-05T15:00:00Z")):
            with self.subTest(captured=captured, length=len(image)):
                with self.assertRaises(ValueError):
                    self.storage.save(image, captured)
        self.assertFalse(self.directory.exists())

    def test_no_latest_before_first_upload(self):
        with self.assertRaises(FileNotFoundError):
            self.storage.latest()


class CameraCommandTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.commands = CameraCommands(clock=lambda: self.now)

    def test_command_is_claimed_once_and_matched_to_uploaded_image(self):
        request = self.commands.request_capture()
        command = self.commands.wait_for_command(timeout=0)
        self.assertEqual(command["request_id"], request["request_id"])
        self.assertIsNone(self.commands.wait_for_command(timeout=0))
        self.commands.complete("wrong-id", {"filename": "wrong.jpg"})
        self.assertEqual(self.commands.status(request["request_id"])["status"], "capturing")
        self.commands.complete(request["request_id"], {"filename": "right.jpg"})
        result = self.commands.status(request["request_id"])
        self.assertEqual(result["status"], "complete")
        self.assertEqual(result["image"]["filename"], "right.jpg")

    def test_failed_classification_releases_pending_capture(self):
        """A failed upload reports its error and allows a new request immediately."""
        request = self.commands.request_capture()
        self.commands.wait_for_command(timeout=0)
        self.commands.fail(request["request_id"], "inference unavailable")
        self.assertEqual(self.commands.status(request["request_id"])["status"], "failed")
        self.assertNotEqual(self.commands.request_capture()["request_id"], request["request_id"])

    def test_duplicate_request_is_rejected_until_timeout(self):
        request = self.commands.request_capture()
        with self.assertRaises(RuntimeError):
            self.commands.request_capture()
        self.now = 30
        self.assertEqual(self.commands.status(request["request_id"])["status"], "timed_out")
        self.assertIsNone(self.commands.wait_for_command(timeout=0))
        self.assertNotEqual(self.commands.request_capture()["request_id"], request["request_id"])

    def test_late_photo_does_not_complete_expired_request(self):
        request = self.commands.request_capture()
        self.commands.wait_for_command(timeout=0)
        self.now = 31
        self.commands.complete(request["request_id"], {"filename": "late.jpg"})
        self.assertEqual(self.commands.status(request["request_id"])["status"], "timed_out")

    def test_disconnected_phone_does_not_claim_command(self):
        request = self.commands.request_capture()
        self.assertIsNone(self.commands.wait_for_command(timeout=0, disconnected=lambda: True))
        self.assertEqual(self.commands.status(request["request_id"])["status"], "waiting")
        self.assertEqual(self.commands.wait_for_command(timeout=0)["request_id"], request["request_id"])

    def test_waiting_phone_wakes_for_new_command(self):
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=1) as pool:
            waiting = pool.submit(self.commands.wait_for_command, 2)
            request = self.commands.request_capture()
            self.assertEqual(waiting.result(timeout=3)["request_id"], request["request_id"])
