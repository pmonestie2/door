"""Remote settings validation and HTTP acknowledgement checks."""

import json
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from urllib.parse import urlencode
from types import SimpleNamespace
from unittest.mock import Mock, patch

from door_camera import CameraSettings
from door_web import start_server


class CameraSettingsTests(unittest.TestCase):
    def test_pi_flash_policy_reaches_push_settings_and_pull_commands(self):
        """Both phone modes receive the Pi's on/off choice, including explicit False."""
        for enabled in (False, True):
            with self.subTest(enabled=enabled), patch('door_web.CAMERA_FLASH_ENABLED', enabled):
                server = start_server(SimpleNamespace(), host='127.0.0.1', port=0)
                try:
                    base = 'http://127.0.0.1:' + str(server.server_port)
                    with urlopen(base + '/camera/settings', timeout=3) as response:
                        self.assertIs(json.load(response)['flash_enabled'], enabled)
                    request = Request(base + '/camera/capture', data=b'{}',
                                      headers={'Content-Type': 'application/json'})
                    with urlopen(request, timeout=3) as response:
                        request_id = json.load(response)['request_id']
                    with urlopen(base + '/camera/command', timeout=3) as response:
                        command = json.load(response)
                    self.assertEqual(command['request_id'], request_id)
                    self.assertIs(command['flash_enabled'], enabled)
                finally:
                    server.shutdown()
                    server.server_close()

    def test_diagnostics_remain_timestamped_when_an_old_app_reports(self):
        """An ordinary settings report must not make an old snapshot appear fresh."""
        settings = CameraSettings()
        snapshot = dict(active_mode="push", busy=True, capture_age_seconds=120,
                        recent_events="Started with Push", last_error="Upload failed")
        state = settings.exchange("push", 3, snapshot)
        received = state["diagnostics_received_at"]
        snapshot["busy"] = False
        settings.update("pull", 3)
        state = settings.exchange("pull", 3)
        self.assertTrue(state["diagnostics"]["busy"])
        self.assertEqual(state["diagnostics_received_at"], received)
        self.assertEqual(state["desired"]["mode"], "pull")
        for invalid in ([1], {"nested": {}}, {"value": float("inf")},
                        {"value": 10 ** 1000}, {"value": "x" * 8193}):
            with self.subTest(invalid=type(invalid).__name__), self.assertRaises(ValueError):
                settings.exchange("push", 3, invalid)
        self.assertEqual(settings.exchange()["actual"]["mode"], "pull")

    def test_heartbeat_and_fresh_status_accept_diagnostics_and_old_metrics(self):
        """Transport both diagnostic paths while retaining older phone compatibility."""
        server = start_server(SimpleNamespace(), host="127.0.0.1", port=0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = "http://127.0.0.1:" + str(server.server_port)
        diagnostics = dict(active_mode="pull", saved_mode="push", last_error="<camera failed>")
        query = urlencode(dict(mode="pull", interval_seconds=3,
                               diagnostics=json.dumps(diagnostics)))
        with urlopen(base + "/camera/settings?" + query, timeout=3) as response:
            self.assertEqual(json.load(response)["diagnostics"], diagnostics)
        with urlopen(base + "/camera/settings", timeout=3) as response:
            self.assertEqual(json.load(response)["diagnostics"], diagnostics)
        for include_diagnostics in (False, True):
            request = Request(base + "/phone/status/request", data=b"{}",
                              headers={"Content-Type": "application/json"})
            with urlopen(request, timeout=3) as response:
                request_id = json.load(response)["request_id"]
            with urlopen(base + "/camera/command", timeout=3) as response:
                self.assertEqual(json.load(response)["command"], "status")
            metrics = dict(app_cpu_percent=2.5, sample_ms=2000,
                           battery_temperature_c=20, battery_percent=100)
            if include_diagnostics:
                metrics["diagnostics"] = diagnostics
            request = Request(base + "/phone/status", data=json.dumps(
                dict(metrics, request_id=request_id)).encode(),
                headers={"Content-Type": "application/json"})
            with urlopen(request, timeout=3) as response:
                self.assertEqual(response.status, 201)
            with urlopen(base + "/camera/request?id=" + request_id, timeout=3) as response:
                self.assertEqual(json.load(response)["metrics"], metrics)

    def test_report_does_not_overwrite_queued_change(self):
        """Keep requested settings until the phone reports that they are applied."""
        settings = CameraSettings()
        self.assertIsNone(settings.exchange()['actual'])
        settings.update('push', 7)
        state = settings.exchange('pull', 10)
        self.assertEqual(state['desired'], dict(mode='push', interval_seconds=7))
        self.assertEqual(state['actual']['mode'], 'pull')
        state = settings.exchange('push', 7)
        self.assertEqual(state['actual'], state['desired'])
        self.assertIsNotNone(state['last_seen'])

    def test_invalid_settings_leave_previous_value(self):
        """Reject malformed input without changing the queued settings."""
        settings = CameraSettings()
        settings.update('pull', 10)
        for mode, interval in [('other', 10), ('push', 0), ('push', 61),
                               ('push', True), ('push', 1.5), ('push', '10')]:
            with self.subTest(mode=mode, interval=interval):
                with self.assertRaises(ValueError):
                    settings.update(mode, interval)
        self.assertEqual(settings.exchange()['desired'], dict(mode='pull', interval_seconds=10))

    def test_inference_api_returns_score_for_the_requested_check(self):
        """Serve detailed results and show no latest result before a check completes."""
        result = dict(label="obstructed", clear_to_close=False, obstructed_score=.91,
                      threshold=.81, checked_at="2026-10-06T18:00:00+00:00")
        checker = Mock()
        checker.check_photo.return_value = result
        checker.latest_result.return_value = None
        door = SimpleNamespace(lock=False, obstruction_checker=checker)
        server = start_server(door, host='127.0.0.1', port=0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = 'http://127.0.0.1:' + str(server.server_port)
        with urlopen(base + '/camera/inference/latest', timeout=3) as response:
            self.assertIsNone(json.load(response))
        request = Request(base + '/camera/inference', data=b'{}',
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=3) as response:
            self.assertEqual(json.load(response), dict(result, mock=False))
        checker.check_photo.assert_called_once_with()
        checker.latest_result.return_value = result
        with urlopen(base + '/camera/inference/latest', timeout=3) as response:
            self.assertEqual(json.load(response), result)
        checker.check_photo.side_effect = TimeoutError('phone offline')
        with self.assertRaises(HTTPError) as error:
            urlopen(request, timeout=3)
        self.assertEqual(error.exception.code, 503)
        error.exception.close()

    def test_web_controls_and_phone_report(self):
        """Exercise the homepage, settings update, acknowledgement, and rejection."""
        door = SimpleNamespace(lock=False, open=True, website_override=None, closing_remaining=None,
                               schedule_description=lambda: 'disabled',
                               force_close_door=Mock(), close_door=Mock(),
                               close_requested=False)
        server = start_server(door, host='127.0.0.1', port=0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = 'http://127.0.0.1:' + str(server.server_port)
        with urlopen(base, timeout=3) as response:
            page = response.read()
            self.assertIn(b'id="camera-settings"', page)
            self.assertIn(b'formaction="/force-close"', page)
        request = Request(base + '/force-close', data=b'{}',
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=3) as response:
            self.assertEqual(response.status, 200)
        door.force_close_door.assert_called_once_with()
        door.close_door.assert_not_called()
        request = Request(base + '/camera/settings', data=json.dumps(
            dict(mode='push', interval_seconds=7)).encode(),
            headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=3) as response:
            self.assertEqual(response.status, 202)
        with urlopen(base + '/camera/settings?mode=pull&interval_seconds=10', timeout=3) as response:
            state = json.load(response)
        self.assertEqual(state['desired']['mode'], 'push')
        self.assertEqual(state['actual']['mode'], 'pull')
        request = Request(base + '/camera/settings', data=b'{"mode":"push","interval_seconds":false}',
                          headers={'Content-Type': 'application/json'})
        with self.assertRaises(HTTPError) as error:
            urlopen(request, timeout=3)
        self.assertEqual(error.exception.code, 400)
        error.exception.close()


if __name__ == '__main__':
    unittest.main()
