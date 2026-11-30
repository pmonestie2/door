"""Hardware-free regression tests. Run: python3 -m unittest discover -s door -v."""

from types import SimpleNamespace
from pathlib import Path
import subprocess
import sys
import time
import unittest
from unittest.mock import Mock, call, patch

import numpy as np

import door


class StopLoop(BaseException):
    """End an infinite controller loop without invoking its error handler."""


class ControllerTests(unittest.TestCase):
    def setUp(self):
        """Use fake hardware and explicit timings independent of deployment settings."""
        warmup_patch = patch("obstruction_checker.threading.Thread.start")
        warmup_patch.start()
        self.addCleanup(warmup_patch.stop)
        self.module = door
        timings = patch.multiple(door, OPEN_MIN_TIME=12.5, CLOSE_CHECK_INTERVAL=0,
                                 CLOSE_CHECK_RETRY_DELAY=2,
                                 CLOSING_MOTOR_TIME=19.75, CLOSING_PAUSE_AFTER=2.25)
        timings.start()
        self.addCleanup(timings.stop)
        self.now = 1000.0
        self.clock = SimpleNamespace(
            time=lambda: self.now, monotonic=lambda: self.now, sleep=Mock(side_effect=self.advance),
            localtime=time.gmtime)
        self.exit_process = Mock(side_effect=StopLoop)
        self.gpio = SimpleNamespace(OUT=0, setup=Mock(), output=Mock())
        self.module.type_to_logtime.clear()
        log_patch = patch.object(door, "log")
        log_patch.start()
        self.addCleanup(log_patch.stop)

    def advance(self, seconds):
        """Advance the fake clock without waiting."""
        self.now += seconds

    def test_import_has_no_hardware_or_logging_side_effects(self):
        result = subprocess.run(
            [sys.executable, "-B", "-c", """
import signal
import sys
previous_handler = signal.getsignal(signal.SIGHUP)
import door
assert door.log_file is None
assert signal.getsignal(signal.SIGHUP) == previous_handler
assert not {'board', 'adafruit_mlx90393', 'RPi.GPIO'} & sys.modules.keys()
"""], cwd=Path(__file__).parent, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_sensor_reads_from_supplied_reader(self):
        reader = Mock(return_value=(12, 34, 56))
        sensor = self.module.Sensor(on_magnet_detected=Mock(), read_magnetic=reader)
        sensor.read_sensor()
        reader.assert_called_once_with()
        sample = sensor.value_lookback[-1]
        self.assertEqual((sample.x, sample.y, sample.z), (12, 34, 56))

    def test_on_magnet_detected_opens_its_door(self):
        controller = self.make_door()
        controller.sensor.on_magnet_detected()
        self.assertTrue(controller.open)
        self.assertEqual(controller.motor.trig.call_args_list,
                         [call(True), call(False)])

    def make_door(self, keep_open_start="00:00", keep_open_end="00:00"):
        """Returns:
            Door: A controller with fake hardware and the given daily keep-open range.
        """
        sensor = self.make_sensor()
        sensor.force_calibration = Mock()
        controller = self.module.Door(sensor=sensor, motor=Mock(), direction=Mock(),
                                clock=self.clock, exit_process=self.exit_process,
                                keep_open_start=keep_open_start,
                                keep_open_end=keep_open_end)
        check_patch = patch.object(controller.obstruction_checker, "close_check_via_pic", return_value=True)
        check_patch.start()
        self.addCleanup(check_patch.stop)
        return controller

    def test_close_checks_photo_before_motor_including_website_and_force(self):
        """Every closing path must receive a clear result before running the motor."""
        for source, force in (("automatic", False), ("website", False),
                              ("automatic", True)):
            with self.subTest(source=source, force=force):
                controller = self.make_door()
                controller.open = True
                controller.open_time = self.now - 100
                events = Mock()
                events.attach_mock(controller.obstruction_checker.close_check_via_pic, "check")
                events.attach_mock(controller.motor, "motor")
                controller.close_door(source=source, force=force)
                self.assertEqual(events.mock_calls,
                                 [call.check(), call.motor.trig(True), call.motor.trig(False)])

    def test_website_force_close_skips_inference_and_clears_hold(self):
        """Force close works despite an unavailable phone and the retry cooldown."""
        controller = self.make_door()
        controller.open = True
        controller.website_override = "open"
        controller.next_close_check = self.now + 100
        controller.obstruction_checker.close_check_via_pic.side_effect = TimeoutError("phone offline")
        controller.force_close_door()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.assertFalse(controller.open)
        self.assertIsNone(controller.website_override)
        self.assertFalse(controller.close_requested)
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])
        controller.open_door_from_magnet()
        self.assertTrue(controller.open)

    def test_force_close_does_not_queue_while_movement_locked(self):
        """A busy door ignores force close without changing its hold or moving."""
        controller = self.make_door()
        controller.open = True
        controller.website_override = "open"
        controller.movement_lock.acquire()
        try:
            controller.force_close_door()
        finally:
            controller.movement_lock.release()
        controller.motor.trig.assert_not_called()
        self.assertEqual(controller.website_override, "open")

    def test_startup_lowers_without_camera_check(self):
        """Homing establishes closed state even when the camera is unavailable."""
        controller = self.make_door()
        controller.obstruction_checker.close_check_via_pic.side_effect = TimeoutError("phone offline")
        controller.home_door()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.assertFalse(controller.open)
        self.assertEqual(controller.motor.trig.call_args_list,
                         [call(True), call(False)])

    def test_failed_check_keeps_open_and_retries_with_another_photo(self):
        """A failed check keeps the motor off and errors respect the configured retry delay."""
        for result in (False, None, TimeoutError("phone offline"), RuntimeError("model failed")):
            with self.subTest(result=result):
                controller = self.make_door()
                controller.open = True
                controller.open_time = self.now - 100
                controller.obstruction_checker.close_check_via_pic.side_effect = [result, True, True]
                controller.close_door()
                controller.motor.trig.assert_not_called()
                self.assertTrue(controller.open)
                if isinstance(result, Exception):
                    controller.close_door()
                    self.assertEqual(controller.obstruction_checker.close_check_via_pic.call_count, 1)
                    self.advance(self.module.CLOSE_CHECK_RETRY_DELAY)
                controller.close_door()
                self.assertAlmostEqual(
                    controller.closing_remaining,
                    self.module.CLOSING_MOTOR_TIME - self.module.CLOSING_PAUSE_AFTER)
                controller.close_door()
                self.assertFalse(controller.open)
                self.assertEqual(controller.obstruction_checker.close_check_via_pic.call_count, 3)

    def test_open_deadline_forces_close_despite_missing_phone_and_cooldown(self):
        """At fifteen minutes, automatic closing bypasses retries and both photo checks."""
        controller = self.make_door()
        controller.open_door()
        controller.motor.reset_mock()
        controller.obstruction_checker.close_check_via_pic.side_effect = TimeoutError("phone offline")
        controller.sensor.magnet = True
        self.advance(self.module.MAX_OPEN_TIME - 1)
        controller.update_door_state()
        controller.motor.trig.assert_not_called()
        controller.obstruction_checker.close_check_via_pic.assert_called_once_with(timeout=1)
        self.advance(1)
        controller.update_door_state()
        self.assertFalse(controller.open)
        self.assertIsNone(controller.open_deadline)
        self.assertIsNone(controller.closing_remaining)
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])
        self.clock.sleep.assert_any_call(self.module.CLOSING_MOTOR_TIME)
        self.module.log.assert_any_call("CLOSE source=open_timeout")

    def test_obstruction_and_sensor_activity_cannot_extend_automatic_deadline(self):
        """The hard deadline also applies when the model keeps reporting obstruction."""
        controller = self.make_door()
        controller.open_door()
        controller.sensor.magnet = True
        controller.obstruction_checker.close_check_via_pic.return_value = False
        controller.motor.reset_mock()
        self.advance(self.module.MAX_OPEN_TIME - 10)
        controller.update_door_state()
        controller.motor.trig.assert_not_called()
        self.advance(10)
        controller.update_door_state()
        self.assertFalse(controller.open)
        self.assertEqual(controller.obstruction_checker.close_check_via_pic.call_count, 1)

    def test_wall_clock_changes_do_not_move_automatic_deadline(self):
        """A wall-clock correction must not prolong or prematurely trigger the timeout."""
        controller = self.make_door()
        controller.open_door()
        deadline = controller.open_deadline
        controller.motor.reset_mock()
        controller.obstruction_checker.close_check_via_pic.side_effect = TimeoutError("offline")
        self.clock.time = lambda: self.now + 86400
        self.advance(10)
        controller.update_door_state()
        controller.motor.trig.assert_not_called()
        self.clock.time = lambda: self.now - 86400
        self.now = deadline
        controller.update_door_state()
        self.assertFalse(controller.open)

    def test_check_crossing_deadline_closes_immediately_for_any_result(self):
        """A pending check cannot add its own forty-second wait after the deadline."""
        for outcome in (True, False, TimeoutError("phone offline")):
            with self.subTest(outcome=outcome):
                controller = self.make_door()
                controller.open_door()
                controller.motor.reset_mock()
                self.advance(self.module.MAX_OPEN_TIME - 3)

                def finish_check(timeout):
                    """Returns:
                        bool: The simulated result when the remaining wait expires.

                    Raises:
                        TimeoutError: When the phone does not respond.
                    """
                    self.assertEqual(timeout, 3)
                    self.advance(timeout)
                    if isinstance(outcome, Exception):
                        raise outcome
                    return outcome

                controller.obstruction_checker.close_check_via_pic.side_effect = finish_check
                controller.update_door_state()
                self.assertFalse(controller.open)
                self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])

    def test_open_deadline_resumes_only_remaining_paused_motor_time(self):
        """Timeout completes a partial close without repeating the initial lowering stage."""
        controller = self.make_door()
        controller.open_door()
        self.advance(controller.open_min_time + 1)
        controller.update_door_state()
        remaining = controller.closing_remaining
        self.assertIsNotNone(remaining)
        controller.motor.reset_mock()
        controller.obstruction_checker.close_check_via_pic.reset_mock()
        self.now = controller.open_deadline
        controller.update_door_state()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.clock.sleep.assert_any_call(remaining)
        self.assertFalse(controller.open)
        self.assertIsNone(controller.closing_remaining)

    def test_reopening_starts_a_new_monotonic_deadline(self):
        """Repeated sensor events cannot extend a cycle; a real reopening starts a new one."""
        controller = self.make_door()
        controller.open_door()
        first_deadline = controller.open_deadline
        self.advance(100)
        controller.open_door_from_magnet()
        self.assertEqual(controller.open_deadline, first_deadline)
        controller.force_close_door()
        self.assertIsNone(controller.open_deadline)
        controller.open_door_from_magnet()
        self.assertEqual(controller.open_deadline, self.now + self.module.MAX_OPEN_TIME)

    def test_deliberate_hold_and_schedule_keep_their_existing_behavior(self):
        """Intentional keep-open periods remain exempt from the automatic timeout."""
        controller = self.make_door()
        controller.open_door(source="website")
        self.advance(self.module.MAX_OPEN_TIME + 1)
        controller.motor.reset_mock()
        controller.update_door_state()
        self.assertTrue(controller.open)
        controller.motor.trig.assert_not_called()
        controller.close_door(source="website")
        self.assertIsNotNone(controller.open_deadline)
        self.assertGreater(controller.open_deadline, self.now)

        self.now = 9 * 3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open_door(source="schedule")
        self.advance(self.module.MAX_OPEN_TIME + 1)
        controller.motor.reset_mock()
        controller.update_door_state()
        controller.motor.trig.assert_not_called()
        self.now = 18 * 3600
        controller.obstruction_checker.close_check_via_pic.side_effect = TimeoutError("phone offline")
        controller.update_door_state()
        self.assertEqual(controller.open_deadline, self.now + self.module.MAX_OPEN_TIME)

    def test_sensor_activity_during_capture_prevents_automatic_close(self):
        """Recheck sensors after waiting for the phone."""
        controller = self.make_door()
        controller.open = True

        def capture():
            """Returns:
                bool: A clear image after a new magnet event.
            """
            controller.sensor.magnet_time = self.now
            return True

        controller.obstruction_checker.close_check_via_pic.side_effect = capture
        controller.close_door()
        controller.motor.trig.assert_not_called()

    def test_website_open_cancels_close_while_waiting_for_photo(self):
        """An Open command received during capture cancels the pending closing."""
        controller = self.make_door()
        controller.open = True

        def capture():
            """Returns:
                bool: A clear image after the user cancels closing.
            """
            controller.open_door(source="website")
            return True

        controller.obstruction_checker.close_check_via_pic.side_effect = capture
        controller.close_door(source="website")
        controller.motor.trig.assert_not_called()
        self.assertFalse(controller.website_override == "closed")

    def test_schedule_start_during_capture_prevents_close(self):
        """Honor a schedule boundary crossed while waiting for a photo."""
        self.now = 8 * 3600 - 5
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True

        def capture():
            """Returns:
                bool: A clear image received after the schedule starts.
            """
            self.advance(10)
            return True

        controller.obstruction_checker.close_check_via_pic.side_effect = capture
        controller.close_door()
        controller.motor.trig.assert_not_called()

    def test_daily_schedule_boundaries(self):
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        for seconds, active in ((8*3600-1, False), (8*3600, True),
                                (18*3600-1, True), (18*3600, False),
                                (86400+8*3600, True)):
            with self.subTest(seconds=seconds):
                self.now = seconds
                self.assertEqual(controller.is_scheduled_open(), active)
        self.assertEqual(controller.schedule_description(), "08:00–18:00")

    def test_nonpositive_schedule_interval_preserves_normal_closing(self):
        for start, end in (("08:00", "08:00"), ("18:00", "08:00")):
            with self.subTest(start=start, end=end):
                self.now = 12*3600
                controller = self.make_door(keep_open_start=start, keep_open_end=end)
                controller.open = True
                controller.open_time = self.now - 100
                controller.close_door = Mock()
                self.assertFalse(controller.is_scheduled_open())
                controller.update_door_state()
                controller.close_door.assert_called_once_with()

    def test_schedule_opens_closed_door_without_magnet(self):
        self.now = 8*3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = False
        controller.open_door = Mock()
        controller.close_door = Mock()
        controller.update_door_state()
        controller.open_door.assert_called_once_with(source="schedule")
        controller.close_door.assert_not_called()

    def test_schedule_prevents_closing_and_maximum_timeout(self):
        self.now = 12*3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True
        controller.open_time = 8*3600
        controller.sensor.magnet = True
        controller.close_door()  # Automatic closing must respect the schedule.
        controller.update_door_state()
        controller.motor.trig.assert_not_called()
        self.exit_process.assert_not_called()

    def test_schedule_end_restarts_normal_timers(self):
        """Schedule end permits a photo immediately but restarts the closing timer."""
        self.now = 18*3600-1
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True
        controller.open_time = 8*3600
        controller.update_door_state()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.now += 1
        controller.update_door_state()
        self.assertEqual(controller.open_time, self.now)
        controller.obstruction_checker.close_check_via_pic.assert_called_once()
        controller.motor.trig.assert_not_called()
        self.now += controller.open_min_time + .1
        controller.update_door_state()
        controller.update_door_state()
        self.assertFalse(controller.open)
        self.exit_process.assert_not_called()

    def test_website_close_restores_sensor_opening(self):
        """Close clears the Open hold but does not latch the door closed."""
        controller = self.make_door()
        controller.open_door(source="website")
        controller.close_door(source="website")
        controller.update_door_state()
        self.assertFalse(controller.open)
        self.assertIsNone(controller.website_override)
        self.assertFalse(controller.close_requested)
        controller.open_door_from_magnet()
        self.assertTrue(controller.open)

    def test_website_open_holds_past_minimum_time(self):
        """Manual Open prevents automatic closing until the hold is replaced."""
        controller = self.make_door()
        controller.open_door(source="website")
        self.now += 3600
        controller.update_door_state()
        controller.close_door()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.assertTrue(controller.open)
        self.assertEqual(controller.website_override, "open")

    def test_schedule_boundary_clears_open_hold(self):
        """At the schedule end, automatic control resumes with a fresh timer."""
        self.now = 12 * 3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open_door(source="website")
        self.now = 18 * 3600
        controller.update_door_state()
        self.assertIsNone(controller.website_override)
        self.assertTrue(controller.open)

    def test_schedule_can_reopen_after_website_close(self):
        """A Close command does not suppress later scheduled opening."""
        self.now = 12 * 3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True
        controller.close_door(source="website")
        controller.update_door_state()
        self.assertFalse(controller.open)
        controller.update_door_state()
        self.assertTrue(controller.open)

    def test_control_loop_updates_then_waits(self):
        controller = self.make_door()
        events = Mock()
        controller.update_door_state = events.update
        events.attach_mock(self.clock.sleep, "sleep")
        self.clock.sleep.side_effect = StopLoop
        with self.assertRaises(StopLoop):
            controller.run_control_loop()
        self.assertEqual(events.mock_calls, [call.update(), call.sleep(0.25)])

    def test_website_close_is_deferred_during_opening(self):
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        self.now = 12*3600

        def request_close_during_sleep(seconds):
            """Request closing once while the opening motor is running."""
            if not controller.close_requested:
                controller.close_door(source="website")
            self.advance(seconds)

        with patch.object(self.clock, "sleep", side_effect=request_close_during_sleep):
            controller.open_door()
        self.assertTrue(controller.close_requested)
        self.assertTrue(controller.open)
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])

        controller.update_door_state()
        controller.update_door_state()
        self.assertFalse(controller.open)
        self.assertEqual(controller.motor.trig.call_args_list,
                         [call(True), call(False), call(True), call(False), call(True), call(False)])

    def test_new_controller_has_no_website_override(self):
        controller = self.make_door()
        controller.close_door(source="website")
        self.assertIsNone(self.make_door().website_override)

    def test_forced_close_can_override_schedule(self):
        self.now = 12*3600
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True
        controller.close_door(force=True)
        controller.close_door(force=True)
        self.assertFalse(controller.open)
        self.assertEqual(controller.motor.trig.call_args_list,
                         [call(True), call(False), call(True), call(False)])

    def test_schedule_rejects_invalid_times(self):
        for value in ("8:00", "24:00", "12:60", "-1:00", "08:00pm"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    self.make_door(keep_open_start=value)

    def test_minimum_open_time(self):
        """Inference starts immediately, but the minimum-open timer still gates closing."""
        minimum = self.module.OPEN_MIN_TIME
        for elapsed, should_close in ((0, False), (minimum, False), (minimum + .1, True)):
            with self.subTest(elapsed=elapsed):
                controller = self.make_door()
                controller.open = True
                controller.open_time = self.now - elapsed
                controller.update_door_state()
                controller.obstruction_checker.close_check_via_pic.assert_called_once()
                self.assertEqual(controller.motor.trig.called, should_close)
                self.assertTrue(controller.open)
                self.assertEqual(controller.closing_remaining is not None, should_close)
                if should_close:
                    controller.update_door_state()
                    self.assertFalse(controller.open)

    def test_active_and_recent_activity_prevents_closing(self):
        for source in ("magnet", "beam"):
            for active, age in ((True, 100), (False, 7.9), (False, 8)):
                with self.subTest(source=source, active=active, age=age):
                    door = self.make_door()
                    door.open = True
                    door.open_time = self.now - 100
                    if source == "magnet":
                        door.sensor.magnet = active
                        door.sensor.magnet_time = self.now - age
                    else:
                        door.beam.broken = active
                        door.beam.broken_time = self.now - age
                    door.update_door_state()
                    self.assertEqual(door.motor.trig.called,
                                     not active and age >= 8)

    def test_activity_keeps_door_open_before_maximum_deadline(self):
        """Sensor activity holds the door until the configured automatic deadline."""
        for elapsed in (499, 500, 501, self.module.MAX_OPEN_TIME - 1):
            with self.subTest(elapsed=elapsed):
                controller = self.make_door()
                controller.open_door()
                self.advance(elapsed)
                controller.motor.reset_mock()
                controller.sensor.magnet = True
                controller.update_door_state()
                controller.obstruction_checker.close_check_via_pic.assert_called_once()
                controller.motor.trig.assert_not_called()
                self.exit_process.assert_not_called()

    def test_closed_or_locked_door_is_not_automatically_closed(self):
        for opened, locked in ((False, False), (True, True)):
            with self.subTest(opened=opened, locked=locked):
                door = self.make_door()
                door.open, door.lock = opened, locked
                door.open_time = self.now - 100
                door.close_door = Mock()
                door.update_door_state()
                door.close_door.assert_not_called()

    def test_open_motor_sequence_and_timer_start(self):
        door = self.make_door()
        events = Mock()
        events.attach_mock(door.direction, "direction")
        events.attach_mock(door.motor, "motor")
        events.attach_mock(self.clock.sleep, "sleep")
        started = self.now
        opening_duration = 6.5
        door.open_door(time_to_open=opening_duration)
        self.assertEqual(events.mock_calls, [
            call.direction.trig(True), call.motor.trig(True), call.sleep(opening_duration),
            call.motor.trig(False), call.sleep(3)])
        door.obstruction_checker.close_check_via_pic.assert_not_called()
        self.assertTrue(door.open)
        self.assertFalse(door.lock)
        self.assertEqual(door.open_time, started + opening_duration + 3)
        door.sensor.force_calibration.assert_called_once_with()

    def test_close_motor_sequence(self):
        """Two checked stages must add up to the configured powered closing time."""
        controller = self.make_door()
        started = self.now
        pause_after = self.module.CLOSING_PAUSE_AFTER
        remaining = self.module.CLOSING_MOTOR_TIME - pause_after
        controller.open = True
        controller.open_time = self.now - 100
        events = Mock()
        events.attach_mock(controller.obstruction_checker.close_check_via_pic, "photo")
        events.attach_mock(controller.direction, "direction")
        events.attach_mock(controller.motor, "motor")
        events.attach_mock(self.clock.sleep, "sleep")
        controller.close_door()
        self.assertAlmostEqual(
            controller.closing_remaining,
            self.module.CLOSING_MOTOR_TIME - self.module.CLOSING_PAUSE_AFTER)
        self.assertTrue(controller.open)
        controller.update_door_state()
        self.assertEqual(events.mock_calls, [
            call.photo(), call.direction.trig(False), call.motor.trig(True), call.sleep(pause_after),
            call.motor.trig(False), call.direction.trig(True),
            call.photo(), call.direction.trig(False), call.motor.trig(True), call.sleep(remaining),
            call.motor.trig(False), call.direction.trig(True), call.sleep(2)])
        self.assertFalse(controller.open)
        self.assertFalse(controller.lock)
        self.assertIsNone(controller.closing_remaining)
        self.assertAlmostEqual(controller.closed_time - started, self.module.CLOSING_MOTOR_TIME)
        controller.sensor.force_calibration.assert_called_once_with()

    def test_mid_close_obstruction_or_error_keeps_motor_off_until_fresh_clear(self):
        """An unsafe second photo pauses lowering and retries only with another photo."""
        for result in (False, TimeoutError("phone offline")):
            with self.subTest(result=result):
                controller = self.make_door()
                controller.open = True
                controller.open_time = self.now - 100
                controller.obstruction_checker.close_check_via_pic.side_effect = [True, result, True]
                controller.close_door()
                controller.motor.reset_mock()
                controller.update_door_state()
                controller.motor.trig.assert_not_called()
                self.assertAlmostEqual(
                    controller.closing_remaining,
                    self.module.CLOSING_MOTOR_TIME - self.module.CLOSING_PAUSE_AFTER)
                self.assertTrue(controller.open)
                if isinstance(result, Exception):
                    controller.update_door_state()
                    controller.motor.trig.assert_not_called()
                    self.advance(self.module.CLOSE_CHECK_RETRY_DELAY)
                controller.update_door_state()
                self.assertFalse(controller.open)
                self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])

    def test_website_open_reopens_a_partially_closed_door(self):
        """Open cancels the pause and restores the fully raised position."""
        controller = self.make_door()
        controller.open = True
        controller.open_time = self.now - 100
        controller.close_door()
        controller.motor.reset_mock()
        controller.open_door(source="website")
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])
        self.assertTrue(controller.open)
        self.assertIsNone(controller.closing_remaining)
        self.assertEqual(controller.website_override, "open")

    def test_disturbed_magnet_does_not_restart_paused_motor(self):
        """While partially lowered, fresh camera checks govern further movement."""
        controller = self.make_door()
        controller.open = True
        controller.open_time = self.now - 100
        controller.close_door()
        controller.motor.reset_mock()
        controller.sensor.magnet = True
        controller.open_door_from_magnet()
        controller.motor.trig.assert_not_called()
        controller.update_door_state()
        self.assertFalse(controller.open)

    def test_force_close_resumes_only_remaining_motor_time(self):
        """Explicit Force close bypasses the paused photo check without restarting travel."""
        controller = self.make_door()
        controller.open = True
        controller.open_time = self.now - 100
        controller.close_door()
        controller.obstruction_checker.close_check_via_pic.reset_mock()
        self.clock.sleep.reset_mock()
        controller.force_close_door()
        controller.obstruction_checker.close_check_via_pic.assert_not_called()
        self.assertEqual(self.clock.sleep.call_args_list, [call(self.module.CLOSING_MOTOR_TIME - self.module.CLOSING_PAUSE_AFTER), call(2)])
        self.assertFalse(controller.open)

    def test_schedule_start_reopens_partial_close(self):
        """A new keep-open schedule restores the raised position from the photo pause."""
        self.now = 8 * 3600 - self.module.CLOSING_PAUSE_AFTER - 1
        controller = self.make_door(keep_open_start="08:00", keep_open_end="18:00")
        controller.open = True
        controller.open_time = self.now - 100
        controller.close_door()
        self.assertAlmostEqual(
            controller.closing_remaining,
            self.module.CLOSING_MOTOR_TIME - self.module.CLOSING_PAUSE_AFTER)
        self.advance(2)
        controller.motor.reset_mock()
        controller.update_door_state()
        self.assertTrue(controller.open)
        self.assertIsNone(controller.closing_remaining)
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])

    def test_motor_is_stopped_if_lowering_sleep_raises(self):
        """An interrupted movement must de-energize the motor."""
        controller = self.make_door()
        controller.open = True
        controller.open_time = self.now - 100
        self.clock.sleep.side_effect = RuntimeError("interrupted")
        with self.assertRaises(RuntimeError):
            controller.close_door()
        self.assertEqual(controller.motor.trig.call_args_list, [call(True), call(False)])
        self.assertFalse(controller.lock)

    def test_redundant_or_locked_movement_does_not_run_motor(self):
        for action, opened, locked in (("open_door", True, False),
                                       ("open_door", False, True),
                                       ("close_door", False, False),
                                       ("close_door", True, True)):
            with self.subTest(action=action, opened=opened, locked=locked):
                door = self.make_door()
                door.open, door.lock = opened, locked
                getattr(door, action)()
                door.motor.trig.assert_not_called()
                door.direction.trig.assert_not_called()

    def test_relay_polarity_and_initial_off_state(self):
        for inverted, off_level in ((False, True), (True, False)):
            with self.subTest(inverted=inverted):
                self.gpio.output.reset_mock()
                relay = self.module.Relay(27, inverted=inverted, gpio=self.gpio)
                relay.trig(True)
                relay.trig(False)
                self.assertEqual(self.gpio.output.call_args_list,
                                 [call(27, off_level), call(27, not off_level),
                                  call(27, off_level)])

    def make_sensor(self):
        """Returns:
            Sensor: A sensor with a fake reader and a fixed magnetic baseline.
        """
        sensor = self.module.Sensor(on_magnet_detected=Mock(), read_magnetic=Mock(return_value=(100, 0, 0)))
        sensor.avg = np.array([100.0, 0.0, 0.0])
        sensor.avg_norm = 100.0
        return sensor

    def test_calibration_requires_full_stable_window(self):
        sensor = self.make_sensor()
        for _ in range(9):
            sensor.value_lookback.append(self.module.SensorData(100, 0, 0))
        self.assertIsNone(sensor.compute_avg(.9))
        sensor.value_lookback.append(self.module.SensorData(100, 0, 0))
        np.testing.assert_allclose(sensor.compute_avg(.9), (100, 0, 0))
        sensor.value_lookback.append(self.module.SensorData(100, 20, 0))
        self.assertIsNone(sensor.compute_avg(.9))

    def test_magnet_magnitude_and_direction_thresholds(self):
        sensor = self.make_sensor()
        for vector, detected in (((100, 0, 0), False), ((105, 0, 0), False),
                                 ((106, 0, 0), True), ((94, 0, 0), True)):
            with self.subTest(vector=vector):
                self.assertEqual(sensor.magnet_detected(
                    self.module.SensorData(*vector)), detected)
        for degrees, detected in ((8, False), (10, True)):
            with self.subTest(degrees=degrees):
                radians = np.deg2rad(degrees)
                data = self.module.SensorData(100 * np.cos(radians),
                                              100 * np.sin(radians), 0)
                self.assertEqual(sensor.magnet_detected(data), detected)

    def test_single_magnetic_spike_is_ignored(self):
        sensor = self.make_sensor()
        for values, detected in (((100, 100, 120, 100), False),
                                 ((100, 120, 100, 120), True)):
            with self.subTest(values=values):
                samples = [self.module.SensorData(x, 0, 0) for x in values]
                self.assertEqual(sensor.magnet_detect_lookback(samples), detected)


if __name__ == "__main__":
    unittest.main()
