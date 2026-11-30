"""Check log reports and passage logging without operating hardware."""
from datetime import date, datetime
from pathlib import Path
from html import unescape
import re
from urllib.parse import parse_qs, urlsplit
import gzip
import tempfile
import unittest
from unittest.mock import Mock, patch
from door_analytics import Analytics, render_report
from door import Door


class AnalyticsTests(unittest.TestCase):
    def setUp(self):
        """Create isolated logs for each report."""
        warmup_patch = patch("obstruction_checker.threading.Thread.start")
        warmup_patch.start()
        self.addCleanup(warmup_patch.stop)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.log = self.root / 'door.log'
        self.analytics = Analytics(self.log)

    def test_live_reads_on_demand_and_ignores_inference(self):
        self.log.write_text('[Tue Aug  1 12:00:00 2023] OPEN source=magnet\n'
                            '[Tue Aug  1 12:00:00 2023] TRANSIT source=magnet\n'
                            '[Tue Aug  1 12:00:10 2023] inference: result=obstructed\n'
                            '[Tue Aug  1 12:01:00 2023] CLOSE source=automatic\n'
                            '[invalid] TRANSIT source=magnet\n')
        report = self.analytics.report(end='2023-12-31', period='6months', dataset='live', bucket='day')
        self.assertEqual((report['total'], report['opens'], report['closes']), (1, 1, 1))
        with self.log.open('a') as stream:
            stream.write('[Tue Aug  1 12:02:00 2023] TRANSIT source=magnet\n')
        self.assertEqual(self.analytics.report(end='2023-12-31', period='6months', dataset='live')['total'], 2)

    def test_archive_uses_original_completed_magnet_openings(self):
        self.log.write_text('[Tue Aug  1 12:00:00 2023] door opened source=magnet\n'
                            '[Tue Aug  1 12:01:00 2023] door closed\n'
                            '[Tue Aug  1 13:00:00 2023] door opened source=beam\n'
                            '[Tue Aug  1 14:00:00 2023] TRANSIT source=magnet\n')
        report = self.analytics.report(dataset="archive", period="6months")
        self.assertEqual((report['total'], report['opens'], report['closes']), (1, 2, 1))
        self.assertEqual(self.analytics.report(end='2023-12-31', period='6months', dataset='live', bucket='hour')['counts']['14:00'], 1)

    def test_rotations_gzip_duplicates_and_date_boundaries(self):
        lines = ''.join(f'[{day}T12:00:00] TRANSIT source=magnet\n'
                        for day in ('2023-06-30', '2023-07-01', '2023-12-31', '2024-01-01'))
        self.log.write_text(lines)
        with gzip.open(self.root / 'door.log.1.gz', 'wt') as stream:
            stream.write(lines)
        report = self.analytics.report(end='2023-12-31', period='6months', dataset='live', bucket='day')
        self.assertEqual(report['start'], '2023-07-01')
        self.assertEqual(len(report['counts']), 184)
        self.assertEqual(report['total'], 2)
        self.assertEqual(self.analytics.report(end='2023-12-31', period='6months', dataset='live', bucket='hour')['counts']['12:00'], 2)

    def test_default_is_live_last_24_hours_with_hourly_buckets(self):
        """Default to a chronological day of hourly activity ending now."""
        report = self.analytics.report(now=datetime(2026, 10, 9, 12))
        self.assertEqual(report['dataset'], 'live')
        self.assertEqual(report['period'], '24hours')
        self.assertEqual(report['bucket'], 'hourly')
        self.assertEqual(report['start'], '2026-10-08T12:00:00')
        self.assertEqual(report['window_end'], '2026-10-09T12:00:00')
        self.assertEqual(len(report['counts']), 24)
        html = render_report(report)
        self.assertIn('value="live" selected', html)
        self.assertIn('value="24hours" selected', html)
        self.assertIn('value="hourly" selected', html)

    def test_rolling_hours_filter_partial_edges_and_keep_dates_separate(self):
        """Count only the trailing 24 hours, including partial first and last buckets."""
        timestamps = ['2026-10-08T12:14:59', '2026-10-08T12:15:00',
                      '2026-10-08T23:30:00', '2026-10-09T00:30:00',
                      '2026-10-09T12:14:59', '2026-10-09T12:15:00']
        self.log.write_text(''.join(f'[{stamp}] TRANSIT source=magnet\n' for stamp in timestamps))
        report = self.analytics.report(now=datetime(2026, 10, 9, 12, 15))
        self.assertEqual(report['total'], 4)
        self.assertEqual(report['average'], 4)
        self.assertEqual(len(report['counts']), 25)
        self.assertEqual(report['counts']['2026-10-08 12:00'], 1)
        self.assertEqual(report['counts']['2026-10-09 12:00'], 1)
        self.assertEqual(report['counts']['2026-10-09 01:00'], 0)
        self.assertEqual(list(report['counts']), sorted(report['counts']))

    def test_hourly_selected_date_ends_at_midnight(self):
        """A historical last-day window has 24 chronological hourly buckets."""
        report = self.analytics.report(end='2023-12-31', dataset='archive')
        self.assertEqual(report['start'], '2023-12-31T00:00:00')
        self.assertEqual(report['window_end'], '2024-01-01T00:00:00')
        self.assertEqual(len(report['counts']), 24)

    def test_period_boundaries(self):
        """Periods include their end date and use calendar-month subtraction."""
        for period, expected in [('day', '2024-03-30'), ('week', '2024-03-24'),
                                 ('month', '2024-02-29'), ('6months', '2023-09-30')]:
            with self.subTest(period=period):
                report = self.analytics.report(end='2024-03-30', period=period, bucket='day')
                self.assertEqual(report['start'], expected)
                self.assertEqual(list(report['counts'])[-1], '2024-03-30')
        with self.assertRaises(ValueError):
            self.analytics.report(period='invalid')

    def test_navigation_preserves_rolling_time_and_filters(self):
        """Follow rendered links back and forward without moving the time anchor."""
        now = datetime(2026, 11, 29, 12, 15)
        current = self.analytics.report(now=now, bucket='hour')
        html = render_report(current)
        self.assertIn('<button disabled>Next →</button>', html)
        previous_url = unescape(re.search(r'href="([^"]+)">← Previous', html)[1])
        query = {key: values[0] for key, values in parse_qs(urlsplit(previous_url).query).items()}
        previous = self.analytics.report(now=datetime(2026, 11, 29, 13), **query)
        self.assertEqual(previous['bucket'], 'hour')
        self.assertEqual(previous['window_end'], current['start'])
        self.assertEqual(previous['start'], '2026-11-27T12:15:00')
        next_url = unescape(re.search(r'href="([^"]+)">Next →', render_report(previous))[1])
        query = {key: values[0] for key, values in parse_qs(urlsplit(next_url).query).items()}
        restored = self.analytics.report(now=datetime(2026, 11, 29, 14), **query)
        self.assertEqual(restored['start'], current['start'])
        self.assertEqual(restored['window_end'], current['window_end'])

    def test_navigation_has_adjacent_calendar_windows(self):
        """Page across leap days and short months without gaps or date drift."""
        for period in ('day', 'week', 'month', '6months'):
            with self.subTest(period=period):
                current = self.analytics.report(end='2024-03-30', period=period, bucket='day')
                previous = self.analytics.report(end='2024-03-30', period=period, bucket='day', offset=-1)
                older = self.analytics.report(end='2024-03-30', period=period, bucket='day', offset=-2)
                self.assertEqual(previous['window_end'], current['start'])
                self.assertEqual(older['window_end'], previous['start'])
                html = render_report(previous)
                last_date = list(previous['counts'])[-1]
                self.assertIn(previous['start'] + ' – ' + last_date, html)

    def test_navigation_rejects_invalid_offset_and_anchor(self):
        """Reject malformed navigation and future window offsets."""
        for fields in ({'offset': 'bad'}, {'offset': 1}, {'anchor': 'bad'},
                       {'anchor': '2026-11-29T12:00:00+00:00'}):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                self.analytics.report(**fields)

    def test_magnet_bursts_and_movement_do_not_double_count(self):
        clock = Mock()
        clock.time.return_value = 100
        controller = Door(sensor=Mock(), motor=Mock(), direction=Mock(), clock=clock)
        controller.open = True
        controller.open_door = Mock()
        with patch('door.log') as log, patch('door.log_interval'):
            for offset in (0, 1, 7, 13, 20, 28):
                clock.time.return_value = 100 + offset
                controller.open_door_from_magnet()
            self.assertEqual(log.call_count, 2)
            controller.lock = True
            clock.time.return_value += 10
            controller.open_door_from_magnet()
            controller.lock = False
            clock.time.return_value += 1
            controller.open_door_from_magnet()
            self.assertEqual(log.call_count, 2)
            controller.open = False
            clock.time.return_value += 10
            controller.open_door_from_magnet()
            self.assertEqual(log.call_count, 2)

    def test_only_magnet_opening_adds_a_transit(self):
        for source, expected in [('magnet', 1), ('schedule', 0)]:
            with self.subTest(source=source), patch('door.log') as log:
                clock = Mock()
                clock.time.return_value = 100
                clock.monotonic.return_value = 100
                controller = Door(sensor=Mock(), motor=Mock(), direction=Mock(), clock=clock)
                controller.open = False
                controller.open_door(source=source)
                messages = [call.args[0] for call in log.call_args_list]
                self.assertEqual(messages.count('TRANSIT source=magnet'), expected)
                self.assertIn('OPEN source=' + source, messages)
                self.assertEqual(controller.last_magnet_event, 100)


if __name__ == '__main__':
    unittest.main()
