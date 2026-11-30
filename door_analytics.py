"""Read event logs on demand to produce activity reports."""

import calendar
from datetime import date, datetime, timedelta
import gzip
from html import escape
from pathlib import Path
from urllib.parse import urlencode
from door_ui import NAV, STYLE
from door import TRANSIT

ROOT = Path(__file__).resolve().parent
DEFAULT_LOG = ROOT.parent / "door.log"
DEFAULT_END = "2023-12-31"


def shift_months(day, months):
    """Returns:
        date: The date shifted by calendar months, clamped to the month's last day.

    Raises:
        ValueError: If the shifted date is outside the supported year range.
    """
    year, month = divmod(day.year * 12 + day.month - 1 + months, 12)
    return date(year, month + 1, min(day.day, calendar.monthrange(year, month + 1)[1]))


def event_kinds(message, historical=False):
    """Normalize a log message while keeping motor actions separate from visits.

    Returns:
        tuple[str, ...]: Recognized event kinds, or an empty tuple for unrelated
            messages. Legacy magnet openings supply both OPEN and TRANSIT;
            current messages supply only their explicitly recorded kind.
    """
    message = message.strip()
    if historical:
        if message.startswith("door opened"):
            # Old logs have no explicit visits. Only magnet openings imply one.
            if message.endswith("source=magnet"):
                return ("OPEN", TRANSIT)
            return ("OPEN",)
        if message == "door closed":
            return ("CLOSE",)
        return ()

    # The controller emits TRANSIT only for magnet visits. Do not infer a second
    # visit from its accompanying OPEN, or count manual/scheduled openings.
    fields = message.split(maxsplit=1)
    if fields and fields[0] in (TRANSIT, "OPEN", "CLOSE"):
        return (fields[0],)
    return ()


def read_events(path, historical=False):
    """Normalize current event logs or the legacy 2023 logs for analytics.

    Current logs contain explicit TRANSIT records written only for magnet visits
    by Door.open_door() and Door.open_door_from_magnet(). This reader trusts that
    convention; it does not validate their source. A visit need not open the door
    again, and does not prove the cat passed through.

    Returns:
        list[tuple[str, str]]: ISO timestamps and TRANSIT/OPEN/CLOSE event kinds.
            OPEN/CLOSE retain all sources for motor totals. Legacy magnet openings
            additionally produce a TRANSIT because those logs lack explicit visits.
    """
    if not path.is_file():
        return []
    rows = []
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            timestamp, separator, message = line.partition("] ")
            if not separator or not timestamp.startswith("["):
                continue
            kinds = event_kinds(message, historical=historical)
            if not kinds:
                continue
            try:
                raw = timestamp[1:]
                when = (datetime.fromisoformat(raw) if raw[:4].isdigit() else
                        datetime.strptime(raw, "%a %b %d %H:%M:%S %Y"))
            except ValueError:
                continue
            if historical and when.year != 2023:
                continue
            rows.extend((when.isoformat(), kind) for kind in kinds)
    return rows


class Analytics:
    def __init__(self, log_path=DEFAULT_LOG):
        """Remember log locations; read them only when a report is requested."""
        self.log_path = Path(log_path)

    def report(self, end=None, dataset="live", bucket="hourly", period="24hours", now=None,
               offset=0, anchor=None):
        """Returns:
            dict: Counts, peak buckets, and coverage for the selected window offset.
                A fixed anchor preserves the time when paging through 24-hour windows.

        Raises:
            ValueError: If the date, dataset, bucket, period, offset, or anchor is invalid.
        """
        now = datetime.now() if now is None else now
        end = end or (now.date().isoformat() if dataset == "live" else DEFAULT_END)
        end_date = date.fromisoformat(end)
        if dataset not in ("archive", "live") or bucket not in ("day", "hour", "hourly"):
            raise ValueError("Invalid dataset or bucket")
        if period not in ("24hours", "day", "week", "month", "6months"):
            raise ValueError("Invalid period")
        offset = int(offset)
        if offset > 0:
            raise ValueError("Cannot navigate beyond the selected ending window")
        stop = end_date + timedelta(days=1)
        if period == "24hours":
            stop = (now if dataset == "live" and end_date == now.date()
                    else datetime.combine(stop, datetime.min.time()))
            stop = datetime.fromisoformat(anchor) if anchor else stop
            if stop.tzinfo is not None:
                raise ValueError("Anchor must use Pi local time")
            anchor = stop.isoformat()
            stop += timedelta(days=offset)
            start = stop - timedelta(hours=24)
        elif period in ("day", "week"):
            duration = timedelta(days=1 if period == "day" else 7)
            stop += duration * offset
            start = stop - duration
        else:
            months = 1 if period == "month" else 6
            start = shift_months(stop, months * (offset - 1))
            stop = shift_months(stop, months * offset)
        paths = self.log_path.parent.glob(self.log_path.name + "*")
        # Rotated logs can overlap: count each (timestamp, kind) once. This assumes
        # distinct visits never share a timestamp; the controller groups magnet bursts.
        window_start = start.isoformat()
        window_stop = stop.isoformat()
        unique_events = set()
        for path in paths:
            for timestamp, kind in read_events(path, historical=dataset == "archive"):
                # Half-open window: include start, exclude stop.
                if window_start <= timestamp < window_stop:
                    unique_events.add((timestamp, kind))
        rows = sorted(unique_events)
        days = (stop - start).total_seconds() / 86400
        start_time = start if isinstance(start, datetime) else datetime.combine(start, datetime.min.time())
        stop_time = stop if isinstance(stop, datetime) else datetime.combine(stop, datetime.min.time())
        if bucket == "hourly":
            labels = []
            hour = start_time.replace(minute=0, second=0, microsecond=0)
            while hour < stop_time:
                labels.append(hour.strftime("%Y-%m-%d %H:00"))
                hour += timedelta(hours=1)
        elif bucket == "day":
            first_date = start_time.date()
            last_date = (stop_time - timedelta(microseconds=1)).date()
            labels = [(first_date + timedelta(days=n)).isoformat()
                      for n in range((last_date - first_date).days + 1)]
        else:
            labels = [f"{hour:02d}:00" for hour in range(24)]
        counts = dict.fromkeys(labels, 0)
        # Only visits feed the histogram. OPEN/CLOSE from every source remain in
        # rows for the separate motor totals; they are not additional cat visits.
        for when, kind in rows:
            if kind != TRANSIT:
                continue
            if bucket == "hourly":
                key = when[:13].replace("T", " ") + ":00"
            elif bucket == "day":
                key = when[:10]
            else:
                key = when[11:13] + ":00"
            counts[key] += 1
        peak = max(counts.values(), default=0)
        total = sum(counts.values())
        return dict(start=start.isoformat(), end=end, window_end=stop.isoformat(),
                    dataset=dataset, bucket=bucket, period=period, offset=offset, anchor=anchor,
                    counts=counts, total=total, average=total / days, peak=peak,
                    busiest=[key for key, value in counts.items() if value == peak] if peak else [],
                    coverage=(rows[0][0][:10], rows[-1][0][:10]) if rows else None,
                    opens=sum(kind == "OPEN" for _, kind in rows),
                    closes=sum(kind == "CLOSE" for _, kind in rows))


def render_report(report):
    """Returns:
        str: A small HTML report with a responsive SVG bar graph.
    """
    counts = report["counts"]
    chart_width = max(650, 26 * len(counts))
    width = chart_width / len(counts)
    peak = report["peak"]
    bars = []
    labels = []
    for index, (label, count) in enumerate(counts.items()):
        height = 180 * count / max(1, peak)
        bars.append(f'<rect x="{index * width:.2f}" y="{200-height:.2f}" '
                    f'width="{max(.5, width-.5):.2f}" height="{height:.2f}" fill="#267baf">'
                    f'<title>{label}: {count} transits</title></rect>')
        bars.append(f'<text x="{(index + .5) * width:.2f}" y="{194-height:.2f}" '
                    f'text-anchor="middle">{count}</text>')
        labels.append(f'<text transform="translate({(index + .5) * width:.2f},212) rotate(90)" '
                      f'text-anchor="start" dominant-baseline="central">{escape(label)}</text>')
    busiest = ", ".join(report["busiest"][:8]) or "None"
    if len(report["busiest"]) > 8:
        busiest += " (more ties)"
    coverage = " to ".join(report["coverage"]) if report["coverage"] else "No records"
    dataset_options = "".join(f'<option value="{value}" {"selected" if report["dataset"] == value else ""}>{label}</option>'
                              for value, label in (("live", "Live events"), ("archive", "2023 logs")))
    bucket_options = "".join(f'<option value="{value}" {"selected" if report["bucket"] == value else ""}>{label}</option>'
                             for value, label in (("hourly", "Hourly"), ("day", "Daily"), ("hour", "Hour of day")))
    period_options = "".join(f'<option value="{value}" {"selected" if report["period"] == value else ""}>{label}</option>'
                             for value, label in (("24hours", "Last 24 hours"), ("day", "1 day"), ("week", "1 week"),
                                                  ("month", "1 month"), ("6months", "6 months")))
    window = (report['start'].replace('T', ' ')[:16] + " – " + report['window_end'].replace('T', ' ')[:16]
              if report['period'] == '24hours' else report['start'] + " – " +
              (date.fromisoformat(report['window_end']) - timedelta(days=1)).isoformat())
    query = {key: report[key] for key in ('dataset', 'period', 'end', 'bucket')}
    if report['period'] == '24hours':
        query['anchor'] = report['anchor']
    previous_url = '/analytics?' + urlencode(dict(query, offset=report['offset'] - 1))
    next_url = '/analytics?' + urlencode(dict(query, offset=report['offset'] + 1))
    next_button = (f'<a class="window-button" href="{escape(next_url)}">Next →</a>'
                   if report['offset'] < 0 else '<button disabled>Next →</button>')
    latest_url = '/analytics?' + urlencode({key: report[key] for key in ('dataset', 'period', 'bucket')})
    bucket_description = {
        'day': 'Each bar is one date.',
        'hour': 'Each bar sums that hour across the selected period.',
        'hourly': 'Each bar is one chronological hour. The first and last hours may be partial.',
    }[report['bucket']]
    return f'''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Cat activity</title>
<style>{STYLE}
.activity-chart{{overflow-x:auto}}
.activity-chart svg{{display:block;min-width:{chart_width}px}}
.activity-chart text{{font-size:14px}}
.window-navigation{{display:flex;align-items:center;gap:.5rem;flex-wrap:wrap}}
.window-button{{display:inline-block;padding:10px 14px;border:1px solid var(--line);border-radius:9px;text-decoration:none;font-weight:600}}
.window-button:hover{{background:#eaf2eb}}
.window-navigation button:disabled{{cursor:default}}
</style>
{NAV}<h1>Cat activity</h1><section>
<form><label>Data <select name="dataset">{dataset_options}</select></label>
<label>Period <select name="period">{period_options}</select></label>
<label>Ending <input type="date" name="end" value="{escape(report['end'])}" required></label>
<label>Buckets <select name="bucket">{bucket_options}</select></label><button class="primary">Show</button></form></section><section>
<div class="window-navigation" role="group" aria-label="Activity window">
<a class="window-button" href="{escape(previous_url)}">← Previous</a>
{next_button}<a href="{escape(latest_url)}">Latest</a></div>
<p>{window} · Pi local time</p>
<p><b>{report['total']}</b> inferred transits · {report['average']:.2f} per day<br>
Highest bucket: {peak} · {busiest}</p>
<div class="activity-chart" tabindex="0" role="region" aria-label="Activity graph; scroll horizontally to see every bucket">
<svg viewBox="0 0 {chart_width} 365" role="img" aria-label="Transit counts, maximum {peak}">
{''.join(bars)}
{''.join(labels)}</svg></div>
<p>{bucket_description} Scroll the graph to see every bucket. Hover a bar for its count.</p>
</section><section><p>Motor events: {report['opens']} opens / {report['closes']} closes.<br>Recorded event dates: {coverage}.</p>
<p>TRANSIT means a magnet visit, not a confirmed passage. Direction (in/out) is unknown.
Visits separated by less than 8 seconds are grouped; movement and settling are excluded.
2023 counts use completed magnet-triggered openings only; their closes do not add transits. Historical logs may be incomplete. Empty buckets mean no recorded events,
not proof of inactivity; the average includes every day in the selected window.</p></section>
<script>
const dataset = document.querySelector('select[name="dataset"]');
const endDate = document.querySelector('input[name="end"]');
dataset.addEventListener('change', () => {{
  endDate.value = dataset.value === 'archive' ? '{DEFAULT_END}' : '{date.today().isoformat()}';
}});
</script></html>'''
