"""Shared presentation for the small door website."""

from datetime import datetime
from html import escape
from door_camera import INFERENCE_HISTORY_LIMIT

NAV = '<nav aria-label="Main"><a href="/">Door Control</a><a href="/analytics">Activity Graph</a><a href="/inferences">Recent Inferences</a><a href="/phone-status">Phone Status</a><a href="/camera/latest.jpg">Latest Photo</a></nav>'

STYLE = """
:root{color-scheme:light;--ink:#21342d;--muted:#64766d;--line:#dce5df;--accent:#23664c}
[hidden]{display:none!important}*{box-sizing:border-box}body{font:16px/1.6 system-ui,-apple-system,sans-serif;color:var(--ink);background:#f3f6f2;max-width:900px;margin:40px auto;padding:24px}
h1{font-size:32px;letter-spacing:-1px;margin:12px 0 20px}h2{font-size:18px;margin:0 0 12px}a{color:var(--accent);text-underline-offset:4px}
section,.card{background:white;border:1px solid var(--line);border-radius:16px;padding:24px;margin:18px 0;box-shadow:0 4px 16px #21342d05}
p{margin:12px 0}small,.muted{color:var(--muted)}nav{display:flex;gap:18px;flex-wrap:wrap;margin:24px 0}
button,select,input{font:inherit;border:1px solid var(--line);border-radius:9px;padding:10px 14px;background:white;color:var(--ink)}button{cursor:pointer;font-weight:600}button:hover{background:#eaf2eb}button:disabled{opacity:.5;cursor:wait}button.primary{background:var(--accent);color:white;border-color:var(--accent)}
form,.actions{display:flex;gap:12px;flex-wrap:wrap;align-items:end}label{display:grid;gap:5px;font-size:14px;color:var(--muted)}.state{display:inline-block;border-radius:30px;background:#e7f1e9;color:var(--accent);padding:5px 14px;font-weight:600}.metrics{display:flex;gap:30px;flex-wrap:wrap}.metric strong{display:block;font-size:30px;font-weight:600}.metric span{font-size:14px;color:var(--muted)}
svg{width:100%;overflow:visible}svg rect{fill:var(--accent)}svg text{fill:var(--muted);font-size:12px}svg rect:hover{fill:#42a079}a:focus-visible,button:focus-visible,input:focus-visible,select:focus-visible{outline:3px solid #87bba1;outline-offset:3px}
@media(max-width:600px){body{margin:0;padding:18px}section,.card{padding:18px}h1{font-size:28px}form label{flex:1;min-width:120px}}
"""


def inference_history_page(results):
    """Returns:
        str: Recent classifications with scores and linked capture thumbnails.
    """
    rows = []
    for result in results:
        inference = result["inference"]
        timestamp = inference["checked_at"] or result["captured_at"]
        checked = datetime.fromisoformat(timestamp).astimezone().strftime("%Y-%m-%d %H:%M:%S")
        if inference["checked_at"] is None:
            checked += " (captured)"
        score = "Unavailable" if inference["obstructed_score"] is None else f'{inference["obstructed_score"]:.6f}'
        threshold = "Unavailable" if inference["threshold"] is None else f'{inference["threshold"]:.6f}'
        image_url = "/camera/images/" + escape(result["filename"], quote=True)
        rows.append(f'<tr><td>{checked}</td><td>{escape(inference["model"])}</td>'
                    f'<td>{escape(inference["label"])}</td>'
                    f'<td>{score}</td>'
                    f'<td>{threshold}</td>'
                    f'<td><a href="{image_url}"><img class="inference-thumbnail" '
                    f'src="{image_url}" width="160" height="120" loading="lazy" decoding="async" '
                    f'alt="Capture checked {checked}">View image</a></td></tr>')
    content = ('<table><thead><tr><th>Time (Pi local)</th><th>Model</th>'
               '<th>Classification</th><th>Obstruction score</th><th>Threshold</th><th>Image</th>'
               '</tr></thead><tbody>' + ''.join(rows) + '</tbody></table>' if rows else
               '<p>No saved classified images available.</p>')
    return f'''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Recent inferences</title>
<style>{STYLE}
.results{{overflow-x:auto}}table{{border-collapse:collapse;width:100%}}
th,td{{padding:10px;text-align:left;border-bottom:1px solid var(--line);white-space:nowrap}}
.inference-thumbnail{{display:block;width:160px;height:120px;object-fit:contain;background:#f3f6f2;border-radius:6px;margin-bottom:4px}}
</style>{NAV}<h1>Recent inferences</h1>
<p>Last {INFERENCE_HISTORY_LIMIT} photo classifications, newest first.
After restart, classification and model are restored from saved filenames; scores and thresholds are unavailable.
Restored times show capture time. Scores measure obstruction. Images are retained for up to 72 hours.</p>
<p><a href="/inferences">Refresh results</a></p><section class="results">{content}</section></html>'''


def phone_status_page():
    """Returns:
        str: A page requesting fresh phone metrics only on visit or explicit refresh.
    """
    return """<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Phone status · Cat door</title><style>""" + STYLE + """</style>
""" + NAV + """
<h1>Phone status</h1><section>
<p id="status" role="status">Requesting a fresh response from the phone…</p>
<div class="metrics" id="metrics" hidden>
<div class="metric"><strong id="temperature"></strong><span>Battery temperature</span></div>
<div class="metric"><strong id="cpu"></strong><span>Camera app CPU</span></div>
<div class="metric"><strong id="battery"></strong><span>Battery charge</span></div></div>
<p class="muted" id="received"></p>
<h2>Phone diagnostics</h2><p id="heartbeat"></p><pre id="diagnostics" style="white-space:pre-wrap;overflow-wrap:anywhere"></pre>
<button id="refresh">Check again</button></section>
<p class="muted">A fresh CPU/battery response requires the Android app running in Pull mode. Version 1.14 also reports diagnostics every two seconds in either mode, independently of captures. Cached diagnostics below remain visible on timeout; their timestamps indicate how old they are. Each check takes a fresh two-second CPU sample; 100% means one fully occupied CPU core. No photo is taken. A response confirms the app and its connection are working, not camera health.</p>
<script>
const button = document.getElementById('refresh'), statusText = document.getElementById('status');
function showDiagnostics(value, label) {
 document.getElementById('heartbeat').textContent = label;
 document.getElementById('diagnostics').textContent = value ? JSON.stringify(value, null, 2) : 'No diagnostics yet. Install Android app 1.14 or later.';
}
async function loadHeartbeat() {
 const response = await fetch('/camera/settings', {cache:'no-store'});
 if (!response.ok) throw new Error('Phone heartbeat unavailable');
 const state = await response.json();
 const seen = state.last_seen ? new Date(state.last_seen).toLocaleString() : 'never';
 const received = state.diagnostics_received_at ? new Date(state.diagnostics_received_at).toLocaleString() : 'never';
 showDiagnostics(state.diagnostics, 'Last phone contact: ' + seen + ' · Reported mode: ' + (state.actual?.mode || 'unknown') +
   ' · Queued settings: ' + JSON.stringify(state.desired) + ' · Diagnostic snapshot received: ' + received);
}
async function checkPhone() {
 button.disabled = true;
 document.getElementById('metrics').hidden = true;
 document.getElementById('received').textContent = '';
 statusText.textContent = 'Waiting for the phone to measure and respond…';
 try {
  await loadHeartbeat();
  const response = await fetch('/phone/status/request', {method:'POST', headers:{'Content-Type':'application/json'}, body:'{}'});
  const request = await response.json();
  if (!response.ok) throw new Error(request.error || 'Request failed');
  for (let n=0; n<35; n++) {
   await new Promise(resolve => setTimeout(resolve, 1000));
   const reply = await fetch('/camera/request?id=' + request.request_id, {cache:'no-store'});
   const state = await reply.json();
   if (!reply.ok) throw new Error(state.error || 'Request unavailable');
   if (state.status === 'timed_out') throw new Error('No response from the phone. Check that the updated app is started in Pull mode.');
   if (state.status !== 'complete') continue;
   const m = state.metrics;
   if (m.diagnostics) showDiagnostics(m.diagnostics, 'Fresh diagnostic snapshot received ' + new Date(state.received_at).toLocaleString());
   document.getElementById('temperature').textContent = m.battery_temperature_c == null ? 'Unavailable' : m.battery_temperature_c.toFixed(1) + ' °C';
   document.getElementById('cpu').textContent = m.app_cpu_percent.toFixed(1) + '%';
   document.getElementById('battery').textContent = m.battery_percent == null ? 'Unavailable' : Math.round(m.battery_percent) + '%';
   document.getElementById('metrics').hidden = false;
   document.getElementById('received').textContent = 'Received ' + new Date(state.received_at).toLocaleString() + ' · ' + (m.sample_ms/1000).toFixed(1) + 's sample';
   statusText.textContent = 'Phone app responded';
   return;
  }
  throw new Error('No response received.');
 } catch(error) {
  statusText.textContent = error.message;
  try { await loadHeartbeat(); } catch(heartbeatError) { document.getElementById('heartbeat').textContent += ' · ' + heartbeatError.message; }
 }
 finally { button.disabled = false; }
}
button.onclick = checkPhone;
checkPhone();
</script></html>"""
