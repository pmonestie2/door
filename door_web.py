"""Minimal local-network controls; uses only the Python standard library."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import secrets
import select
import socket
import threading
from urllib.parse import parse_qs, urlsplit
from datetime import date, datetime, timezone
from door_analytics import Analytics, DEFAULT_END, render_report
from door_camera import CameraImages, CameraCommands, CameraSettings, MAX_IMAGE_BYTES, validate_phone_diagnostics
from door import CAMERA_FLASH_ENABLED
from door_ui import NAV, STYLE, phone_status_page, inference_history_page


def door_status(door):
    """Returns:
        dict: Current display state without waiting for movement or inference locks.
    """
    busy = bool(door.lock)
    remaining = door.closing_remaining
    opened = bool(door.open)
    if busy:
        state = "Moving / settling"
    elif remaining is not None:
        state = "Closing paused: checking path"
    else:
        state = "Open" if opened else "Closed"
    return dict(state=state, open=opened, busy=busy, closing_remaining=remaining,
                control="Website hold: " + door.website_override if door.website_override else "Automatic control",
                schedule=door.schedule_description())


def start_server(door, host="0.0.0.0", port=8080):
    """Start the door-control website in a background thread.

    Returns:
        ThreadingHTTPServer: The running server, which the caller can shut down.
    """
    token = secrets.token_urlsafe(32)
    camera_images = CameraImages()
    camera_commands = CameraCommands()
    camera_settings = CameraSettings(flash_enabled=CAMERA_FLASH_ENABLED)

    class Handler(BaseHTTPRequestHandler):
        def log_request(self, code="-", size="-"):
            """Omit successful status polling from access logs; retain errors and other requests."""
            polling_paths = {"/status", "/camera/model", "/camera/settings",
                             "/camera/inference/latest", "/camera/command", "/camera/request"}
            if (self.command == "GET" and str(code) in ("200", "204")
                    and urlsplit(self.path).path in polling_paths):
                return
            super().log_request(code, size)

        def do_GET(self):
            """Serve the status page and controls, or reject unknown paths."""
            url = urlsplit(self.path)
            if url.path == "/status":
                self.send_json(door_status(door))
                return
            if url.path == "/camera/model":
                self.send_json(door.obstruction_checker.inference.status())
                return
            if url.path == "/camera/inference/latest":
                self.send_json(door.obstruction_checker.latest_result())
                return
            if url.path.startswith("/camera/images/"):
                try:
                    image = camera_images.read_image(url.path.removeprefix("/camera/images/"))
                except (ValueError, FileNotFoundError):
                    self.send_error(404, "Image unavailable")
                    return
                except OSError:
                    self.send_error(503, "Camera storage unavailable")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(image)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(image)
                return
            if url.path == "/camera/settings":
                fields = parse_qs(url.query)
                try:
                    mode = fields.get("mode", [None])[0]
                    interval = int(fields.get("interval_seconds", ["0"])[0]) if mode is not None else None
                    encoded = fields.get("diagnostics", [None])[0]
                    diagnostics = json.loads(encoded) if encoded is not None else None
                    self.send_json(camera_settings.exchange(mode, interval, diagnostics))
                except ValueError as error:
                    self.send_json({"error": str(error)}, 400)
                return
            if url.path == "/camera/command":
                command = camera_commands.wait_for_command(disconnected=self.phone_disconnected)
                if command and command["command"] == "capture":
                    command = dict(command, flash_enabled=camera_settings.flash_enabled)
                self.send_json(command, 200 if command else 204)
                return
            if url.path == "/camera/request":
                request_id = parse_qs(url.query).get("id", [""])[0]
                status = camera_commands.status(request_id)
                self.send_json(status or {"error": "Unknown request"}, 200 if status else 404)
                return
            if url.path in ("/camera/latest.jpg", "/camera/latest"):
                self.show_camera(url.path)
                return
            if url.path == "/analytics":
                self.show_analytics(url.query)
                return
            if url.path in ("/phone-status", "/inferences"):
                page = (inference_history_page(camera_images.recent_inferences())
                        if url.path == "/inferences" else phone_status_page()).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
                return
            if url.path != "/":
                self.send_error(404)
                return
            status = door_status(door)
            page = f"""<!doctype html>
<html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cat door</title>
<style>{STYLE}</style>
{NAV}
<h1>Cat door</h1><section><span class="state" id="door-state" role="status">{status["state"]}</span>
<p id="door-control">{status["control"]}</p>
<p id="door-schedule">Daily keep-open: {status["schedule"]} (Pi local time).</p>
<form method="post" id="door-commands">
<input type="hidden" name="token" value="{token}">
<button class="primary" formaction="/open">Open</button>
<button formaction="/close">Close</button>
<button formaction="/force-close">Force close (skip inference)</button>
</form><p id="door-command-result" role="status"></p><p>Open holds the door open until Close, a schedule boundary, or restart.
Close requests a camera-checked close. Force close skips the photo and inference check.
Both restore automatic control; sensors can reopen the door.</p>
</section><section><h2>Camera</h2>
<form id="camera-settings">
<label>Phone mode<select id="phone-mode"><option value="pull">Pull (on request)</option><option value="push">Push (periodic photos)</option></select></label>
<label>Push interval (seconds)<input id="phone-interval" type="number" min="1" max="60" step="1" value="10" required></label>
<button type="submit">Apply to phone</button></form>
<p id="settings-result" role="status">Checking phone settings…</p>
<p>Start the updated Android app once. Changes apply while it runs, including with the screen off.</p><p><button type="button" id="take-photo">Take photo</button></p>
<p id="camera-result"></p>
<h2>Obstruction detection</h2>
<label>Active model<select id="inference-model" disabled>
<option value="FT_MOBILENET">FT_MOBILENET</option><option value="SCNN">SCNN</option>
</select></label>
<p id="model-result" role="status">Loading model selection…</p>
<p class="muted">Applies to automatic closing and manual checks. Selection survives restarts.</p>
<p><button type="button" id="run-inference">Run inference</button></p>
<p>Uses a fresh phone photo in Pull mode. Runs the trained obstruction model.</p>
<p id="inference-result" role="status"></p>
<p><strong>Latest completed inference</strong></p>
<p id="latest-inference" role="status">Loading…</p>
<p class="muted">Obstruction score: 0–1. At or above the threshold means obstructed.
This is a model score, not a calibrated probability.</p></section>
<script>
/** Refresh door state independently of pending photos and motor commands. */
async function refreshDoor() {{
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 5000);
  try {{
    const response = await fetch('/status', {{cache:'no-store', signal:controller.signal}});
    if (!response.ok) throw new Error('Status unavailable');
    const status = await response.json();
    document.getElementById('door-state').textContent = status.state;
    document.getElementById('door-control').textContent = status.control;
    document.getElementById('door-schedule').textContent = 'Daily keep-open: ' + status.schedule + ' (Pi local time).';
  }} catch (error) {{
    document.getElementById('door-state').textContent = 'Status unavailable; reconnecting…';
  }} finally {{
    clearTimeout(timeout);
    setTimeout(refreshDoor, 1000);
  }}
}}
/** Keep live status visible while a requested movement or photo check completes. */
document.getElementById('door-commands').onsubmit = async function(event) {{
  event.preventDefault();
  const button = event.submitter;
  if (!button) return;
  const result = document.getElementById('door-command-result');
  button.disabled = true;
  result.textContent = button.textContent + ' requested…';
  try {{
    const response = await fetch(button.getAttribute('formaction'), {{method:'POST',
      headers:{{'Content-Type':'application/json'}}, body:'{{}}'}});
    if (!response.ok) throw new Error('Door command failed (HTTP ' + response.status + ')');
    result.textContent = 'Request handled. Current door state is shown above.';
  }} catch (error) {{ result.textContent = error.message; }}
  finally {{ button.disabled = false; }}
}};
refreshDoor();
const modelSelect = document.getElementById('inference-model');
const modelResult = document.getElementById('model-result');
let switchingModel = false;
/** Refresh the active model without loading weights or taking a photo. */
async function refreshModel() {{
  if (switchingModel) return;
  try {{
    const response = await fetch('/camera/model', {{cache:'no-store'}});
    if (!response.ok) throw new Error('Could not read model selection');
    const state = await response.json();
    if (switchingModel) return;
    modelSelect.value = state.model;
    modelSelect.disabled = false;
    modelResult.textContent = state.model + (state.loaded ? ' · Threshold: ' + state.threshold.toFixed(6) : ' · Warming up…');
  }} catch (error) {{ modelResult.textContent = error.message; }}
}}
modelSelect.onchange = async function() {{
  switchingModel = true;
  modelSelect.disabled = true;
  modelResult.textContent = 'Loading and warming ' + modelSelect.value + '…';
  try {{
    const response = await fetch('/camera/model', {{method:'POST', headers:{{'Content-Type':'application/json'}},
      body:JSON.stringify({{model:modelSelect.value}})}});
    const state = await response.json();
    if (!response.ok) throw new Error(state.error || 'Model switch failed');
    modelSelect.value = state.model;
    modelResult.textContent = state.model + ' active · Threshold: ' + state.threshold.toFixed(6);
  }} catch (error) {{
    modelResult.textContent = error.message + ' Previous model remains active.';
  }} finally {{
    switchingModel = false;
    modelSelect.disabled = false;
  }}
}};
refreshModel();
setInterval(refreshModel, 3000);
const settingsForm = document.getElementById('camera-settings');
let settingsLoaded = false;
async function refreshSettings() {{
  try {{
    const response = await fetch('/camera/settings');
    if (!response.ok) throw new Error('Could not read phone settings');
    const state = await response.json(), selected = state.desired || state.actual;
    if (!settingsLoaded && selected) {{
      document.getElementById('phone-mode').value = selected.mode;
      document.getElementById('phone-interval').value = selected.interval_seconds;
      settingsLoaded = true;
    }}
    const online = state.last_seen && Date.now() - Date.parse(state.last_seen) < 15000;
    const pending = state.desired && (!online || !state.actual || state.actual.mode !== state.desired.mode || state.actual.interval_seconds !== state.desired.interval_seconds);
    document.getElementById('settings-result').textContent =
      (online ? 'Phone running: ' + state.actual.mode + ', push interval ' + state.actual.interval_seconds + 's.' : 'Phone not connected.') +
      (pending ? ' Settings queued; waiting for phone to apply.' : '');
  }} catch (error) {{ document.getElementById('settings-result').textContent = error.message; }}
}}
settingsForm.onsubmit = async function(event) {{
  event.preventDefault();
  try {{
    const response = await fetch('/camera/settings', {{method:'POST', headers:{{'Content-Type':'application/json'}},
      body:JSON.stringify({{mode:document.getElementById('phone-mode').value,
        interval_seconds:Number(document.getElementById('phone-interval').value)}})}});
    const state = await response.json();
    if (!response.ok) throw new Error(state.error || 'Settings failed');
    settingsLoaded = true;
    await refreshSettings();
  }} catch (error) {{ document.getElementById('settings-result').textContent = error.message; }}
}};
refreshSettings();
setInterval(refreshSettings, 3000);
/** Returns:
 *     string: Classification with its obstruction score and threshold.
 */
function inferenceSummary(inference) {{
  return inference.model + ' · ' + (inference.clear_to_close ? 'Clear to close' : 'Obstructed: keep open') +
    ' · Obstruction score: ' + inference.obstructed_score.toFixed(6) +
    ' · Threshold: ' + inference.threshold.toFixed(6);
}}
/** Refresh the latest completed check without requesting another photo. */
async function refreshInference() {{
  const output = document.getElementById('latest-inference');
  try {{
    const response = await fetch('/camera/inference/latest', {{cache:'no-store'}});
    if (!response.ok) throw new Error('Could not read the latest inference');
    const inference = await response.json();
    output.textContent = inference
      ? inferenceSummary(inference) + ' · Checked ' + new Date(inference.checked_at).toLocaleString()
      : 'No completed inference since the controller started.';
  }} catch (error) {{ output.textContent = error.message; }}
}}
refreshInference();
setInterval(refreshInference, 3000);
document.getElementById('run-inference').onclick = async function() {{
  const button = this, result = document.getElementById('inference-result');
  button.disabled = true;
  result.textContent = 'Waiting for a fresh phone photo, then running inference…';
  try {{
    const response = await fetch('/camera/inference', {{method:'POST',
      headers:{{'Content-Type':'application/json'}}, body:'{{}}'}});
    const inference = await response.json();
    if (!response.ok) throw new Error(inference.error || 'Inference failed');
    result.textContent = inferenceSummary(inference) + ' · Door unchanged.';
    await refreshInference();
  }} catch (error) {{ result.textContent = error.message; }}
  finally {{ button.disabled = false; }}
}};
document.getElementById('take-photo').onclick = async function() {{
  const button = this, result = document.getElementById('camera-result');
  button.disabled = true;
  try {{
    const response = await fetch('/camera/capture', {{method:'POST',
      headers:{{'Content-Type':'application/json'}}, body:'{{}}'}});
    const request = await response.json();
    if (!response.ok) throw new Error(request.error || 'Request failed');
    result.textContent = 'Waiting for the phone…';
    for (let attempt = 0; attempt < 35; attempt++) {{
      await new Promise(resolve => setTimeout(resolve, 1000));
      const check = await fetch('/camera/request?id=' + request.request_id);
      if (!check.ok) throw new Error('Request no longer available');
      const state = await check.json();
      if (state.status === 'complete') {{
        result.textContent = 'Photo received. Open Latest photo to view it.';
        return;
      }}
      if (state.status === 'failed') throw new Error(state.error || 'Photo classification failed');
      if (state.status === 'timed_out') throw new Error('Timed out. Keep the phone app open and started in Pull mode.');
    }}
    throw new Error('No photo received.');
  }} catch (error) {{ result.textContent = error.message; }}
  finally {{ button.disabled = false; }}
}};
</script>
</html>""".encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(page)

        def show_analytics(self, query):
            """Compute the requested activity report only when its page is opened."""
            fields = parse_qs(query)
            dataset = fields.get("dataset", ["live"])[0]
            default_end = date.today().isoformat() if dataset == "live" else DEFAULT_END
            try:
                report = Analytics().report(
                    end=fields.get("end", [default_end])[0], dataset=dataset,
                    bucket=fields.get("bucket", ["hourly"])[0],
                    period=fields.get("period", ["24hours"])[0],
                    offset=fields.get("offset", ["0"])[0],
                    anchor=fields.get("anchor", [None])[0])
            except (ValueError, OverflowError):
                self.send_error(400, "Invalid date, dataset, bucket, period, offset, or anchor")
                return
            page = render_report(report).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(page)

        def phone_disconnected(self):
            """Returns:
                bool: Whether the phone cancelled its command wait or closed the connection.
            """
            try:
                readable, _, _ = select.select([self.connection], [], [], 0)
                return bool(readable) and self.connection.recv(1, socket.MSG_PEEK) == b""
            except OSError:
                return True

        def send_json(self, value, status=200):
            """Send a noncached JSON response, or an empty command-wait response."""
            body = b"" if status == 204 else json.dumps(value).encode()
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass  # The phone may cancel its wait when changing mode or leaving the app.

        def show_camera(self, path):
            """Serve the latest JPEG or its capture and receipt timestamps."""
            try:
                metadata, image = camera_images.latest()
            except FileNotFoundError:
                self.send_error(404, "No camera image received yet")
                return
            except (OSError, ValueError):
                self.send_error(503, "Camera storage unavailable")
                return
            is_image = path.endswith(".jpg")
            body = image if is_image else json.dumps(metadata).encode()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg" if is_image else "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def receive_camera(self):
            """Store a bounded JPEG upload; never operate the door from a snapshot."""
            if self.headers.get_content_type() != "image/jpeg":
                self.send_error(415, "Expected image/jpeg")
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 4 <= length <= MAX_IMAGE_BYTES:
                    raise ValueError("Invalid image size")
            except ValueError:
                self.send_error(400, "Expected a JPEG no larger than 2 MiB")
                return
            self.connection.settimeout(15)
            try:
                image = self.rfile.read(length)
                if len(image) != length:
                    raise ValueError("Incomplete image")
                request_id = self.headers.get("X-Capture-Request-ID")
                metadata = camera_images.save(image, self.headers.get("X-Captured-At", ""), request_id)
                try:
                    inference = door.obstruction_checker.inference_result(image)
                    inference["checked_at"] = datetime.now(timezone.utc).isoformat()
                    metadata = camera_images.rename_classified(metadata, inference)
                except Exception as error:
                    if request_id:
                        camera_commands.fail(request_id, error)
                    door.obstruction_checker.log("photo classification failed; kept %s: %s" %
                                                 (metadata["filename"], error))
                    self.send_json({"error": "Photo classification failed: %s" % error}, 503)
                    return
                if request_id:
                    camera_commands.complete(request_id, metadata)
            except (ValueError, OverflowError) as error:
                self.send_error(400, str(error))
                return
            except OSError:
                self.send_error(503, "Upload timed out or camera storage unavailable")
                return
            body = json.dumps(metadata).encode()
            self.send_response(201)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            """Apply a JSON API command or a token-protected website form command."""
            if self.path == "/camera":
                self.receive_camera()
                return
            if self.path not in ("/open", "/close", "/force-close", "/camera/capture", "/camera/inference", "/phone/status/request", "/phone/status", "/camera/settings", "/camera/model"):
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self.send_error(400)
                return
            if not 0 < length <= 1024:
                self.send_error(400)
                return
            body = self.rfile.read(length).decode("utf-8", "replace")
            is_json = self.headers.get_content_type() == "application/json"
            if is_json:
                try:
                    data = json.loads(body)
                    if not isinstance(data, dict):
                        raise ValueError("Expected a JSON object")
                except ValueError:
                    self.send_error(400, "Expected a JSON object")
                    return
            else:
                fields = parse_qs(body)
                if fields.get("token") != [token]:
                    self.send_error(403)
                    return
            if self.path == "/camera/model":
                try:
                    if not is_json:
                        raise ValueError("Expected JSON model selection")
                    door.obstruction_checker.select_model(data.get("model"))
                except ValueError as error:
                    self.send_json({"error": str(error)}, 400)
                    return
                except Exception as error:
                    self.send_json({"error": "Model switch failed: %s" % error}, 503)
                    return
                self.send_json(door.obstruction_checker.inference.status())
                return
            if self.path == "/camera/settings":
                try:
                    if not is_json:
                        raise ValueError("Expected JSON settings")
                    camera_settings.update(data.get("mode"), data.get("interval_seconds"))
                    self.send_json(camera_settings.exchange(), 202)
                except ValueError as error:
                    self.send_json({"error": str(error)}, 400)
                return
            if self.path == "/phone/status/request":
                try:
                    self.send_json(camera_commands.request_status(), 202)
                except RuntimeError:
                    self.send_json({"error": "The phone has a pending request. Try again shortly."}, 409)
                return
            if self.path == "/phone/status":
                try:
                    if not is_json:
                        raise ValueError("Expected JSON")
                    metrics = {}
                    for key in ("app_cpu_percent", "sample_ms", "battery_temperature_c", "battery_percent"):
                        value = data[key]
                        if value is None and key in ("battery_temperature_c", "battery_percent"):
                            metrics[key] = None
                        elif isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                            metrics[key] = value
                        else:
                            raise ValueError("Invalid phone metric")
                    if "diagnostics" in data:
                        metrics["diagnostics"] = validate_phone_diagnostics(data["diagnostics"])
                    camera_commands.complete_status(data["request_id"], metrics)
                except (KeyError, TypeError, ValueError) as error:
                    self.send_json({"error": str(error)}, 400)
                    return
                self.send_json({"received": True}, 201)
                return
            if self.path == "/camera/inference":
                if door.lock:
                    self.send_json({"error": "Wait for the door to stop moving before running inference."}, 409)
                    return
                try:
                    inference = door.obstruction_checker.check_photo()
                except Exception as error:
                    self.send_json({"error": "Photo/inference check failed: %s" % error}, 503)
                    return
                self.send_json(dict(inference, mock=False))
                return
            if self.path == "/camera/capture":
                try:
                    request = camera_commands.request_capture()
                except RuntimeError as error:
                    self.send_json({"error": str(error)}, 409)
                    return
                self.send_json(request, 202)
                return
            if self.path == "/open":
                door.open_door(source="website")
            elif self.path == "/force-close":
                door.force_close_door()
            else:
                door.close_door(source="website")
            if is_json:
                response = json.dumps({"open": bool(door.open), "busy": door.lock,
                                       "keep_closed": False,
                                       "close_pending": door.close_requested,
                                       "keep_open": door.website_override == "open"}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(response)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(response)
            else:
                self.send_response(303)
                self.send_header("Location", "/")
                self.send_header("Content-Length", "0")
                self.end_headers()

    class CameraServer(ThreadingHTTPServer):
        def service_actions(self):
            """Expire old captures even when no new photos are being uploaded."""
            try:
                camera_images.prune()
            except OSError as error:
                door.obstruction_checker.log("image cleanup failed: %s" % error)

    server = CameraServer((host, port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
