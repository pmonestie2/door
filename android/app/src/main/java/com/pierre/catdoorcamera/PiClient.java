package com.pierre.catdoorcamera;

import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.IOException;
import java.net.HttpURLConnection;
import java.net.URL;

/** Local HTTP transport. Each run gets its own cancellable client; discovered addresses last only for that run. */
final class PiClient {
    private final String base;
    private int failures;
    private String discovered;
    private volatile boolean cancelled;
    private volatile HttpURLConnection connection;

    PiClient(String base) { this.base = base; }

    /** Cancel the current upload or command wait when Stop is pressed. */
    void cancel() {
        cancelled = true;
        HttpURLConnection current = connection;
        if (current != null) current.disconnect();
    }

    /** Returns:
     *     JSONObject: The capture command, or null after an idle command wait.
     */
    JSONObject waitForCommand() throws Exception {
        return exchange("/camera/command", null, null, null, null);
    }

    /** Returns:
     *     JSONObject: Desired and acknowledged remote settings.
     * Raises:
     *     Exception: If the settings connection fails.
     */
    JSONObject settings(boolean pull, int intervalSeconds, JSONObject diagnostics) throws Exception {
        return exchange("/camera/settings?mode=" + (pull ? "pull" : "push")
                + "&interval_seconds=" + intervalSeconds + "&diagnostics="
                + java.net.URLEncoder.encode(diagnostics.toString(), "UTF-8"), null, null, null, null);
    }

    /** Upload the fresh JPEG and include its Pull request ID when present. */
    void upload(byte[] jpeg, String capturedAt, String requestId) throws Exception {
        exchange("/camera", jpeg, capturedAt, requestId, "image/jpeg");
    }

    /** Send measurements for the matching on-demand status request. */
    void uploadStatus(JSONObject metrics, String requestId) throws Exception {
        metrics.put("request_id", requestId);
        exchange("/phone/status", metrics.toString().getBytes("UTF-8"), null, null, "application/json");
    }

    /** Returns:
     *     JSONObject: Decoded server response, or null for HTTP 204.
     */
    private JSONObject exchange(String path, byte[] body, String capturedAt, String requestId, String contentType) throws Exception {
        if (cancelled) throw new IOException("Stopped");
        URL target = new URL(base + path);
        if (failures >= 2 && ("picat".equalsIgnoreCase(target.getHost())
                || "picat.local".equalsIgnoreCase(target.getHost()))) {
            discovered = null;
            try {
                discovered = PiDiscovery.lookup();
                android.util.Log.i("PiClient", "Refreshed picat.local to " + discovered);
            } catch (IOException unavailable) {
                // Keep trying normal DNS on networks without multicast.
                android.util.Log.w("PiClient", unavailable.toString());
            }
            failures = 0;
        }
        if (cancelled) throw new IOException("Stopped");
        if (discovered != null) {
            target = new URL(target.getProtocol(), discovered, target.getPort(), target.getFile());
        }
        HttpURLConnection current = (HttpURLConnection) target.openConnection();
        connection = current;
        try {
            if (cancelled) throw new IOException("Stopped");
            current.setConnectTimeout(5000);
            current.setReadTimeout(body == null ? 25000 : 10000);
            current.setUseCaches(false);
            current.setInstanceFollowRedirects(false);
            if (body != null) {
                current.setRequestMethod("POST");
                current.setDoOutput(true);
                current.setFixedLengthStreamingMode(body.length);
                current.setRequestProperty("Content-Type", contentType);
                if (capturedAt != null) current.setRequestProperty("X-Captured-At", capturedAt);
                if (requestId != null) current.setRequestProperty("X-Capture-Request-ID", requestId);
                try (OutputStream output = current.getOutputStream()) { output.write(body); }
            }
            int status = current.getResponseCode();
            failures = 0;
            if (status == 204 && body == null) return null;
            if (status != (body == null ? 200 : 201)) throw new IOException("Pi returned HTTP " + status);
            try (InputStream input = current.getInputStream(); ByteArrayOutputStream output = new ByteArrayOutputStream()) {
                byte[] buffer = new byte[4096];
                int count;
                while ((count = input.read(buffer)) != -1) {
                    if (output.size() + count > 65536) throw new IOException("Server response too large");
                    output.write(buffer, 0, count);
                }
                return new JSONObject(output.toString("UTF-8"));
            }
        } catch (IOException failure) {
            failures++;
            throw failure;
        } finally {
            current.disconnect();
            connection = null;
        }
    }
}
