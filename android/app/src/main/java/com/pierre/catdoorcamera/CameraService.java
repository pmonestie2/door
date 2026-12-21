package com.pierre.catdoorcamera;

import android.annotation.SuppressLint;
import android.app.*;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.SharedPreferences;
import android.content.pm.ServiceInfo;
import android.graphics.*;
import android.hardware.Camera;
import android.os.*;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.text.SimpleDateFormat;
import java.util.*;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Owns capture and networking independently of the visible activity. */
@SuppressWarnings("deprecation")
public final class CameraService extends Service {
    static final String START = "com.pierre.catdoorcamera.START";
    static final String STOP = "com.pierre.catdoorcamera.STOP";
    private static final int NOTIFICATION = 1;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private final ExecutorService worker = Executors.newFixedThreadPool(3);
    private final LocalBinder binder = new LocalBinder();
    private Camera camera;
    private SurfaceTexture surface;
    private PiClient client, settingsClient;
    private boolean piFlashEnabled, flashPolicyReceived, captureFlash;
    private String serverAddress;
    private JSONObject pendingSettings;
    private PowerManager.WakeLock cpuLock;
    private Listener listener;
    private boolean running, busy, pull, awaitingFrame;
    private int generation, captureSequence, width, height, rotation, uploaded;
    private float cropWidth, cropHeight, x, y;
    private int intervalMillis = 10000;
    private byte[] lastImage;
    private long startedElapsed, captureStartedElapsed, lastUploadElapsed, lastSettingsElapsed;
    private int captureFailures, pullFailures, settingsFailures;
    private String modeSource = "saved preference", captureStage = "idle";
    private String status = "Stopped", light = "Camera light off";

    interface Listener {
        void changed(boolean running, String status, String light, byte[] image);
    }

    final class LocalBinder extends Binder {
        /** Returns:
         *     CameraService: The same-process service, without starting capture.
         */
        CameraService getService() { return CameraService.this; }
    }

    /** Returns:
     *     IBinder: A local connection for displaying state and the latest crop.
     */
    @Override public IBinder onBind(Intent intent) { return binder; }

    /** Subscribe only while the activity is visible, avoiding a retained screen. */
    void setListener(Listener listener) { this.listener = listener; notifyScreen(); }

    /** Returns:
     *     boolean: Whether a capture run is active, including while the screen is off.
     */
    boolean isRunning() { return running; }

    /** Start only from an explicit foreground user action; never silently restart after a kill. */
    @Override public int onStartCommand(Intent intent, int flags, int startId) {
        if (intent != null && STOP.equals(intent.getAction())) stopCapture("Stopped");
        else if (intent != null && START.equals(intent.getAction()) && !running) startCapture();
        return START_NOT_STICKY;
    }

    /** Publish an ongoing notification, acquire the CPU wake lock, and start the chosen mode. */
    @SuppressLint("WakelockTimeout") // Held only during a user-started run; stop and destruction release it.
    private void startCapture() {
        try {
            NotificationManager manager = (NotificationManager) getSystemService(NOTIFICATION_SERVICE);
            if (Build.VERSION.SDK_INT >= 26) {
                NotificationChannel channel = new NotificationChannel("camera", "Cat door capture", NotificationManager.IMPORTANCE_LOW);
                manager.createNotificationChannel(channel);
            }
            int flags = PendingIntent.FLAG_UPDATE_CURRENT;
            if (Build.VERSION.SDK_INT >= 23) flags |= PendingIntent.FLAG_IMMUTABLE;
            PendingIntent open = PendingIntent.getActivity(this, 0, new Intent(this, MainActivity.class), flags);
            PendingIntent stop = PendingIntent.getService(this, 1, new Intent(this, CameraService.class).setAction(STOP), flags);
            Notification.Builder builder = Build.VERSION.SDK_INT >= 26
                    ? new Notification.Builder(this, "camera") : new Notification.Builder(this);
            Notification notification = builder.setSmallIcon(R.drawable.camera_icon)
                    .setContentTitle("Cat door camera running")
                    .setContentText("Capture and uploads continue with the screen off")
                    .setContentIntent(open).setOngoing(true)
                    .addAction(android.R.drawable.ic_media_pause, "Stop", stop).build();
            if (Build.VERSION.SDK_INT >= 30) startForeground(NOTIFICATION, notification, ServiceInfo.FOREGROUND_SERVICE_TYPE_CAMERA);
            else startForeground(NOTIFICATION, notification);
            PowerManager power = (PowerManager) getSystemService(POWER_SERVICE);
            cpuLock = power.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "CatDoorCamera:Capture");
            cpuLock.acquire();
            SharedPreferences settings = getSharedPreferences("camera", MODE_PRIVATE);
            pull = settings.getBoolean("pull", false);
            startedElapsed = SystemClock.elapsedRealtime();
            captureStartedElapsed = lastUploadElapsed = lastSettingsElapsed = 0;
            uploaded = captureFailures = pullFailures = settingsFailures = 0;
            modeSource = "saved preference";
            recordEvent("Started with " + (pull ? "Pull" : "Push") + "; previous state: "
                    + settings.getString("diagnosticState", "unknown"));
            settings.edit().putString("diagnosticState", "running; no clean stop recorded").apply();
            intervalMillis = Math.max(1, Math.min(60, settings.getInt("intervalSeconds", 10))) * 1000;
            float legacySize = settings.getFloat("size", 1);
            cropWidth = settings.getFloat("cropWidth", legacySize);
            cropHeight = settings.getFloat("cropHeight", legacySize);
            x = settings.getFloat("x", .5f); y = settings.getFloat("y", .5f);
            serverAddress = settings.getString("address", "http://picat.local:8080").replaceAll("/+$", "");
            client = new PiClient(serverAddress);
            settingsClient = new PiClient(serverAddress);
            flashPolicyReceived = false;
            if (!pull) openCamera();
            running = true;
            generation++;
            status = pull ? "Pull: waiting for Pi (screen may sleep)" : "Push: every " + (intervalMillis / 1000) + " seconds (screen may sleep)";
            updateCameraLight();
            notifyScreen();
            if (pull) waitForCommand(generation); else pushTick(generation);
            pollSettings(settingsClient);
        } catch (Exception error) { stopCapture("Could not start: " + error.getMessage()); }
    }

    /** Cancel network work and release the camera, torch, notification, and CPU wake lock. */
    private void stopCapture(String message) {
        recordEvent("Stopped: " + message);
        getSharedPreferences("camera", MODE_PRIVATE).edit().putString("diagnosticState", message).apply();
        running = false;
        generation++;
        busy = awaitingFrame = false;
        captureStage = "stopped";
        handler.removeCallbacksAndMessages(null);
        if (client != null) { client.cancel(); client = null; }
        if (settingsClient != null) { settingsClient.cancel(); settingsClient = null; }
        releaseCamera();
        if (cpuLock != null && cpuLock.isHeld()) cpuLock.release();
        light = "Camera light off";
        status = message;
        stopForeground(true);
        notifyScreen();
        stopSelf();
    }

    /** Release the sensor and preview surface so Pull mode can wait without camera work. */
    private void releaseCamera() {
        awaitingFrame = false;
        updateCameraLight();
        if (camera != null) {
            try { camera.setErrorCallback(null); camera.setPreviewCallback(null); }
            finally {
                try { camera.release(); }
                finally { camera = null; }
            }
        }
        if (surface != null) { surface.release(); surface = null; }
        light = "Camera light off";
    }

    /** Release resources even if Android stops the service. */
    @Override public void onDestroy() {
        listener = null;
        if (running) stopCapture("Android destroyed the running service");
        worker.shutdownNow();
        super.onDestroy();
    }

    /** Open a back-camera preview without depending on any Activity or screen surface. */
    private void openCamera() throws Exception {
        Camera.CameraInfo info = new Camera.CameraInfo();
        int selected = -1;
        for (int id = 0; id < Camera.getNumberOfCameras(); id++) {
            Camera.getCameraInfo(id, info);
            if (info.facing == Camera.CameraInfo.CAMERA_FACING_BACK) { selected = id; break; }
        }
        if (selected < 0) throw new Exception("No back camera");
        camera = Camera.open(selected);
        rotation = info.orientation; // Portrait view, matching the activity's crop coordinates.
        Camera.Parameters parameters = camera.getParameters();
        Camera.Size best = null;
        for (Camera.Size candidate : parameters.getSupportedPreviewSizes()) {
            if (best == null || Math.abs(candidate.width * candidate.height - 640 * 480)
                    < Math.abs(best.width * best.height - 640 * 480)) best = candidate;
        }
        width = best.width; height = best.height;
        parameters.setPreviewSize(width, height);
        parameters.setPreviewFormat(ImageFormat.NV21);
        Camera.Size picture = null;
        double previewRatio = (double) width / height;
        for (Camera.Size candidate : parameters.getSupportedPictureSizes()) {
            if (Math.abs((double) candidate.width / candidate.height - previewRatio) < .03
                    && (picture == null || (long) candidate.width * candidate.height > (long) picture.width * picture.height))
                picture = candidate;
        }
        if (picture == null) throw new Exception("No photo size matching the preview crop");
        parameters.setPictureSize(picture.width, picture.height);
        parameters.setJpegQuality(95);
        parameters.setRotation(0); // Keep sensor orientation; rotate the crop ourselves.
        if (!camera.enableShutterSound(false)) throw new Exception("This phone does not allow silent full-resolution photos");
        if (parameters.getSupportedFocusModes().contains(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE))
            parameters.setFocusMode(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE);
        camera.setParameters(parameters);
        updateCameraLight();
        surface = new SurfaceTexture(0);
        camera.setPreviewTexture(surface);
        camera.setErrorCallback((error, source) -> {
            if (source == camera) recoverCamera("Camera error " + error);
        });
        camera.startPreview();
    }

    /** Poll settings in either mode without interrupting a photo or upload. */
    private void pollSettings(PiClient connection) {
        if (!running || settingsClient != connection) return;
        final boolean reportedPull = pull;
        final int reportedInterval = intervalMillis / 1000;
        JSONObject snapshot;
        try { snapshot = diagnosticSnapshot(); }
        catch (Exception error) { recordError("Diagnostics: " + error); snapshot = new JSONObject(); }
        final JSONObject diagnostics = snapshot;
        worker.execute(() -> {
            JSONObject response = null;
            String failure = null;
            try { response = connection.settings(reportedPull, reportedInterval, diagnostics); }
            catch (Exception error) { failure = "Settings failed: " + error; }
            final String settingsError = failure;
            final JSONObject reply = response;
            final JSONObject settings = reply == null ? null : reply.optJSONObject("desired");
            handler.post(() -> {
                if (!running || settingsClient != connection) return;
                if (settingsError != null) { settingsFailures++; recordError(settingsError); }
                else lastSettingsElapsed = SystemClock.elapsedRealtime();
                if (reply != null && reply.opt("flash_enabled") instanceof Boolean) {
                    piFlashEnabled = reply.optBoolean("flash_enabled");
                    flashPolicyReceived = true;
                }
                pendingSettings = settings;
                if (settings != null && !busy) applySettings(settings);
                handler.postDelayed(() -> pollSettings(connection), 2000);
            });
        });
    }

    /** Apply valid settings between captures and restart only the mode's scheduling. */
    private void applySettings(JSONObject settings) {
        String mode = settings.optString("mode");
        int seconds = settings.optInt("interval_seconds", 0);
        if ((!"push".equals(mode) && !"pull".equals(mode)) || seconds < 1 || seconds > 60) return;
        boolean nextPull = "pull".equals(mode);
        if (pull == nextPull && intervalMillis == seconds * 1000) return;
        generation++;
        client.cancel();
        client = new PiClient(serverAddress);
        modeSource = "Pi website";
        recordEvent("Mode/settings changed by Pi website: " + (pull ? "Pull" : "Push")
                + " -> " + mode + ", interval " + seconds + "s");
        pull = nextPull;
        intervalMillis = seconds * 1000;
        getSharedPreferences("camera", MODE_PRIVATE).edit().putBoolean("pull", pull)
                .putInt("intervalSeconds", seconds).apply();
        if (pull) releaseCamera();
        status = pull ? "Pull: waiting for Pi" : "Push: every " + seconds + " seconds";
        notifyScreen();
        if (pull) waitForCommand(generation); else pushTick(generation);
    }

    /** Schedule timed captures without overlapping unfinished uploads. */
    private void pushTick(int run) {
        if (!running || generation != run) return;
        if (!busy && flashPolicyReceived) capture(null, run, piFlashEnabled);
        handler.postDelayed(() -> pushTick(run), intervalMillis);
    }

    /** Keep a command wait open to the Pi, independently of the screen lifecycle. */
    private void waitForCommand(int run) {
        if (!running || generation != run) return;
        PiClient connection = client;
        worker.execute(() -> {
            try {
                JSONObject command = connection.waitForCommand();
                handler.post(() -> {
                    if (running && generation == run && status.startsWith("Pull failed:")) {
                        status = "Pull: connected, waiting for Pi";
                        notifyScreen();
                    }
                });
                if (command != null && "status".equals(command.optString("command"))
                        && command.optString("request_id").matches("[0-9a-f]{32}")) {
                    connection.uploadStatus(phoneMetrics(), command.getString("request_id"));
                    handler.post(() -> { if (running && generation == run) waitForCommand(run); });
                    return;
                }
                handler.post(() -> {
                    if (!running || generation != run) return;
                    if (command == null) waitForCommand(run);
                    else if ("capture".equals(command.optString("command")) && command.optString("request_id").matches("[0-9a-f]{32}")
                            && command.opt("flash_enabled") instanceof Boolean)
                        capture(command.optString("request_id"), run, command.optBoolean("flash_enabled"));
                    else retry(run, "Unexpected Pi command");
                });
            } catch (Exception error) {
                handler.post(() -> { if (running && generation == run) { pullFailures++; retry(run, "Pull failed: " + error.getMessage()); } });
            }
        });
    }

    /** Returns:
     *     JSONObject: Fresh battery readings and app CPU over a two-second sample.
     * Raises:
     *     Exception: If sampling is interrupted or metrics cannot be encoded.
     */
    private JSONObject phoneMetrics() throws Exception {
        long elapsed = SystemClock.elapsedRealtime();
        long cpu = android.os.Process.getElapsedCpuTime();
        Thread.sleep(2000);
        long duration = SystemClock.elapsedRealtime() - elapsed;
        double cpuPercent = 100.0 * (android.os.Process.getElapsedCpuTime() - cpu) / duration;
        Intent battery = registerReceiver(null, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));
        // The Pi caps status POSTs at 1024 bytes. Full diagnostics travel in pollSettings.
        JSONObject metrics = new JSONObject();
        metrics.put("app_cpu_percent", cpuPercent);
        metrics.put("sample_ms", duration);
        metrics.put("battery_temperature_c", battery != null && battery.hasExtra(BatteryManager.EXTRA_TEMPERATURE)
                ? battery.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, 0) / 10.0 : JSONObject.NULL);
        int level = battery == null ? -1 : battery.getIntExtra(BatteryManager.EXTRA_LEVEL, -1);
        int scale = battery == null ? 0 : battery.getIntExtra(BatteryManager.EXTRA_SCALE, 0);
        metrics.put("battery_percent", level >= 0 && scale > 0 ? 100.0 * level / scale : JSONObject.NULL);
        return metrics;
    }

    /** Retain a small event history across app restarts for later diagnosis. */
    private void recordEvent(String message) {
        SharedPreferences saved = getSharedPreferences("camera", MODE_PRIVATE);
        String line = new Date().toString() + " · " + message.replace('\n', ' ');
        if (line.length() > 500) line = line.substring(0, 500);
        String[] previous = saved.getString("diagnosticEvents", "").split("\n");
        StringBuilder history = new StringBuilder(line);
        for (int i = 0; i < Math.min(previous.length, 9); i++)
            if (!previous[i].isEmpty()) history.append('\n').append(previous[i]);
        saved.edit().putString("diagnosticEvents", history.toString()).apply();
    }

    /** Keep the last failure after recovery, without filling the event history with retries. */
    private void recordError(String message) {
        SharedPreferences saved = getSharedPreferences("camera", MODE_PRIVATE);
        String bounded = message.length() > 500 ? message.substring(0, 500) : message;
        if (!bounded.equals(saved.getString("diagnosticError", ""))) recordEvent(bounded);
        saved.edit().putString("diagnosticError", bounded)
                .putString("diagnosticErrorAt", new Date().toString()).apply();
    }

    /** Returns:
     *     Object: Seconds since a monotonic event, or JSON null if it has not happened this run.
     */
    private Object ageSeconds(long elapsed) {
        return elapsed == 0 ? JSONObject.NULL : (SystemClock.elapsedRealtime() - elapsed) / 1000;
    }

    /** Read service state on the main thread, independently of capture and upload work.
     * Returns:
     *     JSONObject: Mode, progress, failures, power state, and retained event history.
     * Raises:
     *     Exception: If Android package information or JSON encoding is unavailable.
     */
    private JSONObject diagnosticSnapshot() throws Exception {
        SharedPreferences saved = getSharedPreferences("camera", MODE_PRIVATE);
        PowerManager power = (PowerManager) getSystemService(POWER_SERVICE);
        android.content.pm.PackageInfo info = getPackageManager().getPackageInfo(getPackageName(), 0);
        ActivityManager.MemoryInfo memory = new ActivityManager.MemoryInfo();
        ((ActivityManager) getSystemService(ACTIVITY_SERVICE)).getMemoryInfo(memory);
        JSONObject result = new JSONObject();
        result.put("app_version", info.versionName);
        result.put("android_version", Build.VERSION.RELEASE);
        result.put("device", Build.MANUFACTURER + " " + Build.MODEL);
        result.put("running", running);
        result.put("status", status);
        result.put("active_mode", pull ? "pull" : "push");
        result.put("saved_mode", saved.getBoolean("pull", false) ? "pull" : "push");
        result.put("saved_mode_present", saved.contains("pull"));
        result.put("mode_source", modeSource);
        result.put("interval_seconds", intervalMillis / 1000);
        result.put("server_address", serverAddress);
        result.put("busy", busy);
        result.put("capture_stage", captureStage);
        result.put("awaiting_camera_frame", awaitingFrame);
        result.put("camera_open", camera != null);
        result.put("capture_age_seconds", busy ? ageSeconds(captureStartedElapsed) : JSONObject.NULL);
        result.put("session_age_seconds", ageSeconds(startedElapsed));
        result.put("phone_uptime_seconds", SystemClock.elapsedRealtime() / 1000);
        result.put("last_upload_age_seconds", ageSeconds(lastUploadElapsed));
        result.put("last_settings_success_age_seconds", ageSeconds(lastSettingsElapsed));
        result.put("uploads", uploaded);
        result.put("capture_failures", captureFailures);
        result.put("pull_failures", pullFailures);
        result.put("settings_failures", settingsFailures);
        result.put("flash_policy_received", flashPolicyReceived);
        result.put("light", light);
        result.put("wake_lock_held", cpuLock != null && cpuLock.isHeld());
        result.put("screen_interactive", power.isInteractive());
        result.put("battery_optimization_exempt", Build.VERSION.SDK_INT >= 23
                ? power.isIgnoringBatteryOptimizations(getPackageName()) : JSONObject.NULL);
        result.put("device_idle", Build.VERSION.SDK_INT >= 23 ? power.isDeviceIdleMode() : JSONObject.NULL);
        result.put("power_save", power.isPowerSaveMode());
        Intent battery = registerReceiver(null, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));
        result.put("battery_plugged", battery == null ? JSONObject.NULL : battery.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0));
        result.put("battery_temperature_c", battery != null && battery.hasExtra(BatteryManager.EXTRA_TEMPERATURE)
                ? battery.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, 0) / 10.0 : JSONObject.NULL);
        int level = battery == null ? -1 : battery.getIntExtra(BatteryManager.EXTRA_LEVEL, -1);
        int scale = battery == null ? 0 : battery.getIntExtra(BatteryManager.EXTRA_SCALE, 0);
        result.put("battery_percent", level >= 0 && scale > 0 ? 100.0 * level / scale : JSONObject.NULL);
        android.net.ConnectivityManager connectivity = (android.net.ConnectivityManager) getSystemService(CONNECTIVITY_SERVICE);
        android.net.NetworkInfo network = connectivity.getActiveNetworkInfo();
        result.put("network_connected", network != null && network.isConnected());
        result.put("network_type", network == null ? "none" : network.getTypeName());
        result.put("network_metered", connectivity.isActiveNetworkMetered());
        result.put("available_memory_mb", memory.availMem / (1024 * 1024));
        result.put("low_memory", memory.lowMemory);
        result.put("last_error", saved.getString("diagnosticError", ""));
        result.put("last_error_at", saved.getString("diagnosticErrorAt", ""));
        result.put("recent_events", saved.getString("diagnosticEvents", ""));
        return result;
    }

    /** Delay reconnects after a command-channel failure. */
    private void retry(int run, String message) {
        recordError(message);
        status = message + ". Retrying…";
        notifyScreen();
        handler.postDelayed(() -> { if (running && generation == run && pull) waitForCommand(run); }, 2000);
    }

    /** Release a failed capture and keep the service available for the next request. */
    private void recoverCamera(String message) {
        if (!running) return;
        captureFailures++;
        captureStage = "idle after camera failure";
        recordError(message);
        captureSequence++;
        busy = awaitingFrame = false;
        try { releaseCamera(); }
        catch (RuntimeException error) {
            android.util.Log.w("CatDoorCamera", "Camera release failed", error);
        }
        android.util.Log.w("CatDoorCamera", message + "; resuming requests");
        if (pull) retry(generation, message);
        else { status = message + ". Retrying on next capture."; notifyScreen(); }
    }

    /** Illuminate the preview first so exposure can settle before capture. */
    private void capture(String requestId, int run, boolean flashEnabled) {
        if (!running || generation != run || busy) return;
        captureFlash = flashEnabled;
        busy = awaitingFrame = true;
        captureStartedElapsed = SystemClock.elapsedRealtime();
        captureStage = "opening/settling camera";
        boolean reopened = camera == null;
        try {
            if (reopened) openCamera();
        } catch (Exception error) {
            busy = false;
            captureFailures++;
            captureStage = "camera open failed";
            recordError("Could not open camera: " + error);
            releaseCamera();
            if (pull) retry(run, "Could not open camera: " + error.getMessage());
            else { status = "Could not open camera: " + error.getMessage(); notifyScreen(); }
            return;
        }
        boolean illuminated = updateCameraLight();
        notifyScreen();
        int capture = ++captureSequence;
        if (illuminated || reopened) handler.postDelayed(() -> takePhoto(requestId, run, capture), 1500);
        else takePhoto(requestId, run, capture);
    }

    /** Take the settled photo, keeping the light on until its JPEG is delivered. */
    private void takePhoto(String requestId, int run, int capture) {
        if (!running || generation != run || captureSequence != capture || !awaitingFrame) return;
        try {
            captureStage = "awaiting JPEG callback";
            camera.takePicture(null, null, (data, source) -> {
                if (!running || generation != run || captureSequence != capture || !awaitingFrame) return;
                awaitingFrame = false;
                captureStage = "encoding/uploading JPEG";
                updateCameraLight();
                notifyScreen();
                if (pull) releaseCamera();
                else {
                    try { source.startPreview(); }
                    catch (RuntimeException error) { recoverCamera("Camera preview restart failed: " + error.getMessage()); return; }
                }
                SimpleDateFormat formatter = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss.SSS'Z'", Locale.US);
                formatter.setTimeZone(TimeZone.getTimeZone("UTC"));
                String capturedAt = formatter.format(new Date());
                PiClient connection = client;
                final int frameRotation = rotation;
                final float frameCropWidth = cropWidth, frameCropHeight = cropHeight, cropX = x, cropY = y;
                worker.execute(() -> {
                    byte[] jpeg = null;
                    boolean success = false;
                    String result;
                    try {
                        jpeg = encodePhoto(data, frameRotation, frameCropWidth, frameCropHeight, cropX, cropY);
                        connection.upload(jpeg, capturedAt, requestId);
                        success = true;
                        BitmapFactory.Options dimensions = new BitmapFactory.Options();
                        dimensions.inJustDecodeBounds = true;
                        BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, dimensions);
                        result = "Photo uploaded: " + dimensions.outWidth + " × " + dimensions.outHeight;
                    } catch (Exception error) { result = "Capture/upload failed: " + error.getMessage(); }
                    final byte[] image = jpeg;
                    final boolean uploadedOK = success;
                    final String message = result;
                    handler.post(() -> {
                        if (!running || generation != run) return;
                        busy = false;
                        captureStage = uploadedOK ? "idle after upload" : "upload failed";
                        if (image != null) lastImage = image;
                        if (uploadedOK) { uploaded++; lastUploadElapsed = SystemClock.elapsedRealtime(); }
                        else { captureFailures++; recordError(message); }
                        status = message + " · " + uploaded + " uploads";
                        notifyScreen();
                        if (pendingSettings != null) applySettings(pendingSettings);
                        if (generation == run && pull) waitForCommand(run);
                    });
                });
            });
        } catch (RuntimeException error) {
            recoverCamera("Camera capture failed: " + error.getMessage());
            return;
        }
        handler.postDelayed(() -> {
            if (running && generation == run && captureSequence == capture && awaitingFrame) {
                recoverCamera("No fresh camera frames");
            }
        }, 10000);
    }

    /** Returns:
     *     byte[]: An upright photo with independent crop dimensions, up to 2560 pixels on its long side.
     * Raises:
     *     Exception: If the JPEG or crop orientation cannot be decoded.
     */
    private static byte[] encodePhoto(byte[] data, int rotation, float cropWidth, float cropHeight, float x, float y) throws Exception {
        if (data == null) throw new Exception("Camera returned no JPEG");
        BitmapRegionDecoder decoder = BitmapRegionDecoder.newInstance(data, 0, data.length, false);
        Bitmap cropped;
        try {
            // Map the portrait crop back into sensor coordinates, decoding only that region.
            // This avoids allocating two full 12-megapixel bitmaps on the old phone.
            Matrix toPortrait = new Matrix(); toPortrait.postRotate(rotation);
            RectF bounds = new RectF(0, 0, decoder.getWidth(), decoder.getHeight());
            toPortrait.mapRect(bounds);
            toPortrait.postTranslate(-bounds.left, -bounds.top);
            float left = x * bounds.width() * (1 - cropWidth), top = y * bounds.height() * (1 - cropHeight);
            RectF region = new RectF(left, top, left + cropWidth * bounds.width(), top + cropHeight * bounds.height());
            Matrix toSensor = new Matrix();
            if (!toPortrait.invert(toSensor)) throw new Exception("Invalid photo orientation");
            toSensor.mapRect(region);
            Rect pixels = new Rect(); region.roundOut(pixels);
            if (!pixels.intersect(0, 0, decoder.getWidth(), decoder.getHeight()))
                throw new Exception("Crop is outside the photo");
            BitmapFactory.Options options = new BitmapFactory.Options();
            options.inSampleSize = 1;
            while (Math.max(pixels.width(), pixels.height()) / (options.inSampleSize * 2) >= 2560)
                options.inSampleSize *= 2;
            cropped = decoder.decodeRegion(pixels, options);
        } finally { decoder.recycle(); }
        if (cropped == null) throw new Exception("Invalid camera JPEG");
        Matrix turn = new Matrix(); turn.postRotate(rotation);
        Bitmap upright = Bitmap.createBitmap(cropped, 0, 0, cropped.getWidth(), cropped.getHeight(), turn, true);
        if (upright != cropped) cropped.recycle();
        float scale = Math.min(1f, 2560f / Math.max(upright.getWidth(), upright.getHeight()));
        Bitmap resized = Bitmap.createScaledBitmap(upright, Math.max(1, Math.round(upright.getWidth() * scale)),
                Math.max(1, Math.round(upright.getHeight() * scale)), true);
        if (resized != upright) upright.recycle();
        try {
            ByteArrayOutputStream output = new ByteArrayOutputStream();
            for (int quality = 95; quality >= 75; quality -= 5) {
                output.reset();
                resized.compress(Bitmap.CompressFormat.JPEG, quality, output);
                if (output.size() <= 2 * 1024 * 1024) return output.toByteArray();
            }
            // Extremely detailed scenes can exceed the Pi's 2 MiB limit even at 75%.
            Bitmap smaller = Bitmap.createScaledBitmap(resized, Math.max(1, resized.getWidth() / 2),
                    Math.max(1, resized.getHeight() / 2), true);
            output.reset(); smaller.compress(Bitmap.CompressFormat.JPEG, 95, output); smaller.recycle();
            return output.toByteArray();
        } finally { resized.recycle(); }
    }

    /** Apply the Pi-selected light state during capture and exposure settling.
     * Returns:
     *     boolean: Whether the camera torch is enabled for this capture.
     */
    private boolean updateCameraLight() {
        if (camera == null) { light = "Camera light off"; return false; }
        boolean illuminate = running && awaitingFrame && captureFlash;
        try {
            Camera.Parameters parameters = camera.getParameters();
            List<String> modes = parameters.getSupportedFlashModes();
            String desired = illuminate ? Camera.Parameters.FLASH_MODE_TORCH : Camera.Parameters.FLASH_MODE_OFF;
            if (modes == null || !modes.contains(desired)) { light = "Camera light unavailable"; return false; }
            if (!desired.equals(parameters.getFlashMode())) { parameters.setFlashMode(desired); camera.setParameters(parameters); }
            light = "Camera light: " + (illuminate ? "ON for photo" : "OFF") + " · controlled by Pi";
        } catch (RuntimeException error) { light = "Camera light failed: " + error.getMessage(); return false; }
        return illuminate;
    }

    /** Publish state only to an attached, visible screen. */
    private void notifyScreen() { if (listener != null) listener.changed(running, status, light, lastImage); }
}
