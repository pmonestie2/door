# Cat Door Camera for Android

Native Java app for Android 5.1 (API 22) and newer, including the Nexus 6 on
Android 5.1–7.1. It uses Android's built-in camera and HTTP APIs, with no third-party runtime
libraries, Google account requirement, or rooting. The iPhone app remains available.

## Install on the phone

Copy `cat-door-camera.apk` from this directory to the phone and open it. On older
Android, allow **Settings → Security → Unknown sources** to install your own APK;
turn that setting back off afterward. On Android 8+, installation permission is
specific to the browser or file manager opening the APK. Alternatively, enable
USB debugging, connect by USB, authorize the Mac on the phone, and run:

```bash
~/Documents/code/android-tools/sdk/platform-tools/adb install -r cat-door-camera.apk
```

Allow Camera permission if asked. This app does not require Photos, storage,
microphone, or Google Photos permissions. It does not bypass an existing phone
PIN or Google account verification after factory reset.

## Use

1. Connect the phone to the Pi's Wi-Fi network and open Cat Door Camera.
2. Enter `http://picat.local:8080` or keep `http://picat:8080`. Both support
   [automatic network recovery](#network-recovery) in version 1.15.
3. Adjust the yellow crop rectangle using independent horizontal width and vertical
   height sliders, plus horizontal and vertical position sliders.
4. Leave the switch off for **Push** and choose an interval (1–60 seconds), or
   enable **Pull** to respond to the Pi. Tap **Start**. While running, change mode
   and Push interval from the Camera controls at `http://picat.local:8080`.
   Tap **Stop** before changing the server address or crop.
5. In Pull mode, click **Take photo** on the Pi website or run:
   `python3 /home/pi/door/pull_photo.py`.

After **Start**, capture runs in a foreground service with an ongoing notification.
The screen can sleep, the phone can be locked, and you can leave the app without
stopping Push/Pull capture. **Stop** in the app or notification releases the camera,
light, and CPU wake lock. Reopening the app shows the current run;
it does not start a second one. The crop preview is available while stopped; during
a run, the screen displays the latest captured crop.

On Android 6+, tap **Allow screen-off operation** once and approve the battery
optimization exemption. Without it, long idle/Doze periods may suspend network
access even though a foreground service is running. Keep the phone powered for
extended collection. Force-stop, reboot, or an Android process kill still ends
capture; open the app and tap Start again. The app does not silently restart the
camera after those events. All successful uploads are retained by
the Pi under `door/camera_images/`; the phone keeps only an in-memory thumbnail.
Nothing is added to the phone photo library or cloud backup. Settings persist.

Capture uses a full-resolution camera JPEG, not the low-resolution preview. The
app chooses the largest photo size matching the preview's aspect ratio, crops
at sensor resolution, and then limits the crop's longest side to 2560 pixels.
JPEG quality starts at 95%; it is reduced only when needed to fit the Pi's 2 MiB
upload limit. Extremely detailed scenes that still exceed the limit are reduced
in size. The upload status displays the actual output dimensions. Small crops
cannot contain more detail than the corresponding part of the sensor.

Silent still capture must be supported by the camera; otherwise the app shows
an error rather than making shutter noises. Photo capture restarts the offscreen
preview afterward, so it works with the screen locked. Check focus, crop alignment,
and orientation on the physical phone after updating.

Push skips an interval if an upload is still running. Pull uses the same waiting
HTTP connection and request IDs as iOS; there are no Pi changes required. Network
failures are shown on screen. Pull reconnects after a short delay. The app does
not operate the door or run obstruction inference.

## Build on this Mac

The Gradle launcher is deliberately outside the repository at
`~/Documents/code/gradlew`, with its companion files under
`~/Documents/code/gradle/wrapper/`. Java and the Android SDK are under
`~/Documents/code/android-tools/`. No system Java installation is required.

```bash
export JAVA_HOME="$HOME/Documents/code/android-tools/jdk/jdk-17.0.20.1+1/Contents/Home"
export ANDROID_HOME="$HOME/Documents/code/android-tools/sdk"
export GRADLE_USER_HOME="$HOME/Documents/code/android-tools/gradle-cache"
~/Documents/code/gradlew -p /Users/pierre/Documents/PI3/door/android assembleDebug
```

Output: `app/build/outputs/apk/debug/app-debug.apk`. The debug signing key is
created by the Android build tools on the Mac; keep it to update the installed
app without uninstalling. No app store or paid developer account is needed.
The project targets API 35 but keeps API 22 as its minimum, so the same APK
can run on an older phone. This is a directly installed personal app, not a
Google Play release. To use Android Studio instead,
open this directory and configure Gradle 8.9, Java 17, and Android SDK 35.

## Build verification

Version 1.15 passed the debug build, Android lint, APK signature verification,
and the standalone mDNS response tests. On a Nexus 5X running Android 8.1,
the app recovered after two failed attempts to resolve `picat`, kept the saved
URL, and answered a status request with the screen off. The Pi received two
photos and ran obstruction inference. Check framing and image quality whenever
you move the phone.

The project directory is mounted from the Pi. If Gradle stalls on that filesystem,
copy `settings.gradle`, `build.gradle`, `gradle.properties`, and the `app` sources
to a local directory such as `/tmp/catdoor-android-build`, and use that directory
with `-p` instead. This APK was built that way and copied back here.

## Capture light

Version 1.13 follows the Pi's `flash_enabled` setting. The Pi defaults to lighting
**every photo, day or night** via `CAMERA_FLASH_ENABLED` in `door.py`.
Pull commands carry the choice per photo; Push mode gets it from `/camera/settings`
and waits for an initial setting before capturing. Upgrade the Pi code before this app.
The lit preview gets **1.5 seconds**
to settle its exposure before taking the photo, then keeps the light on until the
JPEG arrives. It turns off before
processing or uploading, and stays off while waiting for Pull requests or between
Push captures. Stop, capture errors, and capture timeout also turn it off. This
works with the screen off. Door position does not control the light; a requested
photo can use it whether the door is raised or lowered.

Version 1.4 fixes the idle torch remaining on overnight.

The app migrates the old `http://pi3:8080` and `http://pi3.local:8080` defaults
to `http://picat.local:8080`. Other saved addresses are preserved.

## Version 1.2: screen-off operation

Capture and uploads now live in `CameraService`, with an offscreen preview surface
and fresh sensor-frame callbacks. They do not depend on a visible TextureView.
The app requests a camera foreground service, a partial CPU wake lock,
and (on newer Android) notification permission. No Photos/storage permissions are
added. The user can request a battery optimization exemption for reliable delivery
while idle. Background camera access on newer Android requires starting the run
from the visible app, which the Start button does.

## Version 1.3: photo quality and Push intervals

Full-resolution still capture replaces preview-frame uploads. The same saved crop
is applied before resizing. Push intervals are selectable and saved between runs;
10 seconds remains the default. Stop the run to change the interval. A slow photo
or upload skips intervening timer ticks instead of overlapping or queuing work.
Pull photos remain controlled by Pi capture requests. Version 1.10 also allows
mode and interval changes from the website during a run.

## Version 1.6: camera idle between Pull requests

Pull mode releases the camera and its preview surface while awaiting a Pi request,
and again immediately after receiving the captured JPEG. It opens the camera on
request and allows 1.5 seconds of preview settling before capture; this
also serves as the light warm-up. Camera errors, Stop, and frame timeout release it.
Push mode keeps its preview for periodic captures. Networking and the CPU wake lock remain
active so Pull requests can still arrive while the screen sleeps.

## Version 1.7: Wi-Fi power saving

Removed the high-performance Wi-Fi lock and unused Wi-Fi permissions. Android can
manage Wi-Fi power normally between requests. The CPU wake lock remains active
during a run for screen-off operation.

## Version 1.8: on-demand phone status

The Pi website's **Phone status** link requests fresh battery temperature, charge,
and camera-app CPU usage through the existing Pull connection. The app samples its
own CPU for two seconds without opening the camera, then returns the readings.
100% CPU means one fully occupied core; this excludes Android camera services.
There is no periodic metrics collection. Start the app in Pull mode to respond.

## Version 1.9: recover from camera stalls

A camera error or missing JPEG now releases the camera and resumes Pull polling
after two seconds, instead of stopping the service. The next request opens a fresh
camera session; the failed request still expires without a photo. Push retries on
its next tick. Old callbacks from a failed capture are ignored. Stop still stops
the service, and this does not add automatic restart after a process crash.


## Version 1.10: website mode and frequency controls

Start the Android app once, then use **Camera → Phone mode / Push interval →
Apply to phone** on the Pi homepage. Choose Push or Pull and any whole interval
from 1–60 seconds. The running phone checks for changes every two seconds in both
modes, including with the screen off. A change waits for any current photo/upload
to finish; it does not cancel that photo. Push still skips ticks while busy.
The website shows reported settings and whether a change is still queued.
The phone saves applied settings and shows them when reopened. Settings may be
queued while disconnected and apply when the phone reconnects. The Pi keeps its
queued settings until the web server restarts; the phone retains its saved settings.
This control requires the updated Android APK and Pi web server. It cannot start
a stopped app remotely. Phone status requests still require Pull mode.


## Version 1.11: independent crop width and height

The stopped app now has separate **Horizontal crop size (width)** and
**Vertical crop size (height)** sliders, each covering 20–100% of the preview.
The crop can be wide, tall, or any rectangle; its aspect ratio is unrestricted.
The yellow outline and uploaded JPEG use the same width, height, and position.
Existing crops are preserved by using the old size for both dimensions until
changed. Width and height persist separately. Stop to adjust the crop, then Start
again; Push/Pull mode and interval can still be changed from the website.


## Version 1.14: retained phone diagnostics

Phone status now includes app/device versions, active and saved mode, whether a
saved mode exists, the source of mode changes, capture/frame progress and age,
upload/check-in ages, failure counts, network state, battery/charging, wake lock,
Doze/battery optimization, and available memory. The last error and ten recent
start/stop, Pi mode-change, and distinct error events survive app restarts. An
unclean previous session is reported on next start; Android kills and power loss
cannot reliably record their cause.

The two-second settings poll sends a diagnostic snapshot in either
Push or Pull mode, independently of a pending capture/upload. Updated Pi code
shows its last received snapshot and timestamp even when a fresh status request
times out. These cached Pi snapshots are held in memory until a controller
restart; the phone's retained error/events are sent again on reconnection. Ages
are measured at snapshot time, so check the receipt timestamp before interpreting
them. Fresh two-second CPU sampling still requires Pull mode. No status response
proves the camera can take a photo.

Install the APK and update `door_camera.py`, `door_web.py`, and `door_ui.py` on the
Pi to see these diagnostics. Restarting the Pi controller loads those changes
and performs its normal startup lowering. The new app still captures with older
Pi code, which ignores the additional diagnostic fields. Network-state access is
a normal Android permission; no new runtime prompt is required.

## Network recovery

The phone connects to the Pi. After a router or Wi-Fi change, leave the app
running and check that both devices are on the same LAN. Guest networks can
block communication between devices or filter multicast traffic.

Starting in 1.15, the camera and settings connections track failures separately.
After two consecutive connection failures to `picat` or `picat.local`, the next
request asks for the IPv4 address of `picat.local` over multicast DNS (mDNS).
If no answer arrives, the app tries the saved hostname through Android again.
It repeats discovery if the address stops working. The discovered address stays
in memory until **Stop**. The saved URL never changes. Other hostnames and
numeric IP addresses use the configured URL without mDNS discovery.

### Check recovery without moving the door

1. Open [Phone status](http://picat.local:8080/phone-status) on the Pi website.
   Reload after a few seconds and check that **Last phone contact** advances.
   The last error and retry counts can remain visible after recovery.
2. If contact stays stale, confirm the app is running in **Pull** mode. Tap
   **Stop** and **Start** to clear the in-memory address and reconnect. Check
   Wi-Fi isolation and multicast settings if both hostnames still fail.
3. With the phone facing the doorway, select **Run inference** on the Pi website.
   Confirm a fresh photo and score. A heartbeat alone only confirms connectivity.

Version 1.15 sends full diagnostics with the settings poll. On-demand status
replies carry fresh CPU and battery metrics only, keeping each reply within the
Pi’s 1024-byte request limit.
