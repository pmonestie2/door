# Cat door


The task at hand: I needed a racoon proof cat door for my garage - Cheap amazon catdoor (even the RFID ones) do not work because eventually racoons break through them and get to the cat food.
My area has a lot of racoons - A vertical cat door exists, it was about 600$ last time I checked.

Solution: A Raspberry Pi controller for a actuator based vertical door
The cat carries a 1$ magnet - The detector, a very cheap magnetic field reader (MLX90393) has the advantage over RFID to have great range. In order for RFID to get range you needs a big antenna. No space and time to do this.

A **slight** complication: My cat (we call him bigcat) likes to hang at the door  (see pic below)
Given the actuator was a cheap, non custom made actuator from amazon, it is very powerfull. So if bigcat starts sleeping in the tunnel (in that case the magnetic field will stabilize) there is no way to know that the door will not "guillotine" the cat...
Before you ask: cheap IR detector is a pain to align and the RPI ones (at least the one I have) don't have enough range (if placed horizontally), or wide field (if palced vertically - I tried.

Solution 2: an old android phone with an app installed on it. Can be piloted by the RPI to take picture before closing the door (when the PI detects no magnetic field change) - On top of that, a custom made, CNN based binary classifier, to detect if there is obstruction on the closing path of the door.

The Pi controls all the logic, the mortor, the magnet sensor, the phone camera and finally the obstruction model.

A picture is worth a 1000 words:

![Cat door setup](docs/cat-door.jpeg)

## Using the door

The current installation uses a Raspberry Pi 3 running 64-bit Raspberry Pi OS
and a Nexus 5X camera. The Pi runs the controller and website as the
`catdoor.service` systemd service.

Open **[picat.local:8080](http://picat.local:8080)** on the local network.

| Control | What it does |
|---|---|
| **Open** | Opens the door and holds it open until Close, a schedule boundary, or restart. |
| **Close** | Clears the open hold and requests a fresh photo and obstruction check before closing. |
| **Force close (skip inference)** | Closes without a photo or obstruction check and clears the open hold. |
| **Take photo / Latest photo** | Requests a fresh capture / displays the latest upload. |
| **Run inference** | Checks a fresh photo without moving the door; shows its obstruction score and threshold. |
| **Recent Inferences** | Shows the last 20 classified uploads (restored from image filenames after restart; scores and thresholds unavailable for restored results), newest first, with model, classification, obstruction score, threshold, and a link to each image. |
| **Phone status** | Shows the last Android check-in and diagnostics in either mode (1.14+). Pull mode also supports a fresh battery and CPU reading. |
| **Activity graph** | Defaults to hourly activity over the last 24 hours; Previous / Next page through earlier windows with the same bucketing. Also offers daily, hour-of-day, and archived log views. |

Both Close controls return to automatic operation: the magnet or an active
keep-open schedule can reopen the door. Force close is ignored while a movement
or closing check holds the movement lock. The displayed position is the
controller's commanded state; there is no position sensor.

The Camera section also shows the latest completed inference from automatic or
manual checks, with its score, threshold, and check time. It refreshes automatically.

### Activity graph

The Activity Graph at `/analytics` counts inferred magnet visits from event logs.
Periods are **Last 24 hours**, **1 day**, **1 week**, **1 month**, and **6 months**.
Buckets can be chronological **Hourly**, **Daily**, or **Hour of day** (the same
clock hour summed across the selected window). Live events and archived 2023 logs
are separate datasets. Times use the Pi's local timezone.

**Previous** moves back one selected period; **Next** moves forward again. Both
preserve the dataset and bucketing. Next is disabled at the initial ending window.
**Latest** returns to the current window for live events, or the default ending
date for the archive, keeping the period and buckets.

Last 24 hours normally ends at the current time. Paging freezes that time so
Previous shows exactly the preceding 24 hours, including the same partial-hour
edges; Next returns to the original window even if time has passed. Selecting a
historical ending date instead shows that date's midnight-to-midnight window.
The other periods include the selected ending date. Month windows use calendar
months, with boundaries clamped for shorter months and leap years; adjacent
windows have no gaps or overlaps. **Show** applies the form selections and resets
paging. The displayed range identifies the window currently shown.

Empty bars mean no recorded events. A transit is a magnet visit, not a confirmed
passage or direction; motor opens/closes are shown separately.

### Automatic operation

The collar magnet triggers opening. The magnetic sensor periodically recalibrates
its baseline. Before automatic closing, the Pi requests a fresh phone photo and
checks it with the obstruction model. Closing requires a clear result and a final
check of the schedule, recent sensor activity, and minimum-open time.

Normal closing always pauses after `CLOSING_PAUSE_AFTER` powered seconds and
requests another fresh photo. It stays paused through obstructions or
capture/inference failures, then runs only the remaining motor time after a
clear result. The controller
keeps retrying while paused; Website Open can raise the door again. Magnet activity
is ignored during this partial-close pause because the motor disturbs the sensor.
Startup homing, explicit Force close, and the automatic maximum-open timeout bypass both photo checks.

An obstruction or failed check keeps the door open until the automatic
**15-minute maximum-open deadline**. At that deadline, the controller lowers
without either photo check, regardless of phone/inference failures, detected
obstructions, or sensor activity. If closing is paused, it runs only the remaining
motor time. Lowering starts at the deadline and takes up to `CLOSING_MOTOR_TIME`
additional seconds (currently 16). The timer starts after opening and settling;
magnet activity and failed checks do not extend it. Each actual reopening starts
a new timer. Timeout closes are logged as `CLOSE source=open_timeout`.

The maximum-open deadline is a deliberate tradeoff for this installation. The
actuator is powerful enough to injure a cat beneath the door, which is why normal
closing uses obstruction checks. However, leaving the door open indefinitely at
night lets raccoons into the house. The 15-minute fallback is intended to limit
that exposure in the rare case that the phone dies or stops responding. It does
not establish that the path is clear: the current implementation also closes
after the deadline when an image reports an obstruction, so the risk to a cat
under the door remains.

Deliberate website Open holds and active keep-open schedules remain exempt.
Releasing an Open hold with Close, or reaching the schedule end, starts a fresh
15-minute allowance for automatic operation. After closing, normal magnet opening
continues.

The whole photo/inference check has a **40-second timeout**, capped at the
remaining maximum-open allowance; errors retry after **5 seconds**, and late
results are discarded. A permanently stuck inference worker needs a service
restart to restore photo checks, but cannot prevent the maximum-open close.

**Starting or restarting the service lowers the door without an obstruction
check to establish its closed position.** Web controls become available after
that lowering and settling cycle. Restarting also clears manual holds.

## Phone camera

Install and configure the [Android app](android/README.md) or
[iPhone app](ios/README.md). Use `http://picat.local:8080` as the server address.
If Android already has `http://picat:8080` saved, keep it. The phone initiates
the connection, so the Pi needs no record of the phone’s IP address.

Android 1.15 automatically looks up `picat.local` over multicast DNS after two
consecutive connection failures with either hostname. A saved numeric IP stays
fixed. See [Android network recovery](android/README.md#network-recovery) for
how to check the connection after a Wi-Fi change.

Frame the doorway, select **Pull**, and tap **Start**.

- **Pull** is required for automatic obstruction checks. The phone waits on an
  HTTP long-poll connection, then captures and uploads a new photo when requested.
- **Push** takes periodic photos for collection. The web UI can change a running
  Android app's mode and Push interval, from 1–60 seconds. Changes apply after any
  current capture finishes. The iPhone app uses a 10-second Push interval.

Android continues with the screen off. Its crop has independent width, height,
and position controls; stop capture to adjust them, then start again. The rear
light is controlled by `CAMERA_FLASH_ENABLED` in `door.py` (default `True` for every
capture, day or night). Android 1.13 or later follows this Pi setting.
The iPhone app must remain active. See the app READMEs for installation, battery
settings, builds, and capture details.

Photos are uploaded to `camera_images/` on the Pi, not saved to the phone's photo
library. Every upload (Push, Pull, and manual capture) is saved under a temporary
random hash name, classified once, then renamed to
`cam_n5x_YY_DDD_HH_MM_SS_MODEL_obs.jpg` or `cam_n5x_YY_DDD_HH_MM_SS_MODEL_clear.jpg`, using the phone's
capture timestamp in Pi local time. `YY` is the two-digit year; `DDD` is the three-digit day of the year.
The model name (for example, `FT_MOBILENET` or `SCNN`) comes from that photo's inference result.
Failed classifications retain the temporary filename. No JSON sidecars are saved.

Captures expire 72 hours after the Pi receives them. Cleanup runs once per minute,
including when uploads stop, and covers legacy filenames too. Copy training samples
to the Mac before they expire. Closing checks reuse their requested upload's exact
classification instead of running inference twice.

## Configuration

Edit [`door.py`](door.py), then restart the service to load changes.

| Setting | Purpose |
|---|---|
| `KEEP_OPEN_START`, `KEEP_OPEN_END` | Daily keep-open interval in Pi local time, using `HH:MM`. An end at or before the start disables scheduling; intervals do not wrap overnight. |
| `OPEN_MIN_TIME` | Minimum time after opening and settling before automatic closing is eligible. |
| `MAX_OPEN_TIME` | Maximum automatic open time (900 seconds) before closing without photo checks; deliberate holds and schedules are exempt. |
| `CLOSE_CHECK_INTERVAL` | Delay after a completed classification before another automatic check. |
| `CLOSE_CHECK_RETRY_DELAY` | Delay after a photo or inference error. |
| `CLOSING_MOTOR_TIME` | Total powered lowering time, excluding the photo pause. |
| `CLOSING_PAUSE_AFTER` | Powered time before stopping to request the second clear photo. |

A schedule boundary clears the website hold. The current schedule values and
motor travel times are in the code; travel times must match the mechanism.
`CLOSE_CHECK_TIMEOUT` is in [`obstruction_checker.py`](obstruction_checker.py),
and image retention is controlled by `IMAGE_RETENTION_HOURS` in
[`door_camera.py`](door_camera.py).

## Running and maintaining the Pi

The repository is at `/home/pi/door`; its Python environment is at
`/home/pi/door-venv`.

On Pierre's Mac, `/Users/pierre/Documents/PI3` is the mounted Pi home directory;
`/Users/pierre/Documents/PI3/door` is the running application's source directory.
Edits there are already on the Pi and do not need an SCP/deployment copy.
Restart `catdoor` on the Pi to load Python changes.

```sh
systemctl status catdoor              # Service state
sudo systemctl restart catdoor        # Reload code/configuration; lowers the door
sudo systemctl stop catdoor           # Stop before running the controller manually
tail -f ~/door.log                    # Door events and inference results
tail -f ~/door-script.log             # Full output, including HTTP and Python errors
```

The service starts at boot and restarts after a process exit. It also runs the
website, so no separate web process is needed. The website/API has no login and
is intended for the local network.

Activity navigation status, 2026-11-29: Pierre restarted the controller after the
change. The live page was verified by following Previous and Next for all five
periods, confirming the original window and hourly bucketing were restored.
Ten graph-focused local tests passed, including rolling-time anchors, calendar
boundaries, and invalid navigation inputs. Two unrelated motor cases in
`test_only_magnet_opening_adds_a_transit` still fail because their mock clock lacks
a numeric `monotonic()` return value. Implementation is in `door_analytics.py`,
query handling in `door_web.py`, and regression checks in `test_door_analytics.py`.
Paging uses a nonpositive `offset` and a fixed local-time `anchor` for 24-hour
windows; month boundaries are calculated from the original ending window to
avoid date drift. No further deployment or restart is pending for this change.

For a manual start without homing, make sure the door is fully closed, then run:

```sh
sudo systemctl stop catdoor
/home/pi/door-venv/bin/python /home/pi/door/door.py --fast-start
```

`--fast-start` assumes a closed door and skips startup lowering. Hardware, sensor,
and web initialization still run. Without the flag, startup homes the door normally.

### Installation

| Hardware | Connection |
|---|---|
| MLX90393 magnetic sensor | I²C |
| Motor relay | BCM GPIO 27, inverted polarity |
| Direction relay | BCM GPIO 17 |
| Optional break-beam sensor | BCM GPIO 22; disabled in normal startup |
| Phone camera | Wi-Fi |

Enable I²C and give the service user GPIO/I²C access. With the repository at
`~/door`, prepare the environment and install the included service:

```sh
python3 -m venv ~/door-venv
~/door-venv/bin/python -m pip install --upgrade pip
~/door-venv/bin/python -m pip install numpy RPi.GPIO adafruit-blinka adafruit-circuitpython-mlx90393
~/door-venv/bin/python -m pip install -r ~/door/obstruction_model/requirements.txt \
  --extra-index-url https://download.pytorch.org/whl/cpu
sudo cp ~/door/catdoor.service /etc/systemd/system/catdoor.service
sudo systemctl daemon-reload
sudo systemctl enable --now catdoor
```

### Troubleshooting

| Symptom | What to check |
|---|---|
| Phone loses contact after a Wi-Fi change | Check that the phone and Pi share a LAN that allows multicast. Reload **Phone status** and check whether **Last phone contact** advances. |
| Photo request times out | Check phone power, Wi-Fi, and the saved server address. Confirm capture is running in Pull mode, then use **Take photo** to verify a fresh upload. |
| Door stays open | Website hold, schedule, sensor activity, and the check result in `~/door.log`. |
| Repeated “previous photo/inference check is still running” | The worker is stuck; restart the service, noting the startup lowering described above. |
| Website unavailable just after restart | Wait for startup lowering and settling to finish. |
| Camera light stays off during daytime | Install Android app version 1.12 or later; older versions used a night schedule. |

## Model and development

The Pi checks the exact photo requested for each closing attempt and reuses a
cached PyTorch classifier through a shared inference proxy. **SCNN** is
the default; the website's **Obstruction detection** selector can switch to **FT_MOBILENET**.
The selection applies to manual and automatic checks and survives restarts.
Each result includes the model name. Model scores are not calibrated probabilities, and
successful tuning does not establish performance on new scenes. Model details,
limitations, and the command for classifying a saved photo are in the
[obstruction model documentation](obstruction_model/README.md).

[Training runs on the Mac](training/README.md), with images and generated runs
under `~/Documents/code/CATDOOR_TRAINING/`. Training does not replace the deployed
weights automatically. SCNN, the simpler convolutional architecture trained from
scratch, is now the production default. It has its own
[training and fine-tuning guide](scratch_cnn/README.md);
[deployment and rollback](obstruction_model/README.md#deploy-a-retrained-candidate)
are separate from training. The `training/` scripts train the alternative MobileNet head.

| Code | Responsibility |
|---|---|
| [`door.py`](door.py) | Hardware, movement, schedules, and automatic control. |
| [`door_web.py`](door_web.py), [`door_ui.py`](door_ui.py) | Website and local HTTP API. |
| [`door_camera.py`](door_camera.py), [`pull_photo.py`](pull_photo.py) | Photo storage, phone settings, and capture requests. |
| [`obstruction_checker.py`](obstruction_checker.py) | Fresh-photo checks, background warm-up, and timeout handling. |
| [`obstruction_model/proxy.py`](obstruction_model/proxy.py) | Model selection, loading, and a shared prediction interface. |
| [`door_analytics.py`](door_analytics.py) | Activity reports from event logs; counts are inferred visits, not measured passage or direction. |

For scripts, the API accepts JSON POSTs. For example, this requests an ordinary
camera-checked close; HTTP success alone does not confirm the door has closed:

```sh
curl -H 'Content-Type: application/json' -d '{}' http://picat.local:8080/close
```

Run the controller tests with fake hardware and clocks:

```sh
cd ~/door
~/door-venv/bin/python -m unittest discover -s . -p 'test_*.py' -v
```
