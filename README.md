# Trunk Inclination Monitoring During Running Prototype

![Demo del sistema di monitoraggio](docs/demo.gif)

A wearable posture monitor for runners. A Nordic Thingy:91 X, worn on the back, measures its own orientation with respect to gravity and reports the forward and backward trunk inclination in real time. When the lean stays outside a safe zone for one second, the runner gets an alert on the dashboard and on their phone.

This project was built for the *Pervasive Computing Lab* course at AAU Klagenfurt.

## What it does

- Estimates the **signed** trunk inclination (positive = leaning forward, negative = leaning backward) in the sagittal plane.
- Uses a **calibrated reference**: the runner stands upright, then leans forward once, so the sign works whatever the sensor's mounting orientation.
- Applies an adjustable **safe zone** (default −5° to +15°), editable from the dashboard, with presets for default, trail running and upright posture.
- Raises an alert only after the angle has been outside the zone for **1 second** (hold time), to avoid reacting to single jolts.
- Sends **push notifications** through [ntfy.sh](https://ntfy.sh) and sound/vibration in the browser.
- Logs each session (time in safe zone, mean and peak angle, alert count) and offers a **CSV download**.

## Architecture

```
Thingy:91 X (BMI270 IMU)
   │  BLE, Nordic UART Service
   ▼
ble_bridge.py   (laptop)   median filter → gravity estimate → inclination
   │  HTTP POST, 10 Hz
   ▼
server.py       (Flask)    state, sessions, CSV log, alerts
   │                ├── dashboard (any device on the same Wi-Fi)
   │                └── ntfy.sh push notifications
```

- **Firmware (Thingy:91 X).** The BMI270 is read by the Nordic nRF Connect SDK sensor sample on the nRF9151 and streamed as ASCII lines (`AX: 0.-114925; AY: …`). The connectivity bridge sample on the nRF5340 forwards those lines over BLE.
- **`server/ble_bridge.py`.** Connects to the device with `bleak`, parses the Zephyr-formatted values, computes the angle, the step cadence and the alert, and posts one message per tick to the server. Keyboard commands drive calibration.
- **`server/server.py`.** Flask application. Endpoints: `POST /data` (bridge messages), `GET /api/state` (current reading, last 60 s of history, sessions), `GET /download` (session CSV), `GET/POST /api/settings` (safe-zone limits), `POST /api/recalibrate`. Raw samples are written to CSV by a background thread.
- **`server/templates/index.html`.** Single-page dashboard. It polls `/api/state` every 200 ms and offers a *lean* view and a *level* view of the same angle, plus a 30-second trace.

## Signal processing

1. **Median filter** (window of 5 samples) on the accelerometer to remove single-sample spikes.
2. **Motion detection.** The bridge treats the device as moving when the acceleration norm departs from g by more than 1 m/s² or the gyroscope magnitude exceeds a threshold. Motion selects the filter time constant.
3. **Gravity estimate.** Two identical one-pole low-pass filters in cascade, with τ = 0.35 s while moving (heavy smoothing against step impacts) and τ = 0.08 s when still (fast settling during calibration).
4. **Inclination.** The gravity vector is projected onto the calibrated *up* and *forward* directions, and the angle is `atan2(⟨g, f⟩, ⟨g, u⟩)`. Upright gives 0°, and sideways sway does not change the angle.
5. **Cadence (experimental).** The vertical acceleration is high-passed, peaks above an adaptive threshold are counted as steps, and the cadence is averaged over the last intervals. Sessions are labelled Still, Walking or Running at 140 steps/min. In the recorded sessions this value is **not valid**: the step timing was computed from sample counts while lines arrived at 9–37 per second instead of 100 per second, so cadence and activity labels are excluded from the results.

The inclination measures the **sensor's** angle relative to the runner-defined reference. It is accurate only while the sensor stays fixed to the trunk.

## Requirements

- Python 3.10+
- Python packages: `bleak`, `requests`, `flask`, `python-dotenv`
- A Nordic Thingy:91 X running the BLE sensor firmware described above
- A laptop with Bluetooth Low Energy support

```bash
pip install bleak requests flask python-dotenv
```

## Setup

Create `server/.env` (it is ignored by git):

```
NTFY_TOPIC=your-private-topic-name   # optional; leave empty to disable push notifications
LOG_HTTP=0                           # set to 1 to log every HTTP request
```

## Running

Start the server first, then the bridge in a second terminal:

```bash
cd server
python server.py          # dashboard on http://<laptop-ip>:5000
python ble_bridge.py      # scans for the Thingy and connects
```

Open the dashboard from the laptop or from another device on the same network.

## Calibration

1. Keep the device still and upright on the back until the bridge prints `[BASELINE OK]`.
2. Lean forward (at least about 150 mG of lean), then type `f` and press Enter to record the forward direction. The bridge confirms with `[FORWARD REF OK]`.
3. Press Enter alone at any time to restart calibration. The dashboard also has a recalibration button.

## Evaluation status

- **Static check.** The angle was compared with a smartphone inclinometer at 0°, 10°, 20° and 30° (forward direction). The maximum error was 0.1°. This compares two instruments and does not establish the accuracy of the sensor in general.
- **Running session.** A three-minute session was recorded with the sensor on the back, with 88% of the time inside the safe zone and two alerts. The session has no independent reference.
- **Limitations.** Sensor fusion is not implemented, so accelerations during running can bias the estimate. The reference is fixed for the whole session. The detection constants (motion thresholds, cadence threshold) are provisional and have not been validated on a larger set of runs. Only the sagittal plane is measured.

The full write-up, including the derivation of the filters and the discussion of the time-base error found during analysis, is in the project report.

## Repository layout

```
server/
├── ble_bridge.py          BLE client, signal processing, sender thread
├── server.py              Flask server, sessions, CSV log, notifications
└── templates/
    └── index.html         Browser dashboard
```

## Authorship

Developed by Alice Bellenzier. AI assistants (Claude and ChatGPT) were used for drafting and debugging the Python code and for editing the report. All hardware tests, calibration, sensor placement, data analysis and interpretation were done me.
