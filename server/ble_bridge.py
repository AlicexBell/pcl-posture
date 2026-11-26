"""
ble_bridge.py

Connects to the Thingy over Bluetooth Low Energy (Nordic UART Service),
parses the IMU samples, estimates the trunk inclination and forwards the
result to the Flask server every SEND_INTERVAL_SEC seconds.

Calibration (keyboard in the bridge terminal):
  - Enter        : recalibrate. Keep the device still and upright on the back.
  - f + Enter    : after "[BASELINE OK]", lean forward and press f + Enter.
                   This records the forward direction in the device frame, so
                   the sign works whatever the mounting orientation or rotation.
"""
import asyncio
import math
import re
import statistics
import sys
import threading
import time
from collections import deque

import requests
from bleak import BleakClient, BleakScanner

# Nordic UART Service (NUS) UUIDs
NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # write: bridge -> device
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # notify: device -> bridge

SERVER_URL = "http://127.0.0.1:5000/data"
NODE_ID = "node_01"

# Sampling and output
FS = 100.0                   # sensor sampling rate (Hz)
DT = 1.0 / FS
SEND_INTERVAL_SEC = 0.1      # 10 updates per second to the server

# Inclination and alert
DEFAULT_THR_MIN = -5.0       # degrees (backward lean limit)
DEFAULT_THR_MAX = 15.0       # degrees (forward lean limit)
ALERT_HOLD_S = 1.0           # the angle must stay outside the safe zone this long to alert
DEADBAND_DEG = 0.3           # ignore changes smaller than this
BASE_SAMPLES = 100           # 1 s at 100 Hz to build the baseline
MEDIAN_WINDOW = 5            # median filter length (removes isolated spikes)
FWD_MIN_MG = 150             # minimum forward lean (mG, perpendicular to up) to accept the reference

# Gravity estimation: two cascaded low-pass filters with an adaptive time constant
LP_TAU_MOVING = 0.35         # s, heavy smoothing while running (about 0.7 s delay)
LP_TAU_STILL = 0.08          # s, fast response when the device is still
MOTION_ACC_TOL = 1.0         # m/s^2, deviation of the norm from g that counts as motion
MOTION_GYRO = 25.0           # gyro magnitude that counts as motion (check the unit: deg/s or rad/s)

# Step detection (cadence)
HP_TAU = 0.25                # s, high-pass cutoff of about 0.6 Hz: keeps steps, removes drift
AMP_ALPHA = 0.01             # adaptation speed of the running amplitude (about 1 s)
PEAK_MIN_MS2 = 1.2           # m/s^2, minimum peak height (provisional, tune on real data)
PEAK_REL = 0.5               # threshold is also 50% of the running amplitude, if larger
PEAK_REFRACT_S = 0.25        # minimum time between two steps (max about 240 steps/min)
CADENCE_WINDOW = 8           # number of intervals averaged for the cadence
STILL_TIMEOUT_S = 2.0        # no steps for this long means not stepping
RUN_SPM = 140                # Walking/Running threshold (provisional, to validate)
G_MS2 = 9.80665

# Matches "AX: 0.-114925; AY: ..." : the six fields sent by the device
FIELD_RE = re.compile(r"(AX|AY|AZ|GX|GY|GZ):\s*([-\d.]+)")

# Events shared between threads
recal_requested = threading.Event()   # Enter in the terminal, or recalibrate from the server
fwd_requested = threading.Event()     # "f" + Enter in the terminal: record the forward lean
connected = threading.Event()         # set while the BLE link is up


def parse_zephyr(token: str) -> float:
    """Parse a Zephyr-formatted value: val1.val2, where val2 is printed as six
    signed digits. Examples: '0.-114925' -> -0.114925, '-2.-299700' -> -2.2997.
    The sign can be in the integer part, in the fractional part, or in both."""
    int_s, _, frac_s = token.partition(".")
    negative = int_s.startswith("-") or frac_s.startswith("-")
    value = abs(int(int_s or "0")) + abs(int(frac_s or "0")) / 1e6
    return -value if negative else value


def dot3(a: dict, b: dict) -> float:
    return a["X"] * b["X"] + a["Y"] * b["Y"] + a["Z"] * b["Z"]


def norm3(a: dict) -> float:
    return math.sqrt(dot3(a, a))


class Processor:
    """Turns raw IMU lines into an inclination angle, an alert flag,
    a step cadence and an activity label."""

    def __init__(self):
        self.lines = 0            # valid lines received (also used as the sample clock)
        self.bad = 0              # lines discarded
        self.payload = None       # last message ready to be sent to the server
        self.thr_min = DEFAULT_THR_MIN
        self.thr_max = DEFAULT_THR_MAX
        self.reset()

    def set_thresholds(self, thr_min: float, thr_max: float):
        """Update safe zone angle limits."""
        self.thr_min = thr_min
        self.thr_max = thr_max

    def reset(self):
        """Forget the calibration, the filter state and the step history."""
        self.payload = None       # no data until calibration is complete
        self.medbuf = {a: deque(maxlen=MEDIAN_WINDOW) for a in "XYZ"}
        self.base_vals = {a: [] for a in "XYZ"}
        self.up = None            # unit vector of gravity when upright (device frame)
        self.fwd = None           # unit vector of the forward direction (device frame), perpendicular to up
        self.g1 = None            # first low-pass stage (m/s^2)
        self.g2 = None            # second low-pass stage (m/s^2)
        self.published = 0.0      # angle sent to the server
        self.over_count = 0       # consecutive samples above the threshold
        # Step detection state
        self.lp_v = 0.0           # slow component of the vertical acceleration
        self.hp_prev1 = 0.0       # high-passed value one sample ago
        self.hp_prev2 = 0.0       # and two samples ago (to find peaks)
        self.amp = 0.0            # running amplitude estimate
        self.last_peak_n = -10**9 # sample index of the last step
        self.peak_times = deque(maxlen=CADENCE_WINDOW + 1)

    def clear(self):
        """Called when the link drops: stop sending stale data and reset."""
        self.payload = None
        self.reset()

    def feed(self, line: str):
        # Handle a calibration request before processing the new sample.
        if recal_requested.is_set():
            recal_requested.clear()
            fwd_requested.clear()
            self.reset()
            print("\n[RECALIBRATION] Keep the device still and upright...")

        fields = dict(FIELD_RE.findall(line))
        if len(fields) != 6:
            self.bad += 1
            return
        try:
            v = {k: parse_zephyr(s) for k, s in fields.items()}
        except ValueError:
            self.bad += 1
            return
        self.lines += 1

        # 1. Median filter on the accelerometer (m/s^2)
        for a in "XYZ":
            self.medbuf[a].append(v["A" + a])
        if len(self.medbuf["X"]) < MEDIAN_WINDOW:
            return
        acc = {a: statistics.median(self.medbuf[a]) for a in "XYZ"}

        # 2. Motion detection: the norm departs from g, or the gyro is spinning
        norm = math.sqrt(sum(x * x for x in acc.values()))
        gyro_mag = math.sqrt(v["GX"] ** 2 + v["GY"] ** 2 + v["GZ"] ** 2)
        moving = abs(norm - G_MS2) > MOTION_ACC_TOL or gyro_mag > MOTION_GYRO
        tau = LP_TAU_MOVING if moving else LP_TAU_STILL
        k = DT / (tau + DT)

        # 3. Gravity estimate: two one-pole low-pass filters in cascade
        if self.g1 is None:
            self.g1, self.g2 = dict(acc), dict(acc)
        for a in "XYZ":
            self.g1[a] += k * (acc[a] - self.g1[a])
            self.g2[a] += k * (self.g1[a] - self.g2[a])
        g_mg = {a: self.g2[a] * 1000.0 / G_MS2 for a in "XYZ"}   # milli-g

        # 4. Step detection on the vertical acceleration (projection on gravity)
        gnorm = math.sqrt(sum(self.g2[a] ** 2 for a in "XYZ")) or 1e-6
        a_vert = sum(acc[a] * self.g2[a] for a in "XYZ") / gnorm
        self._detect_step(a_vert)
        spm = self.cadence_spm()
        act = self.activity(spm)

        # 5. Baseline: median of the first BASE_SAMPLES gravity estimates -> "up"
        if self.up is None:
            for a in "XYZ":
                self.base_vals[a].append(g_mg[a])
            if len(self.base_vals["X"]) >= BASE_SAMPLES:
                base = {a: statistics.median(self.base_vals[a]) for a in "XYZ"}
                n = norm3(base) or 1e-6
                self.up = {a: base[a] / n for a in "XYZ"}
                fwd_requested.clear()   # a key pressed before the baseline does not count
                print("\n[BASELINE OK] Now lean forward and type f + Enter")
            return

        # 6. Forward reference: the lean direction perpendicular to "up"
        if fwd_requested.is_set():
            fwd_requested.clear()
            along = dot3(g_mg, self.up)
            perp = {a: g_mg[a] - along * self.up[a] for a in "XYZ"}
            mag = norm3(perp)
            if mag >= FWD_MIN_MG:
                self.fwd = {a: perp[a] / mag for a in "XYZ"}
                print(f"\n[FORWARD REF OK] lean {mag:.0f} mG")
            else:
                print("\n[FORWARD REF] lean forward more, then type f + Enter again")

        # Without the forward reference the sign is unknown: send a status, not an angle
        if self.fwd is None:
            self.payload = f"{NODE_ID}#STATUS:calibrating"
            return

        # 7. Signed inclination in the sagittal plane (up / forward).
        #    atan2 gives the angle of the gravity reading between "up" and "forward":
        #    positive when leaning forward, negative when leaning backward.
        #    Upright, the reading is along "up", so the angle is 0 by construction.
        signed = math.degrees(math.atan2(dot3(g_mg, self.fwd), dot3(g_mg, self.up)))
        if abs(signed - self.published) >= DEADBAND_DEG:
            self.published = signed

        # 8. Alert with hold time: the angle must stay outside the safe zone for ALERT_HOLD_S
        outside = (self.published < self.thr_min) or (self.published > self.thr_max)
        if outside:
            self.over_count += 1
        else:
            self.over_count = 0
        alert = 1 if self.over_count >= ALERT_HOLD_S * FS else 0

        # 9. Message for the server (the rate is appended by the sender thread)
        self.payload = (
            f"{NODE_ID}#ANGLE:{self.published:.1f}"
            f"#ACC:{g_mg['X']:.0f};{g_mg['Y']:.0f};{g_mg['Z']:.0f}"
            f"#GYRO:{v['GX']:.3f};{v['GY']:.3f};{v['GZ']:.3f}"
            f"#THR:{self.thr_max:.0f}#THR_MIN:{self.thr_min:.1f}#THR_MAX:{self.thr_max:.1f}#LED:{alert}#BASE:1"
            f"#SPM:{spm:.0f}#ACT:{act}"
        )

    def _detect_step(self, a_vert: float):
        """Find one peak per step in the high-passed vertical acceleration."""
        # High-pass: subtract a slow estimate of the vertical acceleration
        k = DT / (HP_TAU + DT)
        self.lp_v += k * (a_vert - self.lp_v)
        hp = a_vert - self.lp_v

        # Running amplitude, used for the adaptive threshold
        self.amp += AMP_ALPHA * (abs(hp) - self.amp)

        # A peak is the middle of three samples, above the threshold, and far
        # enough from the previous step. The middle sample is one sample late.
        mid = self.hp_prev1
        threshold = max(PEAK_MIN_MS2, PEAK_REL * self.amp)
        mid_n = self.lines - 2
        is_peak = (self.hp_prev2 < mid) and (mid >= hp) and (mid > threshold)
        far_enough = (mid_n - self.last_peak_n) * DT >= PEAK_REFRACT_S
        if is_peak and far_enough:
            self.peak_times.append(mid_n * DT)
            self.last_peak_n = mid_n

        self.hp_prev2, self.hp_prev1 = self.hp_prev1, hp

    def cadence_spm(self) -> float:
        """Steps per minute from the intervals between the last steps, or 0."""
        now = self.lines * DT
        if len(self.peak_times) < 3 or now - self.peak_times[-1] > STILL_TIMEOUT_S:
            return 0.0
        ts = list(self.peak_times)
        intervals = [b - a for a, b in zip(ts, ts[1:])]
        return 60.0 / (sum(intervals) / len(intervals))

    @staticmethod
    def activity(spm: float) -> str:
        """Provisional activity label based only on cadence."""
        if spm <= 0:
            return "Still"
        return "Running" if spm >= RUN_SPM else "Walking"


def sender(proc: Processor):
    """Runs in its own thread and posts to the server at a fixed rate,
    so a slow server never blocks the BLE callback."""
    session = requests.Session()
    last_lines, last_t = 0, time.time()
    tick = 0

    while True:
        time.sleep(SEND_INTERVAL_SEC)
        now = time.time()
        rate = (proc.lines - last_lines) / max(now - last_t, 1e-6)
        last_lines, last_t = proc.lines, now

        # Explicit status when disconnected or still calibrating
        if not connected.is_set():
            body = f"{NODE_ID}#STATUS:offline"
        elif proc.payload is None:
            body = f"{NODE_ID}#STATUS:calibrating"
        else:
            body = f"{proc.payload}#RATE:{rate:.0f}"

        tick += 1
        if tick % 10 == 0:       # status line once per second instead of every post
            state = "connected" if connected.is_set() else "offline"
            print(f"\rState: {state} | RX {rate:5.0f} lines/s | discarded {proc.bad:5d}   ",
                  end="", flush=True)
        try:
            r = session.post(SERVER_URL, data=body, timeout=0.5)
            if r.status_code == 200:
                try:
                    res_data = r.json()
                    if res_data.get("status") == "recalibrate":
                        recal_requested.set()
                    if "thr_min" in res_data and "thr_max" in res_data:
                        proc.set_thresholds(float(res_data["thr_min"]), float(res_data["thr_max"]))
                except (ValueError, TypeError):
                    if r.text.strip() == "recalibrate":
                        recal_requested.set()
        except requests.RequestException:
            pass


def make_handler(proc: Processor):
    """Build the BLE notification callback. BLE packets can split or merge
    lines, so the bytes are buffered until a newline arrives."""
    buf = ""

    def handler(_, data: bytearray):
        nonlocal buf
        buf += data.decode("utf-8", errors="ignore").replace("\r", "\n")
        if "\n" in buf:
            *complete, buf = buf.split("\n")
            for line in complete:
                line = line.strip()
                if line:
                    proc.feed(line)
        if len(buf) > 2048:      # no newline for a long time: drop the garbage
            buf = ""

    return handler


def listen_keyboard():
    """Enter alone recalibrates; 'f' + Enter records the forward lean."""
    while True:
        cmd = sys.stdin.readline().strip().lower()
        if cmd == "f":
            fwd_requested.set()
        else:
            recal_requested.set()


async def find_device():
    """Scan for the device by name or by the NUS service UUID."""
    devices = await BleakScanner.discover(timeout=6.0, return_adv=True)
    for d, adv in devices.values():
        name = (d.name or adv.local_name or "").lower()
        uuids = [u.lower() for u in (adv.service_uuids or [])]
        if "thingy" in name or "bridge" in name or NUS_SERVICE_UUID in uuids:
            return d
    return None


async def main():
    proc = Processor()
    threading.Thread(target=sender, args=(proc,), daemon=True).start()
    threading.Thread(target=listen_keyboard, daemon=True).start()

    try:
        while True:
            print("\nScanning BLE...")
            target = await find_device()
            if target is None:
                await asyncio.sleep(2)
                continue

            proc.clear()
            try:
                async with BleakClient(target) as client:
                    await client.start_notify(NUS_TX_UUID, make_handler(proc))
                    # Some firmware only starts streaming after a write on RX
                    try:
                        await client.write_gatt_char(NUS_RX_UUID, b"\n", response=False)
                    except Exception:
                        pass
                    connected.set()
                    print(f"\nConnected to {target.name or target.address}")
                    while client.is_connected:
                        await asyncio.sleep(0.5)
            except Exception as e:
                print(f"\n[BLE] {e}")
            finally:
                connected.clear()
                proc.clear()
            await asyncio.sleep(2)
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    print("\n[BLE BRIDGE] Closed cleanly.")