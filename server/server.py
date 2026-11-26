"""
server.py

Receives data from the BLE bridge, keeps the latest reading and the
history in memory, computes session statistics and rows, sends push
notifications through ntfy.sh, logs raw samples to CSV, and serves the
dashboard and the session CSV download.
"""
import csv
import io
import logging
import os
import queue
import threading
import time
from collections import deque
from dotenv import load_dotenv

import requests
from flask import Flask, Response, jsonify, render_template, request

app = Flask(__name__)

# Hide the per-request access log (one line per message, about 15 per second).
# Errors are still shown. Set LOG_HTTP=1 in .env to see every request again.
if os.environ.get("LOG_HTTP", "0") != "1":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)

# Load variables from a .env file next to server.py (keep it out of git)
load_dotenv(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".env"))
NTFY_TOPIC = os.environ.get("NTFY_TOPIC", "")

DATA_DIR = "data"
CSV_PATH = os.path.join(DATA_DIR, "samples.csv")          # raw log of every message
FIELDS = ["received_at", "node", "ANGLE", "LED", "THR", "THR_MIN", "THR_MAX", "SPM", "ACT", "ACC", "GYRO", "RATE"]
SESSION_FIELDS = ["time_s", "angle_deg", "alert", "threshold_deg", "thr_min_deg", "thr_max_deg", "cadence_spm", "activity"]

DEFAULT_THR_MIN = -5.0
DEFAULT_THR_MAX = 15.0
current_thr_min = DEFAULT_THR_MIN
current_thr_max = DEFAULT_THR_MAX

HISTORY_SECONDS = 60          # angle history kept for the trend chart
STALE_AFTER_S = 1.5           # no data for this long: device considered offline
SESSION_IDLE_END_S = 30.0     # a session ends after this much silence
MAX_DT_S = 0.5                # longer gaps are not counted as time in posture
MIN_SESSION_FOR_PUSH_S = 10.0 # shorter sessions do not send an end-of-session push

# Push notifications through ntfy.sh. The topic comes from an environment
# variable, so it is not written in the code. Empty topic = notifications off.
NTFY_TOPIC = os.environ.get("NTFY_TOPIC", "")
NTFY_ALERT_MIN_INTERVAL_S = 30.0
_last_alert_push = 0.0

os.makedirs(DATA_DIR, exist_ok=True)

# All shared state below is protected by `lock`.
lock = threading.Lock()
latest = {"node": "--", "ANGLE": 0.0, "LED": 0, "THR": DEFAULT_THR_MAX,
          "THR_MIN": DEFAULT_THR_MIN, "THR_MAX": DEFAULT_THR_MAX, "STATUS": "waiting",
          "SPM": 0.0, "ACT": "--", "ACC": "", "GYRO": "", "RATE": 0.0, "rx_time": None}
history = deque()             # (timestamp, angle) for the trend chart
rx_times = deque()            # timestamps of received messages, for the rate
recal_flag = threading.Event()
csv_queue: queue.Queue = queue.Queue(maxsize=5000)


class Session:
    """Statistics and rows for one session, updated on every sample."""

    def __init__(self, now):
        self.start_ts = now
        self.start_str = time.strftime("%H:%M:%S", time.localtime(now))
        self.start_file = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        self.last = None              # timestamp of the last sample
        self.time_total = 0.0         # seconds covered by samples
        self.time_ok = 0.0            # seconds with |angle| within the threshold
        self.abs_sum = 0.0            # time-weighted sum of |angle|
        self.abs_max = 0.0
        self.alerts = 0               # rising edges of the alert flag
        self.alert_time = 0.0         # seconds with the alert flag on
        self.spm_sum = 0.0            # time-weighted sum of cadence (only when stepping)
        self.spm_time = 0.0           # seconds spent stepping
        self._led = 0                 # previous alert value, to detect edges
        self.rows = []                # one row per sample, for the CSV download

    def add(self, now, angle, led, thr_min, thr_max, spm, act):
        """Add one sample. Returns True when a new alert starts."""
        dt = min(now - self.last, MAX_DT_S) if self.last is not None else 0.0
        self.last = now
        a = abs(angle)
        self.time_total += dt
        if thr_min <= angle <= thr_max:
            self.time_ok += dt
        self.abs_sum += a * dt
        self.abs_max = max(self.abs_max, a)
        if spm > 0:
            self.spm_sum += spm * dt
            self.spm_time += dt
        new_alert = bool(led and not self._led)
        if new_alert:
            self.alerts += 1
        if led:
            self.alert_time += dt
        self._led = led
        self.rows.append({
            "time_s": round(now - self.start_ts, 2),
            "angle_deg": round(angle, 2),
            "alert": led,
            "threshold_deg": thr_max,
            "thr_min_deg": thr_min,
            "thr_max_deg": thr_max,
            "cadence_spm": round(spm),
            "activity": act,
        })
        return new_alert

    def summary(self):
        t = self.time_total
        return {
            "start": self.start_str,
            "duration_s": round(self.last - self.start_ts, 1) if self.last else 0.0,
            "correct_pct": round(100 * self.time_ok / t, 1) if t > 0 else 0.0,
            "mean_abs_deg": round(self.abs_sum / t, 1) if t > 0 else 0.0,
            "max_abs_deg": round(self.abs_max, 1),
            "alerts": self.alerts,
            "alert_time_s": round(self.alert_time, 1),
            "avg_spm": round(self.spm_sum / self.spm_time, 0) if self.spm_time > 0 else 0.0,
        }


session = None                # the session currently running, or None
finished = deque(maxlen=50)   # summaries of closed sessions
last_session = None           # rows and file name of the most recent closed session


def _push(title, body, priority, tags):
    """Send a push notification in a background thread. Header values must be ASCII."""
    if not NTFY_TOPIC:
        return

    def send():
        try:
            requests.post(
                f"https://ntfy.sh/{NTFY_TOPIC}",
                data=body.encode("utf-8"),
                headers={"Title": title, "Priority": priority, "Tags": tags},
                timeout=3,
            )
        except requests.RequestException:
            pass

    threading.Thread(target=send, daemon=True).start()


def _notify_alert(angle, thr_min, thr_max):
    """Alert push, rate-limited so that repeated alerts do not flood the phone.
    Must be called with `lock` held."""
    global _last_alert_push
    now = time.time()
    if now - _last_alert_push < NTFY_ALERT_MIN_INTERVAL_S:
        return
    _last_alert_push = now
    direction = "forward" if angle > thr_max else "backward"
    _push("Posture alert", f"Trunk tilted {direction} ({angle:+.0f} deg, safe: {thr_min:+.0f} to {thr_max:+.0f})",
          priority="high", tags="warning")


def _finish_session():
    """Close the current session and keep its summary and rows.
    Must be called with `lock` held."""
    global session, last_session
    if session is not None and session.last is not None:
        summary = {**session.summary(), "end": time.strftime("%H:%M:%S")}
        finished.append(summary)
        last_session = {"name": f"session_{session.start_file}.csv", "rows": session.rows}
        if summary["duration_s"] >= MIN_SESSION_FOR_PUSH_S:
            _push("Session ended",
                  f"Duration {summary['duration_s']:.0f} s, correct posture "
                  f"{summary['correct_pct']:.0f}%, alerts {summary['alerts']}",
                  priority="default", tags="white_check_mark")
    session = None


def _session_update(now, angle, led, thr_min, thr_max, spm, act):
    """Add one sample to the current session, starting a new one if needed.
    Must be called with `lock` held."""
    global session
    if session is not None and session.last is not None and now - session.last > SESSION_IDLE_END_S:
        _finish_session()
    if session is None:
        session = Session(now)
    if session.add(now, angle, led, thr_min, thr_max, spm, act):
        _notify_alert(angle, thr_min, thr_max)


def csv_writer():
    """Background thread that appends raw samples to samples.csv, so disk
    writes never block an HTTP request."""
    new_file = not os.path.exists(CSV_PATH)
    with open(CSV_PATH, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        if new_file:
            w.writeheader()
        while True:
            w.writerow(csv_queue.get())
            f.flush()


def parse_message(text: str) -> dict:
    """Split 'node_01#ANGLE:12.3#LED:0' into a dict."""
    parts = text.strip().split("#")
    rec = {"node": parts[0]}
    for p in parts[1:]:
        if ":" in p:
            k, v = p.split(":", 1)
            rec[k] = v
    return rec


def num(v, default=0.0):
    """Convert to float, returning a default when the value is missing or invalid."""
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


@app.route("/data", methods=["POST"])
def receive():
    """Entry point for the bridge. Handles three kinds of message:
    offline (device switched off), calibrating (no angle yet) and normal data."""
    rec = parse_message(request.get_data(as_text=True))
    status = rec.get("STATUS")
    now = time.time()

    if status == "offline":
        with lock:
            _finish_session()
            latest.update(ANGLE=0.0, LED=0, RATE=0.0, SPM=0.0, ACT="--",
                          STATUS="offline", rx_time=None)
            history.clear()
            rx_times.clear()
        return "ok", 200

    if "ANGLE" not in rec and status is None:
        return "invalid message", 400

    with lock:
        latest.update(node=rec.get("node", "--"), STATUS=status or "ok", rx_time=now)
        if "ANGLE" in rec:
            angle = num(rec["ANGLE"])
            led = int(num(rec.get("LED")))
            thr_min = num(rec.get("THR_MIN"), current_thr_min)
            thr_max = num(rec.get("THR_MAX"), current_thr_max)
            thr = num(rec.get("THR"), thr_max)
            spm = num(rec.get("SPM"))
            act = rec.get("ACT", "--")
            latest.update(
                ANGLE=angle, LED=led, THR=thr, THR_MIN=thr_min, THR_MAX=thr_max,
                SPM=spm, ACT=act,
                ACC=rec.get("ACC", ""), GYRO=rec.get("GYRO", ""),
                RATE=num(rec.get("RATE")),
            )
            history.append((now, angle))
            rx_times.append(now)
            _session_update(now, angle, led, thr_min, thr_max, spm, act)
        else:
            # Calibrating: no angle to show and no session to count yet
            latest.update(ANGLE=0.0, LED=0, SPM=0.0, ACT="--")
            history.clear()
        while history and now - history[0][0] > HISTORY_SECONDS:
            history.popleft()
        while rx_times and now - rx_times[0] > 2.0:
            rx_times.popleft()

    if "ANGLE" in rec:
        try:
            csv_queue.put_nowait({"received_at": time.strftime("%H:%M:%S"), **rec})
        except queue.Full:
            pass

    status_msg = "recalibrate" if recal_flag.is_set() else "ok"
    if recal_flag.is_set():
        recal_flag.clear()
    return jsonify({
        "status": status_msg,
        "thr_min": current_thr_min,
        "thr_max": current_thr_max,
    }), 200


@app.route("/api/state")
def state():
    """Single endpoint polled by the dashboard: latest reading, trend history,
    current session and the last few closed sessions."""
    now = time.time()
    with lock:
        # Close the session if the device has been silent for too long.
        if session is not None and session.last is not None and now - session.last > SESSION_IDLE_END_S:
            _finish_session()
        # Display watchdog: clears the angle and the chart, but not the session.
        if latest["rx_time"] is not None and now - latest["rx_time"] > STALE_AFTER_S:
            latest.update(ANGLE=0.0, LED=0, RATE=0.0, SPM=0.0, ACT="--",
                          STATUS="offline", rx_time=None)
            history.clear()
            rx_times.clear()
        cur = dict(latest)
        hist = [[round(t - now, 2), round(a, 2)] for t, a in history]
        rate_recent = len([t for t in rx_times if now - t <= 2.0]) / 2.0
        cur_session = session.summary() if session is not None and session.last is not None else None
        done = list(finished)[-5:]

    age = round(now - cur["rx_time"], 2) if cur["rx_time"] else None
    cur.pop("rx_time", None)
    cur.update(
        age_s=age,
        stale=age is None or age > STALE_AFTER_S,
        rx_hz=round(rate_recent, 1),
        history=hist,
        max_abs_60s=round(max((abs(a) for _, a in hist), default=0.0), 1),
        session=cur_session,
        finished=done,
    )
    return jsonify(cur)


@app.route("/download")
def download():
    """CSV of the running session, or of the most recent closed one."""
    with lock:
        if session is not None and session.last is not None:
            rows = list(session.rows)
            name = f"session_{session.start_file}_running.csv"
        elif last_session is not None:
            rows = list(last_session["rows"])
            name = last_session["name"]
        else:
            return "No session recorded yet", 404

    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=SESSION_FIELDS)
    w.writeheader()
    w.writerows(rows)
    return Response(
        buf.getvalue(),
        mimetype="text/csv",
        headers={"Content-Disposition": f'attachment; filename="{name}"'},
    )


@app.route("/api/recalibrate", methods=["POST"])
def recalibrate():
    """Ask the bridge to recalibrate on its next post."""
    recal_flag.set()
    return jsonify(ok=True)


@app.route("/api/settings", methods=["GET", "POST"])
def settings():
    """Get or update safe zone threshold angles."""
    global current_thr_min, current_thr_max
    if request.method == "POST":
        data = request.get_json(silent=True) or {}
        try:
            t_min = float(data.get("thr_min", current_thr_min))
            t_max = float(data.get("thr_max", current_thr_max))
            if -90 <= t_min < t_max <= 90:
                with lock:
                    current_thr_min = t_min
                    current_thr_max = t_max
                    latest.update(THR_MIN=t_min, THR_MAX=t_max, THR=t_max)
                return jsonify(ok=True, thr_min=t_min, thr_max=t_max)
            return jsonify(error="Invalid range: min must be strictly less than max (-90 to 90)"), 400
        except (ValueError, TypeError):
            return jsonify(error="Invalid numeric values"), 400

    with lock:
        return jsonify(thr_min=current_thr_min, thr_max=current_thr_max)


@app.route("/")
def index():
    return render_template("index.html")


if __name__ == "__main__":
    threading.Thread(target=csv_writer, daemon=True).start()
    if NTFY_TOPIC:
        print(f"Notifications enabled on ntfy.sh topic: {NTFY_TOPIC[:4]}...")
    else:
        print("Notifications disabled (set NTFY_TOPIC to enable them)")
    try:
        app.run(host="0.0.0.0", port=5000, threaded=True)
    except KeyboardInterrupt:
        print("\n[SERVER] Closed cleanly.")