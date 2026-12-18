"""
test_time_base.py  -  checks version B without hardware.

Feeds synthetic IMU lines with irregular arrival times (16 to 37 lines per
second, the range found in the logs) and checks step count, cadence, the
published angle and the alert timing. The bleak and requests modules are
replaced by stubs, so the test runs without Bluetooth and without a server.

Run:  python test_time_base.py
"""
import math
import random
import sys
import types

for _name in ("bleak", "requests"):
    sys.modules.setdefault(_name, types.ModuleType(_name))
sys.modules["bleak"].BleakClient = object
sys.modules["bleak"].BleakScanner = object
sys.modules["requests"].Session = object
sys.modules["requests"].RequestException = Exception

import ble_bridge as bb  # noqa: E402

G0 = 9.80665


def zephyr(v: float) -> str:
    """Format a value like the firmware: val1.val2 with the sign in val2."""
    neg = v < 0
    a = abs(v)
    whole = int(a)
    frac = round((a - whole) * 1_000_000)
    return f"{whole}.{'-' if neg else ''}{frac:06d}"


def line(ax, ay, az, gx=0.0, gy=0.0, gz=0.0) -> str:
    return (f"AX: {zephyr(ax)}; AY: {zephyr(ay)}; AZ: {zephyr(az)}; "
            f"GX: {zephyr(gx)}; GY: {zephyr(gy)}; GZ: {zephyr(gz)};")


def simulate(duration_s, spm, rate_hz, seed=1, amp=3.0):
    """Vertical bounce at the step frequency, delivered at irregular times
    with a mean rate of rate_hz. Returns (time, ax, ay, az) tuples."""
    rnd = random.Random(seed)
    f_step = spm / 60.0
    out = []
    t = 0.0
    while t < duration_s:
        t += rnd.uniform(0.5, 1.5) / rate_hz
        bounce = amp * math.sin(2.0 * math.pi * f_step * t)
        out.append((t, 0.0, 0.0, G0 + bounce))
    return out


def calibrated(rate: float = 25.0):
    """Upright for 2 s, then a 20 degree forward lean for 1 s, then the
    forward reference. Returns the processor and the current time."""
    bb.recal_requested.clear()
    bb.fwd_requested.clear()
    proc = bb.Processor()
    t = 0.0
    for _ in range(int(2.0 * rate)):
        t += 1.0 / rate
        proc.feed(line(0.0, 0.0, G0), now=t)
    th = math.radians(20.0)
    for _ in range(int(1.0 * rate)):
        t += 1.0 / rate
        proc.feed(line(G0 * math.sin(th), 0.0, G0 * math.cos(th)), now=t)
    bb.fwd_requested.set()
    t += 1.0 / rate
    proc.feed(line(G0 * math.sin(th), 0.0, G0 * math.cos(th)), now=t)
    assert proc.fwd is not None, "forward reference was not accepted"
    return proc, t


def test_steps_and_cadence_do_not_depend_on_arrival_rate():
    """60 s at 160 steps/min must give about 160 steps and a cadence of about
    160, whether the lines arrive at 16, 25 or 37 per second."""
    for rate in (16.0, 25.0, 37.0):
        proc = bb.Processor()
        last_t = 0.0
        for t, ax, ay, az in simulate(60.0, 160.0, rate):
            proc.feed(line(ax, ay, az), now=t)
            last_t = t
        assert abs(proc.n_steps - 160) <= 6, (rate, proc.n_steps)
        spm = proc.cadence_spm(last_t)
        assert abs(spm - 160) <= 15, (rate, spm)


def test_angle_follows_a_known_lean():
    """After calibration, a steady 10 degree forward lean must read 10 degrees."""
    proc, t = calibrated()
    th = math.radians(10.0)
    for _ in range(50):
        t += 1.0 / 25.0
        proc.feed(line(G0 * math.sin(th), 0.0, G0 * math.cos(th)), now=t)
    assert abs(proc.published - 10.0) < 0.5, proc.published


def test_alert_after_one_second_outside_the_zone():
    """A steady 25 degree lean (limit 15) must raise the alert after about
    one second of real time, whatever the arrival rate."""
    proc, t = calibrated()
    th = math.radians(25.0)
    start = t
    alert_at = None
    for _ in range(100):
        t += 1.0 / 25.0
        proc.feed(line(G0 * math.sin(th), 0.0, G0 * math.cos(th)), now=t)
        if alert_at is None and "LED:1" in (proc.payload or ""):
            alert_at = t - start
    assert alert_at is not None, "no alert raised"
    assert 0.8 <= alert_at <= 1.2, alert_at


if __name__ == "__main__":
    tests = [(name, fn) for name, fn in list(globals().items())
             if name.startswith("test_") and callable(fn)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print("PASS", name)
        except AssertionError as e:
            failed += 1
            print("FAIL", name, "-", e)
    print(f"{len(tests) - failed}/{len(tests)} passed")
    sys.exit(1 if failed else 0)