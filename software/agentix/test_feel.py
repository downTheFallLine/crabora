#!/usr/bin/env python3
"""Offline tests for feel.py: made-up IMU traces, no robot needed.

They prove the detector's logic hangs together -- a tap is not a lift,
its own walking says nothing -- NOT that the thresholds suit the real
robot. That needs utils/record_handling.py logs.

    python3 agentix/test_feel.py
"""

import math
import os
import random
import sys
import tempfile
import time
import json
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from feel import Detector, Events, Reactor, for_browser  # noqa: E402

HZ = 100
DT = 1.0 / HZ


class Trace:
    """Feeds a Detector and collects what it fires."""

    def __init__(self, **th):
        self.d = Detector(th or None)
        self.t = 0.0
        self.fired = []

    def run(self, seconds, fn=None, **kw):
        n = int(round(seconds * HZ))
        for i in range(n):
            s = dict(ax=0.0, ay=0.0, az=1.0, gx=0.0, gy=0.0, gz=0.0)
            if fn:
                s.update(fn(i * DT, i))
            s.update({k: v for k, v in kw.items() if k in
                      ("amps", "amps_n", "amps_max", "moving")})
            for e in self.d.feed(self.t, **s):
                self.fired.append((round(self.t, 2), e))
            self.t += DT
        return self

    @property
    def kinds(self):
        return [e for _t, e in self.fired]


def rest(tr, s=1.5, **kw):
    return tr.run(s, **kw)


class DetectorTests(unittest.TestCase):
    def test_still_says_nothing(self):
        rng = random.Random(1)
        tr = Trace().run(10, lambda t, i: dict(
            ax=rng.gauss(0, 0.01), az=1 + rng.gauss(0, 0.01),
            gx=rng.gauss(0, 0.5)))
        self.assertEqual(tr.kinds, [])
        self.assertEqual(tr.d.state, "rest")

    def test_lift_then_set_down(self):
        tr = rest(Trace())
        # Upward push ~0.3 g for 0.3 s, then carried about (wobbling).
        tr.run(0.3, lambda t, i: dict(az=1.3, gx=8))
        tr.run(1.0, lambda t, i: dict(ax=0.1 * math.sin(20 * t), az=1.0,
                                      gy=15 * math.sin(9 * t)))
        self.assertEqual(tr.kinds, ["LIFTED"])
        tr.run(0.4, lambda t, i: dict(az=0.8))          # set down: a dip
        rest(tr, 2.0)
        self.assertEqual(tr.kinds, ["LIFTED", "SET_DOWN"])

    def test_tap_is_not_a_lift(self):
        tr = rest(Trace())
        tr.run(0.05, lambda t, i: dict(az=1.6, ax=0.3))   # a knock
        rest(tr, 1.0)
        self.assertEqual(tr.kinds, ["TAPPED"])

    def test_push_about_is_handled_quietly(self):
        tr = rest(Trace())
        # Slid sideways along the table: no upward push.
        tr.run(1.2, lambda t, i: dict(ay=0.1 * math.sin(10 * t), az=1.0,
                                      gz=12))
        rest(tr, 2.0)
        self.assertEqual(tr.kinds, [])

    def test_upside_down_once(self):
        tr = rest(Trace())
        tr.run(0.3, lambda t, i: dict(az=1.0 - 2 * (i / 30), gx=200))
        tr.run(2.0, lambda t, i: dict(az=-1.0))
        tr.run(2.0, lambda t, i: dict(az=-1.0))
        self.assertEqual(tr.kinds.count("UPSIDE_DOWN"), 1)
        self.assertNotIn("TILTED", tr.kinds)

    def test_tilt_fires_and_rearms(self):
        tr = rest(Trace())
        a = math.radians(60)
        tr.run(1.0, lambda t, i: dict(ay=math.sin(a), az=math.cos(a)))
        rest(tr, 3.0)
        tr.run(1.0, lambda t, i: dict(ay=math.sin(a), az=math.cos(a)))
        self.assertEqual(tr.kinds.count("TILTED"), 2)

    def test_shake(self):
        tr = rest(Trace())
        tr.run(1.0, lambda t, i: dict(ax=1.2 * math.sin(2 * math.pi * 5 * t),
                                      az=1.0, gy=250 * math.cos(2 * math.pi * 5 * t)))
        self.assertIn("SHAKEN", tr.kinds)

    def test_spin(self):
        tr = rest(Trace())
        tr.run(1.0, lambda t, i: dict(gz=300))
        self.assertIn("SPUN", tr.kinds)
        self.assertNotIn("SHAKEN", tr.kinds)

    def test_own_motion_is_ignored(self):
        tr = rest(Trace())
        tr.run(5.0, lambda t, i: dict(ax=0.6 * math.sin(2 * math.pi * 3 * t),
                                      az=1.0 + 0.5 * math.sin(2 * math.pi * 6 * t),
                                      gy=200 * math.sin(2 * math.pi * 3 * t),
                                      gz=180),
               moving=True)
        self.assertEqual(tr.kinds, [])

    def test_upside_down_reported_even_mid_motion(self):
        tr = rest(Trace())
        tr.run(1.0, lambda t, i: dict(az=-1.0), moving=True)
        self.assertEqual(tr.kinds, ["UPSIDE_DOWN"])

    def test_lift_by_load_while_standing(self):
        tr = Trace()
        tr.run(2.0, amps=2.0, amps_n=18, amps_max=0.3)      # holding a stand
        self.assertAlmostEqual(tr.d.load_base, 2.0)
        # Lifted gently -- too gently for the accelerometer -- but the
        # legs stop carrying weight.
        tr.run(1.0, amps=0.2, amps_n=18, amps_max=0.05)
        self.assertEqual(tr.kinds, ["LIFTED"])
        tr.run(1.0, amps=1.9, amps_n=18, amps_max=0.3)
        self.assertEqual(tr.kinds, ["LIFTED", "SET_DOWN"])

    def test_lift_by_load_during_a_walk(self):
        tr = rest(Trace())
        tr.run(1.0, amps=3.0, amps_n=12, amps_max=0.6, moving=True)
        tr.run(1.0, amps=0.4, amps_n=12, amps_max=0.08, moving=True)
        self.assertEqual(tr.kinds, ["LIFTED"])

    def test_sitting_down_is_not_a_lift(self):
        # Standing under load, then a sit/relax motion unloads the legs.
        tr = Trace()
        tr.run(2.0, amps=2.0, amps_n=18, amps_max=0.3)
        tr.run(1.0, moving=True)                 # feel.py passes no amps here
        tr.run(3.0, amps=0.05, amps_n=18, amps_max=0.01)
        self.assertEqual(tr.kinds, [])

    def test_cooldown(self):
        tr = rest(Trace())
        for _ in range(3):
            tr.run(0.05, lambda t, i: dict(az=1.6))
            rest(tr, 0.5)
        self.assertEqual(tr.kinds.count("TAPPED"), 1)


    def test_offset_sensor_still_says_nothing(self):
        # This MPU-6050 rests at ~1.035 g; a gentle +0.08 g lift on top
        # of that must still count, and resting noise must not.
        rng = random.Random(2)
        tr = Trace().run(5, lambda t, i: dict(
            az=1.035 + rng.gauss(0, 0.01), gx=rng.gauss(0, 0.3)))
        self.assertEqual(tr.kinds, [])
        tr.run(0.4, lambda t, i: dict(az=1.115, gx=30))
        tr.run(1.0, lambda t, i: dict(az=1.035 + 0.03 * math.sin(20 * t),
                                      gy=18 * math.sin(9 * t)))
        self.assertEqual(tr.kinds, ["LIFTED"])


# Real traces from the robot (utils/record_handling.py). Skipped if the
# logs are not in this checkout.
LOGS = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "..", "..", "doc", "imu-logs")


def replay(name):
    import csv
    path = os.path.join(LOGS, name)
    if not os.path.exists(path):
        raise unittest.SkipTest(f"no log {name}")
    d, fired = Detector(), []
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        amps = float(r["amps_total"]) if r["amps_total"] else None
        for e in d.feed(float(r["t_s"]), float(r["ax_g"]), float(r["ay_g"]),
                        float(r["az_g"]), float(r["gx_dps"]),
                        float(r["gy_dps"]), float(r["gz_dps"]),
                        amps=amps, amps_n=int(r["amps_servos"] or 0),
                        amps_max=float(r["amps_max"]) if r["amps_max"] else None,
                        moving=bool(r["motion"])):
            fired.append(e)
    return fired


class RecordedTraceTests(unittest.TestCase):
    def test_sitting_still_limp(self):
        self.assertEqual(replay("20261203-161211-lift-limp.csv"), [])

    def test_two_lifts_limp_brisk_and_gentle(self):
        self.assertEqual(replay("20261203-161359-lift-limp.csv"),
                         ["LIFTED", "SET_DOWN", "LIFTED", "SET_DOWN"])


class ReactorTests(unittest.TestCase):
    def _table(self, data):
        f = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(data, f)
        f.close()
        self.addCleanup(os.unlink, f.name)
        return f.name

    def test_shipped_table_loads(self):
        r = Reactor()
        self.assertIsNone(r.error)
        from feel import EVENT_TYPES
        for kind in EVENT_TYPES:
            out = r.react(kind)
            self.assertTrue(out["line"], kind)

    def test_grumpy_after_lots_of_handling(self):
        r = Reactor(self._table({"grumpy_after": 3, "events": {
            "LIFTED": {"lines": ["yay"], "grumpy": ["grr"]}}}))
        lines = [r.react("LIFTED")["line"] for _ in range(4)]
        self.assertEqual(lines[0], "yay")
        self.assertEqual(lines[-1], "grr")

    def test_no_line_twice_running(self):
        r = Reactor(self._table({"events": {"TAPPED": {"lines": ["a", "b"]}}}))
        lines = [r.react("TAPPED")["line"] for _ in range(10)]
        self.assertTrue(all(x != y for x, y in zip(lines, lines[1:])))

    def test_broken_file_keeps_last_good(self):
        path = self._table({"events": {"TAPPED": {"lines": ["ok"]}}})
        r = Reactor(path)
        with open(path, "w") as f:
            f.write('{"events": {"TAPPED": ')          # half-saved edit
        os.utime(path, (1, 1))
        self.assertEqual(r.react("TAPPED")["line"], "ok")
        self.assertIn("mistake", r.error)


class EventsTests(unittest.TestCase):
    def test_resume_after(self):
        hub = Events()
        a = hub.publish("reaction", event="LIFTED")
        hub.publish("reaction", event="SET_DOWN")
        self.assertEqual([e["event"] for e in hub.after(a["id"])], ["SET_DOWN"])
        self.assertEqual(hub.wait(hub.last_id, timeout=0.05), [])
        self.assertIn("age_s", for_browser(a))
        self.assertNotIn("mono", for_browser(a))

    def test_ids_keep_rising_across_restarts(self):
        # A tab reconnects with the last id it saw from the old run; the
        # new run's events must still come after it.
        old = Events()
        for _ in range(20):
            seen = old.publish("reaction", event="TAPPED")["id"]
        time.sleep(0.05)                     # a restart takes seconds
        new = Events()                       # service restarted
        ev = new.publish("reaction", event="LIFTED")
        self.assertGreater(ev["id"], seen)
        self.assertEqual([e["event"] for e in new.after(seen)], ["LIFTED"])


if __name__ == "__main__":
    unittest.main(verbosity=1)
