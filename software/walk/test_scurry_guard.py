#!/usr/bin/env python3
"""Offline tests for scurry.py's low-voltage stop. No robot needed.

A fake Streamer hands run_scurry() made-up voltages, so this proves the
stop logic and its timing, NOT that 6.5 V is the right limit.

    python3 walk/test_scurry_guard.py
"""

import argparse
import os
import sys
import time
import unittest

try:
    import scservo_sdk  # noqa: F401
except ImportError:                       # a Mac without the servo SDK
    from unittest import mock
    sys.modules["scservo_sdk"] = mock.MagicMock()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scurry  # noqa: E402

LEGS = [1, 2, 3, 4, 5, 6]


class FakeStreamer:
    """volts(sid, seconds since the first frame) -> what that servo reads."""

    def __init__(self, volts):
        self.legs = LEGS
        self.sids = [leg * 10 + dg for leg, dg in scurry.read_order(LEGS)]
        self.volts_at = volts
        self.t0 = None
        self.reads = []
        self.frames = 0
        self.moves = 0

    def stream(self, frame, ref_frame=None):
        self.t0 = self.t0 or time.monotonic()
        self.frames += 1

    def sample(self, sid):
        t = time.monotonic() - self.t0
        self.reads.append((t, sid))
        return self.volts_at(sid, t)

    def move(self, frame):
        self.moves += 1

    def save_accel(self): pass
    def restore_accel(self): pass
    def set_motion(self, speed, accel=None): pass
    def lag_report(self): return {}


def run(volts):
    args = argparse.Namespace(
        distance=100.0, heading=0.0, period=1.6, stride=scurry.DEFAULT_STRIDE,
        duty=scurry.DEFAULT_DUTY, lift=scurry.DEFAULT_LIFT,
        height=scurry.DEFAULT_HEIGHT, foot_out=scurry.DEFAULT_FOOT_OUT,
        coxa_limit=scurry.DEFAULT_COXA_LIMIT, rate=scurry.DEFAULT_RATE,
        min_volts=6.5, lead=list(scurry.DEFAULT_LEAD))
    st = FakeStreamer(volts)
    out = scurry.run_scurry(st, scurry.plan(args, LEGS), args,
                            log=lambda *a, **k: None)
    return st, out


class Order(unittest.TestCase):
    def test_every_joint_once(self):
        order = scurry.read_order(LEGS)
        self.assertEqual(len(order), 18)
        self.assertEqual(len(set(order)), 18)

    def test_legs_3_and_4_never_unread_for_long(self):
        legs = [leg for leg, _ in scurry.read_order(LEGS)] * 2
        at = [i for i, leg in enumerate(legs) if leg in (3, 4)]
        self.assertLessEqual(max(b - a for a, b in zip(at, at[1:])), 3)


class Guard(unittest.TestCase):
    def test_one_dip_is_forgiven(self):
        g = scurry.SupplyGuard(6.5)
        self.assertIsNone(g.check(43, 6.3))
        self.assertEqual(g.recheck, 43)
        self.assertIsNone(g.check(43, 6.8))
        self.assertIsNone(g.recheck)
        self.assertEqual(g.lowest, 6.3)

    def test_low_twice_stops(self):
        g = scurry.SupplyGuard(6.5)
        g.check(43, 6.4)
        self.assertIn("servo 43", g.check(43, 6.4))

    def test_far_below_stops_at_once(self):
        self.assertIsNotNone(scurry.SupplyGuard(6.5).check(43, 6.0))

    def test_at_the_limit_is_fine(self):
        self.assertIsNone(scurry.SupplyGuard(6.5).check(43, 6.5))


class Run(unittest.TestCase):
    def test_steady_supply_finishes(self):
        st, out = run(lambda sid, t: 7.4)
        self.assertIsNone(out["stopped"])
        self.assertEqual(out["min_volts"], 7.4)
        self.assertEqual(st.frames, len(st.reads) + 1)  # last frame: no read

    def test_sag_on_legs_3_and_4_only(self):
        for low, label in ((6.3, "mild"), (5.5, "deep")):
            with self.subTest(label):
                st, out = run(lambda sid, t: low if t >= 0.5
                              and sid // 10 in (3, 4) else 7.4)
                self.assertIn("supply fell", out["stopped"])
                # 3 frames to reach the pair + 1 to confirm = 80 ms at
                # 50 Hz; the rest is slack for a busy machine.
                self.assertLess(st.reads[-1][0] - 0.5, 0.15)
                self.assertGreater(st.moves, 0)         # planted the feet


if __name__ == "__main__":
    unittest.main()
