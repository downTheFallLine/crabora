#!/usr/bin/env python3
"""Offline tests for flamingo.py, on a simulated 18-servo bus.

They prove which servos get commanded and that the foot always comes
back down, NOT that it really leaves the floor. That needs eyes.

    python3 flamingo/test_flamingo.py
"""

import os
import sys
import unittest
from unittest import mock

try:
    import scservo_sdk  # noqa: F401
except ImportError:                       # a Mac without the servo SDK
    sys.modules["scservo_sdk"] = mock.MagicMock()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flamingo as fl  # noqa: E402
import gait_lib as g  # noqa: E402
from stand import pose_counts  # noqa: E402

FEMUR2 = 22


class FakeBus:
    """Servos that jump to their goal at once. Records every write."""

    def __init__(self, height=100.0):
        self.goal, self.pos, self.torque = {}, {}, {}
        counts = pose_counts(fl.pose_stand(height, fl.FOOT_OUT))
        for leg in g.ALL_LEGS:
            for d, _ in fl.JOINTS:
                self.goal[leg * 10 + d] = self.pos[leg * 10 + d] = counts[d]
                self.torque[leg * 10 + d] = 1
        self.writes = []
        self.volts = lambda sid: 7.4
        self.stuck = lambda sid, goal: False
        self.joints = {d: {leg: (leg * 10 + d, "port") for leg in g.ALL_LEGS}
                       for d, _ in fl.JOINTS}

    def read1ByteTxRx(self, port, sid, addr):
        assert addr == g.ADDR_TORQUE_ENABLE
        return self.torque[sid], g.COMM_SUCCESS, 0

    def read2ByteTxRx(self, port, sid, addr):
        return {g.ADDR_GOAL_POSITION: self.goal[sid],
                g.ADDR_PRESENT_POSITION: self.pos[sid],
                g.ADDR_MIN_ANGLE: 2048 - 700,
                g.ADDR_MAX_ANGLE: 2048 + 1000}[addr], g.COMM_SUCCESS, 0

    def write2ByteTxRx(self, port, sid, addr, val):
        self.writes.append((sid, addr, val))
        if addr == g.ADDR_GOAL_POSITION:
            self.goal[sid] = val
            if not self.stuck(sid, val):
                self.pos[sid] = val
        return g.COMM_SUCCESS, 0

    def readTxRx(self, port, sid, start, length):
        data = [0] * length
        data[0], data[1] = self.pos[sid] & 0xFF, self.pos[sid] >> 8
        data[g.ADDR_PRESENT_VOLTAGE - start] = round(self.volts(sid) * 10)
        return data, g.COMM_SUCCESS, 0

    def goals(self):
        return [(s, v) for s, a, v in self.writes
                if a == g.ADDR_GOAL_POSITION]


def run(bus, **kw):
    kw.setdefault("hold", 0.3)
    return fl.run_flamingo(bus, bus.joints, log=lambda *a: None, **kw)


class Lift(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.home = self.bus.goal[FEMUR2]
        self.up = self.home - g.to_counts(fl.DEFAULT_LIFT)

    def assertUpThenHome(self):
        self.assertEqual(self.bus.goals(),
                         [(FEMUR2, self.up), (FEMUR2, self.home)])

    def test_moves_one_femur_up_and_back(self):
        res = run(self.bus)
        self.assertUpThenHome()
        self.assertEqual({s for s, _, _ in self.bus.writes}, {FEMUR2})
        self.assertIsNone(res["stopped"])
        self.assertTrue(res["down"])
        rise, _out = fl.foot_rise(100.0, fl.DEFAULT_LIFT)
        self.assertGreater(rise, 40)
        self.assertAlmostEqual(res["clearance"], rise, delta=2)

    def test_sag_puts_it_down(self):
        self.bus.volts = lambda sid: 6.3 if sid == 32 else 7.4
        res = run(self.bus, hold=5)
        self.assertIn("servo 32", res["stopped"])
        self.assertUpThenHome()

    def test_ctrl_c_puts_it_down(self):
        with mock.patch.object(fl, "wait", side_effect=KeyboardInterrupt):
            res = run(self.bus)
        self.assertEqual(res["stopped"], "interrupted")
        self.assertUpThenHome()

    def test_bus_error_puts_it_down(self):
        with mock.patch.object(fl, "wait", side_effect=g.BusError("x")):
            res = run(self.bus)
        self.assertIn("bus error", res["stopped"])
        self.assertUpThenHome()

    def test_stall_puts_it_down(self):
        self.bus.stuck = lambda sid, goal: goal == self.up
        with mock.patch("stand.MOVE_TIMEOUT", 0.2):
            res = run(self.bus)
        self.assertIn("stalled", res["stopped"])
        self.assertUpThenHome()

    def test_past_the_femur_limit_is_refused(self):
        self.bus.goal[FEMUR2] = 2048 - 690
        with self.assertRaises(fl.NotReady):
            run(self.bus)
        self.assertEqual(self.bus.writes, [])

    def test_enter_ends_the_pause(self):
        r, w = os.pipe()
        os.write(w, b"\n")
        with os.fdopen(r) as stdin, mock.patch.object(sys, "stdin", stdin):
            res = run(self.bus, hold=None)
        os.close(w)
        self.assertIsNone(res["stopped"])
        self.assertUpThenHome()


class Standing(unittest.TestCase):
    def check(self, bus):
        fl.check_standing(bus, bus.joints, 100.0)
        self.assertEqual(bus.writes, [])

    def test_standing_is_ready(self):
        self.check(FakeBus())

    def test_limp_joint(self):
        bus = FakeBus()
        bus.torque[43] = 0
        with self.assertRaisesRegex(fl.NotReady, "leg 4 tibia is limp"):
            self.check(bus)

    def test_joint_off_its_goal(self):
        bus = FakeBus()
        bus.pos[32] += 200
        with self.assertRaisesRegex(fl.NotReady, "leg 3 femur"):
            self.check(bus)

    def test_too_low(self):
        with self.assertRaisesRegex(fl.NotReady, "expected 100"):
            self.check(FakeBus(height=60.0))


if __name__ == "__main__":
    unittest.main()
