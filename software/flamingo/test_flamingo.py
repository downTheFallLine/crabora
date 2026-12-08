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
from pose import foot_in_body_frame  # noqa: E402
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
                # the real robot's limits, read 2026-12-08
                g.ADDR_MIN_ANGLE: {1: 1365, 2: 1138, 3: 512}[sid % 10],
                g.ADDR_MAX_ANGLE: {1: 2731, 2: 2958, 3: 3072}[sid % 10],
                }[addr], g.COMM_SUCCESS, 0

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
    kw.setdefault("lean", 0)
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
        self.assertEqual(res["stopped"], "x")
        self.assertUpThenHome()

    def test_stall_puts_it_down(self):
        self.bus.stuck = lambda sid, goal: goal == self.up
        with mock.patch("stand.MOVE_TIMEOUT", 0.2):
            res = run(self.bus)
        self.assertIn("stalled", res["stopped"])
        self.assertUpThenHome()

    def test_past_the_femur_limit_is_refused(self):
        self.bus.goal[FEMUR2] = 1200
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


class Lean(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.before = dict(self.bus.goal)

    def test_neighbours_wrap_round(self):
        self.assertEqual(fl.neighbours(2), [1, 3])
        self.assertEqual(fl.neighbours(1), [6, 2])
        self.assertEqual(fl.neighbours(6), [5, 1])

    def test_pushes_down_by_the_amount_asked(self):
        seen = {}

        def peek(*_a):
            seen.update(fl.measure_stance(self.bus, self.bus.joints,
                                          g.ALL_LEGS))
        with mock.patch.object(fl, "wait", side_effect=peek):
            run(self.bus, lean=6, lift=5)
        h = dict(seen)
        h[2] = fl.measure_stance(self.bus, self.bus.joints, g.ALL_LEGS)[2]
        self.assertAlmostEqual(h[1] - h[2], 6.0, delta=0.5)
        self.assertAlmostEqual(h[3] - h[2], 6.0, delta=0.5)

    def test_order_and_everything_restored(self):
        res = run(self.bus, lean=6)
        self.assertTrue(res["down"])
        order = [s for s, _ in self.bus.goals()]
        near = {12, 13, 32, 33}
        self.assertEqual(set(order[:4]), near)
        self.assertEqual(order[4:6], [FEMUR2, FEMUR2])
        self.assertEqual(set(order[6:]), near)
        self.assertEqual(self.bus.goal, self.before)

    def test_ctrl_c_restores_everything(self):
        with mock.patch.object(fl, "wait", side_effect=KeyboardInterrupt):
            run(self.bus, lean=6)
        self.assertEqual(self.bus.goal, self.before)

    def test_stays_leaned_if_the_foot_will_not_go_down(self):
        home = self.before[FEMUR2]
        self.bus.stuck = lambda sid, goal: sid == FEMUR2 and goal == home
        with mock.patch("stand.MOVE_TIMEOUT", 0.2):
            res = run(self.bus, lean=6)
        self.assertFalse(res["down"])
        self.assertNotEqual(self.bus.goal[12], self.before[12])


class Swing(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.home = self.bus.goal[FEMUR2]

    def test_lift_swing_plant(self):
        res = run(self.bus, swing=20, hold=0.1)
        self.assertTrue(res["down"])
        fwd = 2048 + g.to_counts(20)        # right side: CCW is forward
        self.assertEqual(self.bus.goals(), [
            (FEMUR2, self.home - g.to_counts(fl.DEFAULT_LIFT)),
            (21, fwd), (FEMUR2, self.home)])

    def test_left_side_is_mirrored(self):
        run(self.bus, leg=5, swing=20, hold=0.1)
        self.assertEqual(self.bus.goal[51], 2048 - g.to_counts(20))

    def test_negative_steps_back(self):
        run(self.bus, swing=20, hold=0.1)
        fl.check_standing(self.bus, self.bus.joints, 100.0)
        run(self.bus, swing=-20, hold=0.1)
        self.assertEqual(self.bus.goal[21], 2048)

    def test_too_far_is_refused(self):
        self.bus.goal[21] += g.to_counts(20)
        with self.assertRaises(fl.NotReady):
            run(self.bus, swing=20)
        self.assertEqual(self.bus.writes, [])

    def test_no_swing_if_the_supply_sags(self):
        self.bus.volts = lambda sid: 5.9
        run(self.bus, swing=20)
        self.assertEqual(self.bus.goal[21], 2048)
        self.assertEqual(self.bus.goal[FEMUR2], self.home)

    def test_stall_mid_swing_plants_where_it_is(self):
        self.bus.stuck = lambda sid, goal: sid == 21
        self.bus.pos[21] = 2100
        with mock.patch("stand.MOVE_TIMEOUT", 0.2):
            res = run(self.bus, swing=20, hold=0.1)
        self.assertIn("coxa stalled", res["stopped"])
        self.assertEqual(self.bus.goal[21], 2100)
        self.assertEqual(self.bus.goals()[-1], (FEMUR2, self.home))
        self.assertTrue(res["down"])


class Step(unittest.TestCase):
    def foot(self, bus, leg, regs=None):
        regs = regs or bus.goal
        p = fl.pose_of({d: regs[leg * 10 + d] for d, _ in fl.JOINTS})
        return foot_in_body_frame(leg, p["coxa"], p["femur"], p["tibia"])

    def test_every_leg_lands_straight_ahead(self):
        for leg in g.ALL_LEGS:
            with self.subTest(leg=leg):
                bus = FakeBus()
                x0, y0, z0 = self.foot(bus, leg)
                res = run(bus, leg=leg, step=40, hold=0)
                self.assertTrue(res["down"])
                x, y, z = self.foot(bus, leg)
                self.assertAlmostEqual(x - x0, 40, delta=0.6)
                self.assertAlmostEqual(y, y0, delta=0.6)
                self.assertAlmostEqual(z, z0, delta=0.6)

    def test_never_lower_in_the_air_than_the_lift(self):
        for leg in g.ALL_LEGS:
            for step in (-40, 40, 60):
                air, _ = fl.step_goals(leg, 100.0, step, fl.DEFAULT_LIFT)
                p = fl.pose_of(air)
                z = foot_in_body_frame(leg, p["coxa"], p["femur"],
                                       p["tibia"])[2]
                rise, _out = fl.foot_rise(100.0, fl.DEFAULT_LIFT)
                self.assertGreater(z, -100.0 + rise - 1.0)

    def test_zero_undoes_a_swing(self):
        bus = FakeBus()
        before = dict(bus.goal)
        run(bus, swing=30, hold=0)
        run(bus, step=0, hold=0)
        for sid in before:
            self.assertAlmostEqual(bus.goal[sid], before[sid], delta=1)

    def test_stall_goes_back_then_down(self):
        bus = FakeBus()
        before = dict(bus.goal)
        bus.stuck = lambda sid, goal: sid == 21 and goal != before[21]
        with mock.patch("stand.MOVE_TIMEOUT", 0.2):
            res = run(bus, step=40, hold=0)
        self.assertIn("coxa stalled", res["stopped"])
        self.assertTrue(res["down"])
        self.assertEqual(bus.goal, before)
        self.assertEqual(bus.goals()[-1], (FEMUR2, before[FEMUR2]))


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
