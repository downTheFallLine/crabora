#!/usr/bin/env python3
"""Offline tests for glide.py, on test_flamingo's simulated bus.

    python3 flamingo/test_glide.py
"""

import unittest
from unittest import mock

from test_flamingo import FakeBus, g          # also stubs the servo SDK
import flamingo as fl
import glide as gl
from pose import foot_in_body_frame, pose_stand


def stepped_bus():
    """Legs 2, 4 and 6 already swung 30 degrees forward, as on the robot."""
    bus = FakeBus()
    for leg in (2, 4, 6):
        sid = leg * 10 + 1
        bus.goal[sid] = bus.pos[sid] = (
            2048 + g.FORWARD_SIGN[leg] * g.to_counts(30))
    return bus


def feet(frame):
    out = {}
    for leg in g.ALL_LEGS:
        p = gl.pose_of({d: frame[(leg, d)] for d, _ in gl.JOINTS})
        out[leg] = foot_in_body_frame(leg, p["coxa"], p["femur"], p["tibia"])
    return out


class Geometry(unittest.TestCase):
    def test_no_travel_changes_nothing(self):
        for leg in g.ALL_LEGS:
            for coxa in (-30.0, 0.0, 30.0):
                p = dict(pose_stand(100.0), coxa=coxa)
                q = gl.hold_foot(leg, p, 0.0)
                for k in p:
                    self.assertAlmostEqual(p[k], q[k], places=6)

    def test_agrees_with_walk(self):
        """walk.py ignores the 21 mm tangent offset, so only roughly."""
        from walk import planted_radius, stance_pose
        base = pose_stand(100.0)
        for leg in g.ALL_LEGS:
            a = gl.hold_foot(leg, base, 30.0)
            b = stance_pose(leg, 30.0, 100.0, planted_radius(base))
            for k in a:
                self.assertAlmostEqual(a[k], b[k], delta=3.0)

    def test_every_foot_stays_put_on_the_floor(self):
        for distance in (30.0, -30.0, 60.0):
            bus = stepped_bus()
            home, limits = gl.read_home(bus, bus.joints)
            frames = gl.plan(home, limits, distance)
            start = feet(home)
            for i, frame in enumerate(frames, 1):
                moved = distance * i / len(frames)
                for leg, (x, y, z) in feet(frame).items():
                    x0, y0, z0 = start[leg]
                    self.assertAlmostEqual(x + moved, x0, delta=0.6)
                    self.assertAlmostEqual(y, y0, delta=0.6)
                    self.assertAlmostEqual(z, z0, delta=0.6)

    def test_past_a_limit_is_refused(self):
        bus = stepped_bus()
        home, limits = gl.read_home(bus, bus.joints)
        limits[(1, 1)] = (2040, 2056)
        with self.assertRaisesRegex(fl.NotReady, "leg 1's coxa"):
            gl.plan(home, limits, 30.0)


class Run(unittest.TestCase):
    def setUp(self):
        self.bus = stepped_bus()
        self.before = dict(self.bus.goal)
        self.home, limits = gl.read_home(self.bus, self.bus.joints)
        self.frames = gl.plan(self.home, limits, 30.0)

    def run_it(self, **kw):
        kw.setdefault("hold", 0.1)
        return gl.run_glide(self.bus, self.bus.joints, self.home, self.frames,
                            30.0, log=lambda *a: None, **kw)

    def at(self, frame):
        return {leg * 10 + d: v for (leg, d), v in frame.items()}

    def test_out_and_back(self):
        res = self.run_it()
        self.assertIsNone(res["stopped"])
        self.assertEqual(res["at"], 0)
        self.assertEqual(self.bus.goal, self.before)

    def test_stay(self):
        res = self.run_it(stay=True)
        self.assertEqual(res["at"], 30.0)
        self.assertEqual(self.bus.goal, self.at(self.frames[-1]))

    def test_sag_stops_where_it_is(self):
        self.bus.volts = lambda sid: 5.9
        res = self.run_it()
        self.assertIn("supply fell", res["stopped"])
        self.assertEqual(res["at"], 5.0)
        self.assertEqual(self.bus.goal, self.at(self.frames[0]))

    def test_stall_names_the_joint(self):
        self.bus.stuck = lambda sid, goal: sid == 51
        with mock.patch("stand.MOVE_TIMEOUT", 0.1):
            res = self.run_it()
        self.assertIn("5-coxa", res["stopped"])


if __name__ == "__main__":
    unittest.main()
