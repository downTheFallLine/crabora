#!/usr/bin/env python3
"""Offline tests for stool.py, on test_flamingo's simulated bus.

    python3 flamingo/test_stool.py
"""

import unittest
from unittest import mock

from test_flamingo import FakeBus, g          # also stubs the servo SDK
import flamingo as fl
import stool as st


class Bus(FakeBus):
    """FakeBus, plus a current reading per servo."""
    amps = staticmethod(lambda sid: 0.1)

    def readTxRx(self, port, sid, start, length):
        data, comm, err = super().readTxRx(port, sid, start, length)
        raw = round(self.amps(sid) / g.AMPS_PER_COUNT)
        i = g.ADDR_PRESENT_CURRENT - start
        data[i], data[i + 1] = raw & 0xFF, raw >> 8
        return data, comm, err


class Stool(unittest.TestCase):
    def setUp(self):
        self.bus = Bus()
        self.before = dict(self.bus.goal)

    def run_it(self, **kw):
        kw.setdefault("hold", 0.1)
        return st.run_stool(self.bus, self.bus.joints, log=lambda *a: None,
                            **kw)

    def up(self):
        """Is any femur above where it started?"""
        return any(self.bus.goal[s] != self.before[s] for s in self.before)

    def test_three_femurs_up_together_and_back(self):
        res = self.run_it(lift=10)
        self.assertIsNone(res["stopped"])
        self.assertTrue(res["down"])
        self.assertEqual(res["reached"], 10)
        self.assertEqual({s for s, _, _ in self.bus.writes}, {22, 42, 62})
        self.assertEqual([s for s, _ in self.bus.goals()], [22, 42, 62] * 3)
        self.assertFalse(self.up())

    def test_other_tripod(self):
        self.run_it(lifted=g.TRIPOD_A)
        self.assertEqual({s for s, _, _ in self.bus.writes}, {12, 32, 52})

    def check_stops(self, text):
        res = self.run_it(lift=30, hold=5)
        self.assertIn(text, res["stopped"])
        self.assertLess(res["reached"], 30)
        self.assertTrue(res["down"])
        self.assertFalse(self.up())

    def lifted_past(self, deg):
        return self.before[22] - self.bus.goal[22] >= g.to_counts(deg)

    def test_sag_on_one_servo(self):
        self.bus.volts = lambda sid: (
            6.3 if sid == 32 and self.lifted_past(10) else 7.4)
        self.check_stops("servo 32")

    def test_overcurrent(self):
        self.bus.amps = lambda sid: (
            1.8 if sid == 52 and self.lifted_past(10) else 0.2)
        self.check_stops("leg 5 femur is drawing 1.8 A")

    def test_droop(self):
        self.bus.pos[12] += 120
        res = self.run_it()
        self.assertIn("leg 1 femur is drooping", res["stopped"])
        self.assertEqual(res["reached"], 0)

    def test_stall(self):
        self.bus.stuck = lambda sid, goal: (
            sid == 42 and goal != self.before[42])
        with mock.patch("stand.MOVE_TIMEOUT", 0.1):
            self.check_stops("leg 4's femur stalled")

    def test_ctrl_c(self):
        real = st.Watch.look

        def look(w):
            if self.lifted_past(10):
                raise KeyboardInterrupt
            return real(w)
        with mock.patch.object(st.Watch, "look", look):
            self.check_stops("interrupted")

    def test_past_the_limit_is_refused(self):
        self.bus.goal[42] = 1200
        with self.assertRaises(fl.NotReady):
            self.run_it(lift=30)
        self.assertEqual(self.bus.writes, [])


if __name__ == "__main__":
    unittest.main()
