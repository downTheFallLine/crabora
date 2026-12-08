#!/usr/bin/env python3
"""
CRABORA stool -- stand on three legs for a moment
==================================================

Lifts one whole tripod together (legs 2, 4 and 6), holds, and puts it
back. Nothing steps and the body does not travel. It answers one
question: can the other three legs, and the servo supply, hold the robot
up on their own? A tripod gait asks that of them at every step.

  rise     the three femurs go up together, 5 degrees at a time, so the
           weight moves over gradually. After each bit it checks the
           standing legs
  hold     a few seconds, checking all the time
  lower    all three femurs back to exactly where they were

It puts the feet down early if, on a standing leg,
  - the supply sags (scurry's SupplyGuard)
  - a servo draws more than 1.5 A (they trip at 2 A for 2 s)
  - a joint droops more than 9 degrees from its goal
or if a femur stalls, the bus fails, or you press Ctrl-C.

Power is logged to logs/power/. Have hands ready to catch the body.

Stop the web service first; it holds the servo ports:
  sudo systemctl stop crabora-agentix

Usage (the robot must already be standing):
  python3 stool.py                     # legs 2 4 6, 10 degrees, 3 s
  python3 stool.py --lift 30 --hold 5
  python3 stool.py --tripod A          # legs 1 3 5 instead

Requires: pip install feetech-servo-sdk   (provides the scservo_sdk module)
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from flamingo import (  # noqa: E402
    DEFAULT_HEIGHT, DEFAULT_MIN_VOLTS, JOINTS, LOADED_TOLERANCE, NotReady,
    SupplyGuard, check_standing, clamp, measure_stance, move_group, open_tilt,
)
import power_log  # noqa: E402
from gait_lib import (  # noqa: E402
    ALL_LEGS, FEMUR_JOINT_DIGIT, TRIPOD_A, TRIPOD_B,
    ADDR_GOAL_POSITION, ADDR_GOAL_SPEED, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE,
    BusError, PacketHandler,
    confirm, find_joints, find_urt_devices, open_ports, read2, read_status,
    require_bus_free, to_counts, write2,
)

DEFAULT_LIFT = 10.0      # femur degrees
MAX_LIFT = 60.0
RISE = 5.0               # degrees between checks on the way up
DEFAULT_HOLD = 3.0       # s
MAX_HOLD = 15.0          # three legs are working hard; do not park here
DEFAULT_SPEED = 200      # steps/s
MAX_AMPS = 1.5           # one standing servo
MAX_DROOP = 100          # counts, ~9 degrees


class Watch:
    """Checks the nine standing joints. look() returns why to stop, or
    None, and keeps the worst of everything it saw."""

    def __init__(self, packet, joints, standing, min_volts):
        self.packet = packet
        self.servos = []
        for leg in standing:
            for d, name in JOINTS:
                sid, port = joints[d][leg]
                goal = read2(packet, port, sid, ADDR_GOAL_POSITION, "goal")
                self.servos.append((sid, port, goal, f"leg {leg} {name}"))
        self.guard = SupplyGuard(min_volts)
        self.amps = self.droop = 0
        self.total = 0.0

    def look(self):
        total = 0.0
        for sid, port, goal, name in self.servos:
            st = read_status(self.packet, port, sid)
            why = self.guard.check(sid, st["volts"])
            if not why and self.guard.recheck == sid:
                why = self.guard.check(
                    sid, read_status(self.packet, port, sid)["volts"])
            if why:
                return why
            droop = abs(st["pos"] - goal)
            self.droop = max(self.droop, droop)
            self.amps = max(self.amps, st["amps"])
            total += st["amps"]
            if st["amps"] > MAX_AMPS:
                return f"{name} is drawing {st['amps']:.1f} A"
            if droop > MAX_DROOP:
                return f"{name} is drooping {droop * 360 / 4096:.0f} degrees"
        self.total = max(self.total, total)
        return None


def run_stool(packet, joints, *, lifted=TRIPOD_B, lift=DEFAULT_LIFT,
              hold=DEFAULT_HOLD, speed=DEFAULT_SPEED,
              min_volts=DEFAULT_MIN_VOLTS, tilt=None, log=print):
    """Lift, hold, lower. The robot must be standing.

    Returns {"stopped", "reached", "down", "sink", "min_volts", "amps",
    "total", "droop"}: `reached` is the highest lift in degrees and `sink`
    how far the standing joints say the body dropped, mm (None if it
    stopped before the hold).
    """
    standing = [l for l in ALL_LEGS if l not in lifted]
    group = {l: joints[FEMUR_JOINT_DIGIT][l] for l in lifted}
    home = {}
    for leg, (sid, port) in group.items():
        home[leg] = read2(packet, port, sid, ADDR_GOAL_POSITION, "goal")
        top = home[leg] - to_counts(lift)        # femur: fewer counts is up
        lim = (read2(packet, port, sid, ADDR_MIN_ANGLE, "min"),
               read2(packet, port, sid, ADDR_MAX_ANGLE, "max"))
        if clamp(top, lim) != top:
            raise NotReady(f"leg {leg}'s femur limit does not allow a "
                           f"{lift:g} degree lift")
    watch = Watch(packet, joints, standing, min_volts)
    before = measure_stance(packet, joints, standing)
    level = tilt() if tilt else None
    stopped = sink = None
    reached = 0.0
    try:
        for sid, port in group.values():
            write2(packet, port, sid, ADDR_GOAL_SPEED, speed, "speed")
        stopped = watch.look()
        n = math.ceil(lift / RISE)
        for i in range(1, n + 1):
            if stopped:
                break
            deg = lift * i / n
            res = move_group(packet, group, {
                l: home[l] - to_counts(deg) for l in group})
            stuck = [l for l, (_p, st) in res.items() if st]
            reached = deg
            stopped = (f"leg {stuck[0]}'s femur stalled" if stuck
                       else watch.look())
            log(f"  -> {deg:4.1f} degrees up: standing legs "
                f"{watch.total:.2f} A, lowest {watch.guard.lowest:.1f} V, "
                f"worst droop {watch.droop * 360 / 4096:.1f} degrees")
        if not stopped:
            after = measure_stance(packet, joints, standing)
            sink = (sum(before.values()) / len(before)
                    - sum(after.values()) / len(after)
                    if before and after else None)
            now = tilt() if level else None
            if now:
                log(f"     body tilt: roll {now['roll'] - level['roll']:+.1f}"
                    f", pitch {now['pitch'] - level['pitch']:+.1f} degrees")
            log(f"  -> holding {hold:g} s. Are all three feet off the floor?")
            end = time.monotonic() + hold
            while not stopped and time.monotonic() < end:
                stopped = watch.look()
    except KeyboardInterrupt:
        stopped = "interrupted"
    except BusError as e:
        stopped = str(e)

    if stopped:
        log(f"\n  STOPPING: {stopped}")
    log(f"  -> legs {list(lifted)} down")
    down = False
    try:
        res = move_group(packet, group, home, LOADED_TOLERANCE)
        down = not any(st for _p, st in res.values())
    except BusError as e:
        log(f"  could not put them down: {e}")
    return {"stopped": stopped, "reached": reached, "down": down,
            "sink": sink, "min_volts": watch.guard.lowest,
            "amps": watch.amps, "total": watch.total, "droop": watch.droop}


def main():
    ap = argparse.ArgumentParser(
        description="CRABORA stool: lift one tripod, hold, put it down.")
    ap.add_argument("--tripod", choices=["A", "B"], default="B",
                    help="which legs to LIFT: A is 1 3 5, B is 2 4 6 "
                         "(default B)")
    ap.add_argument("--lift", type=float, default=DEFAULT_LIFT,
                    help=f"femur degrees (default {DEFAULT_LIFT:g}, up to "
                         f"{MAX_LIFT:g})")
    ap.add_argument("--hold", type=float, default=DEFAULT_HOLD,
                    help=f"seconds (default {DEFAULT_HOLD:g}, up to "
                         f"{MAX_HOLD:g})")
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED,
                    help=f"femur steps/s (default {DEFAULT_SPEED})")
    ap.add_argument("--height", type=float, default=DEFAULT_HEIGHT,
                    help="the height it is standing at, mm")
    ap.add_argument("--min-volts", type=float, default=DEFAULT_MIN_VOLTS)
    ap.add_argument("--no-pause", dest="pause", action="store_false",
                    help="skip the y/N prompt")
    ap.add_argument("--force", action="store_true",
                    help="run even if the agentix service holds the bus")
    ap.add_argument("--ports", nargs="+")
    args = ap.parse_args()
    if not 1 <= args.lift <= MAX_LIFT:
        ap.error(f"--lift must be 1-{MAX_LIFT:g} degrees")
    if not 0 <= args.hold <= MAX_HOLD:
        ap.error(f"--hold must be 0-{MAX_HOLD:g} s")
    if not 150 <= args.speed <= 600:
        ap.error("--speed must be 150-600 steps/s")
    lifted = TRIPOD_A if args.tripod == "A" else TRIPOD_B

    print(f"CRABORA stool -- lift legs {list(lifted)} {args.lift:g} degrees, "
          f"stand on {[l for l in ALL_LEGS if l not in lifted]}")
    if require_bus_free(args.force):
        return 1
    devices = args.ports or find_urt_devices()
    ports = open_ports(devices) if devices else {}
    if not ports:
        print("No FE-URT-2 boards could be opened.")
        return 1
    packet = PacketHandler(0)  # STS servos use protocol_end=0
    power = None
    try:
        joints = {d: find_joints(packet, ports, list(ALL_LEGS), d, quiet=True)
                  for d, _ in JOINTS}
        check_standing(packet, joints, args.height)
        volts = min(read_status(packet, port, sid)["volts"]
                    for sid, port in joints[FEMUR_JOINT_DIGIT].values())
        print(f"  standing on six, supply {volts:.1f} V")
        if volts < args.min_volts + 0.3:
            raise NotReady("the supply is too close to the low-voltage stop. "
                           "Charge the battery")
        if args.pause and not confirm("Hands ready to catch it?"):
            print("\n  Left standing, torque ON.")
            return 1
        power = power_log.start("stool", True)
        res = run_stool(packet, joints, lifted=lifted, lift=args.lift,
                        hold=args.hold, speed=args.speed,
                        min_volts=args.min_volts, tilt=open_tilt())
        print(f"\n  standing legs: worst servo {res['amps']:.2f} A, total "
              f"{res['total']:.2f} A, droop "
              f"{res['droop'] * 360 / 4096:.1f} degrees")
        print(f"  lowest supply {res['min_volts']:.1f} V"
              + (f", body sank {res['sink']:.0f} mm by the joint angles"
                 if res["sink"] is not None else ""))
        if not res["down"]:
            print("  ⚠ a lifted leg did not get back. Support the robot and "
                  "look before going on.")
            return 1
        print("  Feet down. Torque left ON -- standing.")
        return 1 if res["stopped"] else 0
    except NotReady as e:
        print(f"\n  Not lifting: {e}.")
        return 1
    except KeyboardInterrupt:
        print("\n  Interrupted. Torque left ON.")
        return 130
    except BusError as e:
        print(f"\nBus error: {e}")
        return 1
    finally:
        power_log.finish(power)
        for port in ports.values():
            port.closePort()


if __name__ == "__main__":
    sys.exit(main())
