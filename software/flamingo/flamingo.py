#!/usr/bin/env python3
"""
CRABORA flamingo -- stand up, pick one foot up, pause, put it down
===================================================================

The first careful step toward a tripod gait: one leg, one joint, and as
long as you like to look at it.

  stand    stand/stand.py, run as it is, with its own prompts
  lift     leg 2's femur rotates up; nothing else moves
  pause    until you press Enter (or --hold seconds)
  lower    the femur goes back to exactly the goal it had while standing

Only the femur turns, so the foot swings up and OUTWARD on an arc, and
comes back in along the same arc. Five feet stay down.

SAFETY.

  - it will not lift unless every joint is powered and holding its goal
  - supply voltage is watched during the pause (scurry's SupplyGuard);
    a sag puts the foot down
  - Ctrl-C or a bus error while the foot is up also puts it down
  - torque is left ON at the end: the robot is still standing

Stop the web service first; it holds the servo ports:
  sudo systemctl stop crabora-agentix

Usage:
  python3 flamingo.py --dry-run
  python3 flamingo.py                  # stand, then lift leg 2
  python3 flamingo.py --already-up     # skip the stand-up
  python3 flamingo.py --lift 30 --hold 5

Requires: pip install feetech-servo-sdk   (provides the scservo_sdk module)
"""

import argparse
import os
import select
import subprocess
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_SOFTWARE = os.path.dirname(_HERE)
for _d in ("walk", "stand"):
    sys.path.insert(0, os.path.join(_SOFTWARE, _d))

from gait_lib import (  # noqa: E402
    ALL_LEGS, FEMUR_JOINT_DIGIT, LEG_NAME,
    ADDR_GOAL_POSITION, ADDR_GOAL_SPEED, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE,
    ADDR_TORQUE_ENABLE, BusError, PacketHandler,
    confirm, find_joints, find_urt_devices, open_ports, read1, read2,
    read_status, require_bus_free, to_counts, write2,
)
from pose import Unreachable, leg_fk, pose_stand  # noqa: E402
from stand import JOINTS, LOADED_TOLERANCE, clamp, move_group  # noqa: E402
from scurry import DEFAULT_MIN_VOLTS, SupplyGuard  # noqa: E402
from walk import DEFAULT_HEIGHT, measure_stance, swing_clearance  # noqa: E402

STAND = os.path.join(_SOFTWARE, "stand", "stand.py")

DEFAULT_LEG = 2
DEFAULT_LIFT = 20.0      # femur degrees; about 48 mm at the foot
MAX_LIFT = 40.0
DEFAULT_SPEED = 200      # steps/s, stand.py's own: 20 deg takes ~1 s
FOOT_OUT = 120.0         # mm, stand.py's default
POLL = 0.1               # s between voltage reads during the pause


class NotReady(Exception):
    """The robot is not in a state to lift a foot from."""


def foot_rise(height, lift):
    """(up, outward) mm the foot moves, on paper."""
    p = pose_stand(height, FOOT_OUT)
    out0, down0 = leg_fk(p["femur"], p["tibia"])
    out1, down1 = leg_fk(p["femur"] + lift, p["tibia"])
    return down0 - down1, out1 - out0


def check_standing(packet, joints, height):
    """Raise NotReady unless all 18 joints are powered, near their goals,
    and put the body at about `height`. Reads only."""
    for leg in ALL_LEGS:
        for d, name in JOINTS:
            if leg not in joints[d]:
                raise NotReady(f"leg {leg} {name} did not answer")
            sid, port = joints[d][leg]
            if not read1(packet, port, sid, ADDR_TORQUE_ENABLE, "torque"):
                raise NotReady(f"leg {leg} {name} is limp. Stand up first")
            goal = read2(packet, port, sid, ADDR_GOAL_POSITION, "goal")
            pos = read_status(packet, port, sid)["pos"]
            if abs(pos - goal) > 2 * LOADED_TOLERANCE:
                raise NotReady(f"leg {leg} {name} is {abs(pos - goal)} counts "
                               f"from its goal, not holding")
    stance = measure_stance(packet, joints, ALL_LEGS)
    if len(stance) < len(ALL_LEGS):
        raise NotReady("could not measure every leg's stance")
    low = min(stance, key=stance.get)
    if stance[low] < height - 25.0:
        raise NotReady(f"leg {low} puts the body at {stance[low]:.0f} mm, "
                       f"expected {height:g}. Stand up first")


def wait(packet, joints, planted, guard, hold):
    """Hold the pose until Enter, or for `hold` seconds. Returns the
    reason to stop early, or None."""
    end = None if hold is None else time.monotonic() + hold
    i = 0
    while end is None or time.monotonic() < end:
        sid = guard.recheck
        if sid is None:
            sid = joints[FEMUR_JOINT_DIGIT][planted[i % len(planted)]][0]
            i += 1
        port = next(p for s, p in joints[FEMUR_JOINT_DIGIT].values()
                    if s == sid)
        why = guard.check(sid, read_status(packet, port, sid)["volts"])
        if why:
            return why
        if end is not None:
            time.sleep(POLL)
        elif select.select([sys.stdin], [], [], POLL)[0]:
            sys.stdin.readline()
            return None
    return None


def run_flamingo(packet, joints, *, leg=DEFAULT_LEG, lift=DEFAULT_LIFT,
                 speed=DEFAULT_SPEED, hold=None,
                 min_volts=DEFAULT_MIN_VOLTS, log=print):
    """Lift one foot, pause, put it down. The robot must be standing.

    Returns {"clearance", "min_volts", "stopped", "down"}: `stopped` is
    None for a clean run, `down` is whether the femur got back to its
    standing goal.
    """
    sid, port = joints[FEMUR_JOINT_DIGIT][leg]
    group = {leg: (sid, port)}
    planted = [l for l in ALL_LEGS if l != leg]
    # The goal it is holding now, not a computed pose: putting the foot
    # back there restores whatever stance it was standing in.
    home = read2(packet, port, sid, ADDR_GOAL_POSITION, "goal")
    up = home - to_counts(lift)          # femur: fewer counts is up
    limits = (read2(packet, port, sid, ADDR_MIN_ANGLE, "min"),
              read2(packet, port, sid, ADDR_MAX_ANGLE, "max"))
    if clamp(up, limits) != up:
        raise NotReady(f"leg {leg}'s femur limit does not allow a "
                       f"{lift:g} degree lift")

    guard = SupplyGuard(min_volts)
    clearance = stopped = None
    write2(packet, port, sid, ADDR_GOAL_SPEED, speed, "speed")
    try:
        log(f"\n  -> leg {leg} up")
        pos, stalled = move_group(packet, group, {leg: up})[leg]
        if stalled:
            stopped = f"the femur stalled {abs(pos - up)} counts short"
        else:
            clearance = swing_clearance(packet, joints, [leg], planted)[leg]
            log(f"     foot about {clearance:.0f} mm up, from the joint "
                f"angles. Is it really off the floor?")
            log("  -> holding" + (". Press Enter to put it down"
                                  if hold is None else f" {hold:g} s"))
            stopped = wait(packet, joints, planted, guard, hold)
    except KeyboardInterrupt:
        stopped = "interrupted"
    except BusError as e:
        stopped = f"bus error: {e}"

    if stopped:
        log(f"\n  STOPPING: {stopped}")
    log(f"  -> leg {leg} down")
    down = False
    try:
        _pos, stalled = move_group(packet, group, {leg: home},
                                   LOADED_TOLERANCE)[leg]
        down = not stalled
    except BusError as e:
        log(f"  could not put it down: {e}")
    return {"clearance": clearance, "min_volts": guard.lowest,
            "stopped": stopped, "down": down}


def stand_up(args):
    """Run stand.py as its own program. Returns its exit code."""
    cmd = [sys.executable, STAND, "--height", f"{args.height:g}",
           "--foot-out", f"{FOOT_OUT:g}"]
    if not args.pause:
        cmd.append("--no-pause")
    if args.force:
        cmd.append("--force")
    if args.ports:
        cmd += ["--ports", *args.ports]
    return subprocess.run(cmd).returncode


def main():
    ap = argparse.ArgumentParser(
        description="CRABORA flamingo: stand, lift one foot, pause, lower it.")
    ap.add_argument("--leg", type=int, default=DEFAULT_LEG, choices=ALL_LEGS,
                    help=f"which leg to lift (default {DEFAULT_LEG})")
    ap.add_argument("--lift", type=float, default=DEFAULT_LIFT,
                    help=f"femur degrees (default {DEFAULT_LIFT:g}, "
                         f"up to {MAX_LIFT:g})")
    ap.add_argument("--hold", type=float,
                    help="seconds to pause (default: until you press Enter)")
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED,
                    help=f"femur steps/s (default {DEFAULT_SPEED})")
    ap.add_argument("--height", type=float, default=DEFAULT_HEIGHT,
                    help=f"standing height, mm (default {DEFAULT_HEIGHT:g})")
    ap.add_argument("--min-volts", type=float, default=DEFAULT_MIN_VOLTS,
                    help=f"put the foot down below this (default "
                         f"{DEFAULT_MIN_VOLTS:g})")
    ap.add_argument("--already-up", action="store_true",
                    help="skip the stand-up; the robot is standing now")
    ap.add_argument("--no-pause", dest="pause", action="store_false",
                    help="skip the y/N prompts, stand.py's included")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the plan without touching the bus")
    ap.add_argument("--force", action="store_true",
                    help="run even if the agentix service holds the bus")
    ap.add_argument("--ports", nargs="+")
    args = ap.parse_args()
    if not 5 <= args.lift <= MAX_LIFT:
        ap.error(f"--lift must be 5-{MAX_LIFT:g} degrees")
    if not 100 <= args.speed <= 600:
        ap.error("--speed must be 100-600 steps/s")
    if args.hold is not None and args.hold < 0:
        ap.error("--hold cannot be negative")

    try:
        rise, out = foot_rise(args.height, args.lift)
    except Unreachable as e:
        print(f"Cannot stand like that: {e}")
        return 1
    print(f"CRABORA flamingo -- leg {args.leg} ({LEG_NAME[args.leg]})")
    print(f"  femur up {args.lift:g} degrees at {args.speed} steps/s: the "
          f"foot rises {rise:.0f} mm and swings {out:.0f} mm outward")
    if args.dry_run:
        print("\n  Dry run -- nothing was sent to the bus.")
        return 0

    if require_bus_free(args.force):
        return 1
    if not args.already_up:
        try:
            code = stand_up(args)
        except KeyboardInterrupt:
            code = 130
        if code:
            print("\n  It did not finish standing, so no foot will be lifted.")
            return code

    devices = args.ports or find_urt_devices()
    ports = open_ports(devices) if devices else {}
    if not ports:
        print("No FE-URT-2 boards could be opened.")
        return 1
    packet = PacketHandler(0)  # STS servos use protocol_end=0
    try:
        joints = {d: find_joints(packet, ports, list(ALL_LEGS), d, quiet=True)
                  for d, _ in JOINTS}
        check_standing(packet, joints, args.height)
        volts = min(read_status(packet, port, sid)["volts"]
                    for sid, port in joints[FEMUR_JOINT_DIGIT].values())
        print(f"\n  standing on six, supply {volts:.1f} V")
        if volts < args.min_volts + 0.3:
            raise NotReady("the supply is too close to the low-voltage stop. "
                           "Charge the battery")
        if args.pause and not confirm(f"Lift leg {args.leg}?"):
            print("\n  Left standing, torque ON.")
            return 1
        res = run_flamingo(packet, joints, leg=args.leg, lift=args.lift,
                           speed=args.speed, hold=args.hold,
                           min_volts=args.min_volts)
        if res["min_volts"] is not None:
            print(f"\n  lowest supply while holding {res['min_volts']:.1f} V")
        if not res["down"]:
            print(f"  ⚠ leg {args.leg} did not get back to its standing "
                  f"position. Support the robot and look before going on.")
            return 1
        print("  Foot down. Torque left ON -- standing.")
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
        for port in ports.values():
            port.closePort()


if __name__ == "__main__":
    sys.exit(main())
