#!/usr/bin/env python3
"""
CRABORA glide -- slide the body forward over six planted feet
==============================================================

The half of a step that moves the robot. flamingo.py moves a foot and
leaves the body still; this moves the body and leaves the feet still.

  plan     read where every foot is now, and work out the joint angles
           that keep it there as the body moves
  glide    forward in 5 mm steps, all 18 joints together
  pause    until you press Enter (or --hold seconds)
  return   back along the same path to exactly where it started
           (--stay leaves the body forward)

WHY NOT JUST TURN THE COXAS BACK. The legs point six different ways, so
the same coxa turn moves each foot a different distance and direction.
The feet would fight each other and scrape. Here each leg gets its own
coxa, femur and tibia angles. It is walk.py's stance_pose(), except that
it starts from the foot's present spot, so legs may already have stepped.

Tape a mark beside a couple of feet first. A foot that leaves its mark
means a joint or the geometry is off.

SAFETY. No foot is lifted. The whole path is checked against the joint
limits before anything moves. A sag, a stall, a bus error or Ctrl-C stops
it where it is, torque ON, with six feet down.

Stop the web service first; it holds the servo ports:
  sudo systemctl stop crabora-agentix

Usage (the robot must already be standing):
  python3 glide.py --plan-only         # reads the joints, moves nothing
  python3 glide.py                     # 30 mm forward, pause, back
  python3 glide.py --distance 20 --stay
  python3 glide.py --distance -20      # backward

Requires: pip install feetech-servo-sdk   (provides the scservo_sdk module)
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from flamingo import (  # noqa: E402
    DEFAULT_HEIGHT, DEFAULT_MIN_VOLTS, JOINTS, LOADED_TOLERANCE, NotReady,
    SupplyGuard, check_standing, clamp, move_group, open_tilt, wait,
)
from gait_lib import (  # noqa: E402
    ALL_LEGS, BODY_TO_COXA_AXIS, CENTER_POSITION, COXA_RADIAL, COXA_TANGENT,
    COXA_VERTICAL, FEMUR_JOINT_DIGIT, LEG_BEARING,
    ADDR_GOAL_POSITION, ADDR_GOAL_SPEED, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE,
    BusError, PacketHandler,
    confirm, delta_degrees, find_joints, find_urt_devices, open_ports, read2,
    read_status, require_bus_free, write2,
)
from pose import Unreachable, foot_in_body_frame, leg_ik  # noqa: E402
from stand import pose_counts  # noqa: E402
from walk import DEFAULT_COXA_LIMIT, _normalise  # noqa: E402

DEFAULT_DISTANCE = 30.0  # mm
MAX_DISTANCE = 60.0
STEP = 5.0               # mm of body travel per move
DEFAULT_SPEED = 150      # steps/s


def pose_of(counts):
    """{joint digit: counts} -> pose degrees; undoes stand.pose_counts."""
    sign = {"coxa": 1, "femur": -1, "tibia": -1}
    return {name: sign[name] * delta_degrees(counts[d] - CENTER_POSITION)
            for d, name in JOINTS}


def hold_foot(leg, pose, forward):
    """The pose that keeps this leg's foot on its spot once the body has
    moved `forward` mm. Raises Unreachable."""
    x, y, z = foot_in_body_frame(leg, pose["coxa"], pose["femur"],
                                 pose["tibia"])
    x -= forward                 # the body goes forward, the foot stays
    phi = -math.radians(LEG_BEARING[leg])
    vx = x - BODY_TO_COXA_AXIS * math.cos(phi)
    vy = y - BODY_TO_COXA_AXIS * math.sin(phi)
    # The leg's plane passes COXA_TANGENT to one side of the coxa axis.
    reach = math.sqrt(vx * vx + vy * vy - COXA_TANGENT ** 2)
    coxa = _normalise(math.degrees(
        math.atan2(vy, vx) - math.atan2(COXA_TANGENT, reach) - phi))
    femur, tibia = leg_ik(out=reach - COXA_RADIAL, down=COXA_VERTICAL - z)
    return {"coxa": coxa, "femur": femur, "tibia": tibia}


def plan(home, limits, distance):
    """[{(leg, digit): counts}] for each STEP of body travel.

    `home` and `limits` are keyed (leg, digit). Raises NotReady if any
    joint would leave its range anywhere on the way.
    """
    n = max(1, math.ceil(abs(distance) / STEP))
    start = {l: pose_of({d: home[(l, d)] for d, _ in JOINTS})
             for l in ALL_LEGS}
    # Added to the real goals as a CHANGE, so step 0 is exactly home and
    # rounding cannot make the robot twitch before it starts.
    zero = {l: pose_counts(hold_foot(l, start[l], 0.0)) for l in ALL_LEGS}
    frames = []
    for i in range(1, n + 1):
        frame = {}
        for leg in ALL_LEGS:
            try:
                pose = hold_foot(leg, start[leg], distance * i / n)
            except (Unreachable, ValueError) as e:
                raise NotReady(f"leg {leg} cannot reach that far: {e}")
            if abs(pose["coxa"]) > DEFAULT_COXA_LIMIT:
                raise NotReady(f"leg {leg}'s coxa would turn to "
                               f"{pose['coxa']:.0f} degrees (limit "
                               f"{DEFAULT_COXA_LIMIT:g})")
            counts = pose_counts(pose)
            for d, name in JOINTS:
                key = (leg, d)
                frame[key] = home[key] + counts[d] - zero[leg][d]
                if clamp(frame[key], limits[key]) != frame[key]:
                    raise NotReady(f"leg {leg}'s {name} would pass its limit")
        frames.append(frame)
    return frames


def read_home(packet, joints):
    """(home, limits): every joint's present goal and firmware limits."""
    home, limits = {}, {}
    for leg in ALL_LEGS:
        for d, _ in JOINTS:
            sid, port = joints[d][leg]
            home[(leg, d)] = read2(packet, port, sid, ADDR_GOAL_POSITION,
                                   "goal")
            limits[(leg, d)] = (
                read2(packet, port, sid, ADDR_MIN_ANGLE, "min"),
                read2(packet, port, sid, ADDR_MAX_ANGLE, "max"))
    return home, limits


def run_glide(packet, joints, home, frames, distance, *, hold=None,
              stay=False, speed=DEFAULT_SPEED, min_volts=DEFAULT_MIN_VOLTS,
              tilt=None, log=print):
    """Play the frames, pause, and come back unless `stay`.

    Returns {"stopped", "at", "min_volts"}: `stopped` is None for a clean
    run, `at` is how far forward the body was commanded when it ended.
    """
    group = {(l, d): joints[d][l] for l in ALL_LEGS for d, _ in JOINTS}
    path = [home, *frames]
    guard = SupplyGuard(min_volts)
    start = tilt() if tilt else None
    at, stopped = 0, None

    def go(i):
        nonlocal at
        at = i
        res = move_group(packet, group, path[i], LOADED_TOLERANCE)
        stuck = [f"{l}-{name}" for l in ALL_LEGS for d, name in JOINTS
                 if res[(l, d)][1]]
        if stuck:
            return f"stalled: {', '.join(stuck)}"
        # The same servo again if it was low last time, else the next leg.
        sid, port = next(
            ((s, p) for s, p in joints[FEMUR_JOINT_DIGIT].values()
             if s == guard.recheck),
            joints[FEMUR_JOINT_DIGIT][ALL_LEGS[i % len(ALL_LEGS)]])
        return guard.check(sid, read_status(packet, port, sid)["volts"])

    try:
        for sid, port in group.values():
            write2(packet, port, sid, ADDR_GOAL_SPEED, speed, "speed")
        log(f"\n  -> body {abs(distance):g} mm "
            f"{'forward' if distance > 0 else 'back'}")
        for i in range(1, len(path)):
            stopped = go(i)
            if stopped:
                break
        now = tilt() if start and not stopped else None
        if now:
            log(f"     body tilt: roll {now['roll'] - start['roll']:+.1f}, "
                f"pitch {now['pitch'] - start['pitch']:+.1f} degrees from "
                f"the start")
        if not stopped:
            log("  -> holding" + (". Are the feet still on their marks? "
                                  "Press Enter" if hold is None
                                  else f" {hold:g} s"))
            stopped = wait(packet, joints, ALL_LEGS, guard, hold)
        if not stopped and not stay:
            log("  -> back to where it started")
            for i in range(len(path) - 2, -1, -1):
                stopped = go(i)
                if stopped:
                    break
    except KeyboardInterrupt:
        stopped = "interrupted"
    except BusError as e:
        stopped = str(e)
    return {"stopped": stopped, "at": distance * at / len(frames),
            "min_volts": guard.lowest}


def show_plan(home, last):
    print("\n  leg     coxa            femur           tibia flex")
    for leg in ALL_LEGS:
        a = pose_of({d: home[(leg, d)] for d, _ in JOINTS})
        b = pose_of({d: last[(leg, d)] for d, _ in JOINTS})
        print(f"  {leg:>3} " + "  ".join(
            f"{a[n]:+6.1f} ->{b[n]:+6.1f}" for _, n in JOINTS))


def main():
    ap = argparse.ArgumentParser(
        description="CRABORA glide: slide the body over six planted feet.")
    ap.add_argument("--distance", type=float, default=DEFAULT_DISTANCE,
                    help=f"mm forward, negative for back (default "
                         f"{DEFAULT_DISTANCE:g}, up to {MAX_DISTANCE:g})")
    ap.add_argument("--hold", type=float,
                    help="seconds to pause (default: until you press Enter)")
    ap.add_argument("--stay", action="store_true",
                    help="leave the body there instead of coming back")
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED,
                    help=f"steps/s (default {DEFAULT_SPEED})")
    ap.add_argument("--height", type=float, default=DEFAULT_HEIGHT,
                    help="the height it is standing at, mm")
    ap.add_argument("--min-volts", type=float, default=DEFAULT_MIN_VOLTS)
    ap.add_argument("--plan-only", action="store_true",
                    help="read the joints and print the plan, move nothing")
    ap.add_argument("--no-pause", dest="pause", action="store_false",
                    help="skip the y/N prompt")
    ap.add_argument("--force", action="store_true",
                    help="run even if the agentix service holds the bus")
    ap.add_argument("--ports", nargs="+")
    args = ap.parse_args()
    if not 1 <= abs(args.distance) <= MAX_DISTANCE:
        ap.error(f"--distance must be 1-{MAX_DISTANCE:g} mm either way")
    if not 50 <= args.speed <= 400:
        ap.error("--speed must be 50-400 steps/s")
    if args.hold is not None and args.hold < 0:
        ap.error("--hold cannot be negative")

    print(f"CRABORA glide -- body {args.distance:+g} mm, six feet planted")
    if require_bus_free(args.force):
        return 1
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
        home, limits = read_home(packet, joints)
        frames = plan(home, limits, args.distance)
        show_plan(home, frames[-1])
        volts = min(read_status(packet, port, sid)["volts"]
                    for sid, port in joints[FEMUR_JOINT_DIGIT].values())
        print(f"\n  {len(frames)} moves, supply {volts:.1f} V")
        if args.plan_only:
            print("  Plan only -- nothing was moved.")
            return 0
        if volts < args.min_volts + 0.3:
            raise NotReady("the supply is too close to the low-voltage stop. "
                           "Charge the battery")
        if args.pause and not confirm("Feet marked, and ready to glide?"):
            print("\n  Left standing, torque ON.")
            return 1
        res = run_glide(packet, joints, home, frames, args.distance,
                        hold=args.hold, stay=args.stay, speed=args.speed,
                        min_volts=args.min_volts, tilt=open_tilt())
        if res["min_volts"] is not None:
            print(f"\n  lowest supply {res['min_volts']:.1f} V")
        if res["stopped"]:
            print(f"  ⚠ STOPPED: {res['stopped']}")
        print(f"  Body at {res['at']:+.0f} mm from where it started. "
              f"Torque left ON -- standing.")
        return 1 if res["stopped"] else 0
    except NotReady as e:
        print(f"\n  Not moving: {e}.")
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
