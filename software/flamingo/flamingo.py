#!/usr/bin/env python3
"""
CRABORA flamingo -- stand up, pick one foot up, pause, put it down
===================================================================

The first careful step toward a tripod gait: one leg, one joint, and as
long as you like to look at it.

  stand    stand/stand.py, run as it is, with its own prompts
  lean     the two neighbours (legs 1 and 3) push down a few mm, tipping
           the body away from leg 2
  lift     leg 2's femur rotates up; nothing else moves
  pause    until you press Enter (or --hold seconds)
  swing    with --swing: the coxa turns the raised leg toward the front,
           then it pauses again
  lower    the femur goes back to exactly the goal it had while standing
  unlean   the neighbours go back too

WHY IT LEANS FIRST. On 2026-12-08 the body tipped about 2 degrees toward
leg 2 as it lifted, because legs 1 and 3 give under the extra weight. By
eye the foot still had not cleared at 35 degrees of femur lift.

Only the femur turns in the lift, so the foot swings up and OUTWARD on an
arc, and comes back in along the same arc. Five feet stay down.

With --step the foot lands that many mm STRAIGHT AHEAD of its normal
standing spot, wherever it is now: --step 40 on legs 2, 4 and 6 moves all
three feet the same way, and --step 0 puts a foot back to normal. The
knee and femur move too, and the foot is kept as high as the lift put it.

With --swing only the coxa turns. The foot is PLANTED WHERE IT SWUNG TO and stays there: one
step of one leg. The body does not move. --swing is relative to where the
leg is now, so the same number negative steps it back.

SAFETY.

  - it will not lift unless every joint is powered and holding its goal
  - supply voltage is watched during the pause (scurry's SupplyGuard);
    a sag puts the foot down
  - Ctrl-C or a bus error while the foot is up also puts it down
  - the neighbours only go back once the foot is down
  - torque is left ON at the end: the robot is still standing

Stop the web service first; it holds the servo ports:
  sudo systemctl stop crabora-agentix

Usage:
  python3 flamingo.py --dry-run
  python3 flamingo.py                  # stand, then lift leg 2
  python3 flamingo.py --already-up     # skip the stand-up
  python3 flamingo.py --already-up --swing 20     # step leg 2 forward
  python3 flamingo.py --already-up --swing -20    # and back again
  python3 flamingo.py --already-up --step 40      # 40 mm straight ahead
  python3 flamingo.py --already-up --step 0       # back to its normal spot
  python3 flamingo.py --lift 45 --lean 5 --hold 5

Requires: pip install feetech-servo-sdk   (provides the scservo_sdk module)
"""

import argparse
import math
import os
import select
import subprocess
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_SOFTWARE = os.path.dirname(_HERE)
for _d in ("", "walk", "stand", "flamingo"):
    sys.path.insert(0, os.path.join(_SOFTWARE, _d))

from feet import femur_at, hold_foot, pose_of, push_down  # noqa: E402
from gait_lib import (  # noqa: E402
    ALL_LEGS, CENTER_POSITION, COXA_JOINT_DIGIT, COXA_RADIAL,
    FEMUR_JOINT_DIGIT, FORWARD_SIGN, LEG_NAME, TIBIA_JOINT_DIGIT,
    ADDR_GOAL_POSITION, ADDR_GOAL_SPEED, ADDR_MAX_ANGLE, ADDR_MIN_ANGLE,
    ADDR_TORQUE_ENABLE, BusError, PacketHandler,
    confirm, find_joints, find_urt_devices, open_ports, read1, read2,
    read_status, require_bus_free, to_counts, to_degrees, write2,
)
from pose import Unreachable, leg_fk, pose_stand  # noqa: E402
from stand import (  # noqa: E402
    JOINTS, LOADED_TOLERANCE, clamp, move_group, pose_counts,
)
from scurry import DEFAULT_MIN_VOLTS, SupplyGuard  # noqa: E402
from walk import DEFAULT_HEIGHT, measure_stance, swing_clearance  # noqa: E402

try:                                      # a measurement, not a dependency
    from imu_lib import Imu, attitude
except Exception:                                      # noqa: BLE001
    Imu = attitude = None

STAND = os.path.join(_SOFTWARE, "stand", "stand.py")

DEFAULT_LEG = 2
DEFAULT_LIFT = 55.0      # femur degrees; 148 mm at the foot on paper, about
                         # 50 mm (2 in) measured on leg 2. 35 did not clear
MAX_LIFT = 60.0
DEFAULT_LEAN = 10.0      # mm the two neighbours push down first. Takes the
                         # tilt from 1.9 to 1.0 degrees; see README.md
MAX_LEAN = 15.0
MAX_SWING = 30.0         # coxa degrees either side of centre. Neighbouring
                         # legs are 60 apart, so this is half the gap
MAX_STEP = 60.0          # mm either side of the normal standing spot
SETTLE = 0.5             # s after the lean, before lifting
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


def swing_target(leg, now, swing):
    """Coxa counts `swing` degrees toward the front from `now`."""
    target = now + FORWARD_SIGN[leg] * to_counts(swing)
    off = abs(target - CENTER_POSITION)
    if off > to_counts(MAX_SWING) + 2:          # +2: rounding
        raise NotReady(f"that swing would leave leg {leg}'s coxa "
                       f"{abs(to_degrees(target)):.0f} degrees off centre "
                       f"(limit {MAX_SWING:g})")
    return target


def neighbours(leg):
    return [(leg - 2) % 6 + 1, leg % 6 + 1]


def step_goals(leg, height, step, lift):
    """Where --step sends the leg: (in the air, landed), each {digit:
    counts}. The foot lands `step` mm straight ahead of its normal spot."""
    normal = pose_stand(height, FOOT_OUT)
    try:
        # The foot going forward is the body going back.
        land = hold_foot(leg, normal, -step)
        # A folded knee hangs lower, so lift the femur more to make up.
        high = leg_fk(normal["femur"] + lift, normal["tibia"])[1]
        air = dict(land, femur=max(land["femur"] + lift,
                                   femur_at(high, land["tibia"])))
    except (Unreachable, ValueError) as e:
        raise NotReady(f"leg {leg} cannot step {step:g} mm: {e}")
    if abs(land["coxa"]) > MAX_SWING:
        raise NotReady(f"a {step:g} mm step turns leg {leg}'s coxa "
                       f"{abs(land['coxa']):.0f} degrees (limit "
                       f"{MAX_SWING:g})")
    return pose_counts(air), pose_counts(land)


def open_tilt():
    """A function returning {"roll", "pitch"}, or None with no IMU."""
    if Imu is None:
        return None
    try:
        imu = Imu().open()
        return (lambda: attitude(imu)) if attitude(imu) else None
    except Exception:                                  # noqa: BLE001
        return None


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
                 speed=DEFAULT_SPEED, hold=None, lean=DEFAULT_LEAN,
                 swing=0.0, step=None, height=DEFAULT_HEIGHT, min_volts=DEFAULT_MIN_VOLTS,
                 tilt=None, log=print):
    """Lean away, lift one foot, pause, put it down, stand level again.
    With `swing`, turn the raised leg that many degrees forward and put
    the foot down there instead. If it stops part-way through the swing,
    the foot goes down wherever the coxa had got to. With `step`, land the
    foot that many mm ahead of its normal spot instead; stopped part-way,
    the leg goes back in the air and lands where it started.

    The robot must be standing. `tilt` is open_tilt()'s function, or None.

    Returns {"clearance", "min_volts", "stopped", "down"}: `stopped` is
    None for a clean run, `down` is whether every joint got back to its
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

    coxa = {leg: joints[COXA_JOINT_DIGIT][leg]}
    csid, cport = coxa[leg]
    if swing:
        across = swing_target(
            leg, read2(packet, cport, csid, ADDR_GOAL_POSITION, "goal"), swing)

    whole = {(leg, d): joints[d][leg] for d, _ in JOINTS}
    land = home
    if step is not None:
        air, ground = step_goals(leg, height, step, lift)
        was = {}
        for (l, d), (s, p) in whole.items():
            was[(l, d)] = read2(packet, p, s, ADDR_GOAL_POSITION, "goal")
            lim = (read2(packet, p, s, ADDR_MIN_ANGLE, "min"),
                   read2(packet, p, s, ADDR_MAX_ANGLE, "max"))
            for goal in (air[d], ground[d]):
                if clamp(goal, lim) != goal:
                    raise NotReady(f"servo {s}'s limit does not allow a "
                                   f"{step:g} mm step")

    push = {(l, d): joints[d][l] for l in neighbours(leg)
            for d in (FEMUR_JOINT_DIGIT, TIBIA_JOINT_DIGIT)} if lean else {}
    level, leaned = {}, {}
    if push:
        for l in neighbours(leg):
            now = {d: read2(packet, joints[d][l][1], joints[d][l][0],
                            ADDR_GOAL_POSITION, "goal") for d, _ in JOINTS}
            # As a change from the present goal, so undoing it is exact.
            pose = pose_of(now)
            try:
                a, b = pose_counts(pose), pose_counts(push_down(pose, lean))
            except Unreachable as e:
                raise NotReady(f"leg {l} cannot push down {lean:g} mm: {e}")
            for d in (FEMUR_JOINT_DIGIT, TIBIA_JOINT_DIGIT):
                level[(l, d)] = now[d]
                leaned[(l, d)] = now[d] + b[d] - a[d]
    for key, (s, p) in push.items():
        lim = (read2(packet, p, s, ADDR_MIN_ANGLE, "min"),
               read2(packet, p, s, ADDR_MAX_ANGLE, "max"))
        if clamp(leaned[key], lim) != leaned[key]:
            raise NotReady(f"servo {s}'s limit does not allow a "
                           f"{lean:g} mm lean")

    def show_tilt(when):
        now = tilt() if tilt and start else None
        if now:
            log(f"     body tilt {when}: roll {now['roll'] - start['roll']:+.1f}"
                f", pitch {now['pitch'] - start['pitch']:+.1f} degrees "
                f"from standing")

    start = tilt() if tilt else None
    guard = SupplyGuard(min_volts)
    clearance = stopped = None
    swinging = stepping = False
    moving = [(sid, port), *push.values()]
    if swing:
        moving.append((csid, cport))
    if step is not None:
        moving += [sp for sp in whole.values() if sp[0] != sid]
    for s, p in moving:
        write2(packet, p, s, ADDR_GOAL_SPEED, speed, "speed")
    try:
        if push:
            log(f"\n  -> legs {neighbours(leg)} push down {lean:g} mm")
            if any(st for _, st in move_group(packet, push, leaned,
                                              LOADED_TOLERANCE).values()):
                raise BusError("a neighbour stalled while leaning")
            time.sleep(SETTLE)
            show_tilt("after the lean")
        log(f"\n  -> leg {leg} up")
        pos, stalled = move_group(packet, group, {leg: up})[leg]
        if stalled:
            stopped = f"the femur stalled {abs(pos - up)} counts short"
        else:
            clearance = swing_clearance(packet, joints, [leg], planted)[leg]
            log(f"     foot {clearance:.0f} mm up IF the body stayed level. "
                f"Is it really off the floor?")
            show_tilt("with the foot up")
            log("  -> holding" + (". Press Enter to go on"
                                  if hold is None else f" {hold:g} s"))
            stopped = wait(packet, joints, planted, guard, hold)
        if step is not None and not stopped:
            log(f"  -> foot across to {step:+g} mm from its normal spot")
            stepping = True
            res = move_group(packet, whole,
                             {(leg, d): air[d] for d, _ in JOINTS})
            short = [name for d, name in JOINTS if res[(leg, d)][1]]
            if short:
                stopped = f"the {' and '.join(short)} stalled"
            else:
                stepping, land = False, ground[FEMUR_JOINT_DIGIT]
                show_tilt("after the step")
                log("  -> holding" + (". Press Enter to plant it"
                                      if hold is None else f" {hold:g} s"))
                stopped = wait(packet, joints, planted, guard, hold)
        if swing and not stopped:
            log(f"  -> coxa {abs(swing):g} degrees toward the "
                f"{'front' if swing > 0 else 'back'}")
            swinging = True
            pos, stalled = move_group(packet, coxa, {leg: across})[leg]
            if stalled:
                stopped = f"the coxa stalled {abs(pos - across)} counts short"
            else:
                swinging = False
                show_tilt("after the swing")
                log("  -> holding" + (". Press Enter to plant it"
                                      if hold is None else f" {hold:g} s"))
                stopped = wait(packet, joints, planted, guard, hold)
    except KeyboardInterrupt:
        stopped = "interrupted"
    except BusError as e:
        stopped = str(e)

    if stopped:
        log(f"\n  STOPPING: {stopped}")
    log(f"  -> leg {leg} down")
    down = False
    try:
        if stepping:
            # The knee is part-way, so going down here could drive the
            # foot into the floor. Undo the step in the air first.
            log("  -> back over where it started")
            back = dict(was)
            back[(leg, FEMUR_JOINT_DIGIT)] = up
            if any(st for _, st in move_group(packet, whole, back).values()):
                raise BusError("the leg is stuck in the air; left it up")
        if swinging:         # stopped mid-swing: stay put, then go down
            write2(packet, cport, csid, ADDR_GOAL_POSITION,
                   read_status(packet, cport, csid)["pos"], "goal")
        _pos, stalled = move_group(packet, group, {leg: land},
                                   LOADED_TOLERANCE)[leg]
        down = not stalled
        # Only with the foot down: the lean is what holds the body up.
        if down and push:
            log("  -> neighbours back to level")
            down = not any(st for _, st in move_group(
                packet, push, level, LOADED_TOLERANCE).values())
    except BusError as e:
        log(f"  could not get back to standing: {e}")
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
    ap.add_argument("--lean", type=float, default=DEFAULT_LEAN,
                    help=f"mm the two neighbouring legs push down first "
                         f"(default {DEFAULT_LEAN:g}, 0 for none)")
    ap.add_argument("--swing", type=float, default=0.0,
                    help=f"coxa degrees to turn the raised leg before "
                         f"planting it: + toward the front, - toward the "
                         f"back, from where it is now (default 0)")
    ap.add_argument("--step", type=float,
                    help=f"land the foot this many mm straight ahead of its "
                         f"normal standing spot, up to {MAX_STEP:g} either "
                         f"way; 0 puts it back to normal")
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
    if abs(args.swing) > 2 * MAX_SWING:
        ap.error(f"--swing must be within {2 * MAX_SWING:g} degrees")
    if args.step is not None and args.swing:
        ap.error("use --step or --swing, not both")
    if args.step is not None and abs(args.step) > MAX_STEP:
        ap.error(f"--step must be within {MAX_STEP:g} mm")
    if not 0 <= args.lean <= MAX_LEAN:
        ap.error(f"--lean must be 0-{MAX_LEAN:g} mm")
    if not 150 <= args.speed <= 600:
        ap.error("--speed must be 150-600 steps/s")
    if args.hold is not None and args.hold < 0:
        ap.error("--hold cannot be negative")

    try:
        rise, out = foot_rise(args.height, args.lift)
        if args.step is not None:
            step_goals(args.leg, args.height, args.step, args.lift)
    except (Unreachable, NotReady) as e:
        print(f"Cannot do that: {e}")
        return 1
    print(f"CRABORA flamingo -- leg {args.leg} ({LEG_NAME[args.leg]})")
    print(f"  femur up {args.lift:g} degrees at {args.speed} steps/s: the "
          f"foot rises {rise:.0f} mm and swings {out:.0f} mm outward")
    if args.lean:
        print(f"  legs {neighbours(args.leg)} push down {args.lean:g} mm "
              f"first, to tip the body away from it")
    if args.swing:
        # How far the foot moves along the floor, from a centred coxa.
        step = (COXA_RADIAL + FOOT_OUT) * 2 * math.sin(
            math.radians(abs(args.swing)) / 2)
        print(f"  then its coxa turns {abs(args.swing):g} degrees toward the "
              f"{'front' if args.swing > 0 else 'back'} and the foot lands "
              f"about {step:.0f} mm from where it was")
    if args.step is not None:
        print(f"  then the foot lands {args.step:+g} mm ahead of its normal "
              f"standing spot")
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
                           speed=args.speed, hold=args.hold, lean=args.lean,
                           swing=args.swing, step=args.step, height=args.height, min_volts=args.min_volts,
                           tilt=open_tilt())
        if res["min_volts"] is not None:
            print(f"\n  lowest supply while holding {res['min_volts']:.1f} V")
        if not res["down"]:
            print("  ⚠ it did not get back to its standing position. "
                  "Support the robot and look before going on.")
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
