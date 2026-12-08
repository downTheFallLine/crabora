"""Where a foot is, and the joint angles that put it somewhere else.

Shared by flamingo.py and glide.py. Geometry only: nothing here touches
the servos.
"""

import math
import os
import sys

_SOFTWARE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("walk", "stand"):
    sys.path.insert(0, os.path.join(_SOFTWARE, _d))

from gait_lib import (  # noqa: E402
    BODY_TO_COXA_AXIS, CENTER_POSITION, COXA_RADIAL, COXA_TANGENT,
    COXA_VERTICAL, LEG_BEARING, delta_degrees,
)
from pose import Unreachable, foot_in_body_frame, leg_fk, leg_ik  # noqa: E402
from stand import JOINTS  # noqa: E402
from walk import _normalise  # noqa: E402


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


def push_down(pose, mm):
    """The pose with the foot `mm` lower and no further in or out."""
    out, down = leg_fk(pose["femur"], pose["tibia"])
    femur, tibia = leg_ik(out, down + mm)
    return dict(pose, femur=femur, tibia=tibia)


def femur_at(down, flex, top=78.0):
    """The femur angle that holds the foot `down` mm below the femur axis
    (negative: above it) with the knee at `flex`. Raises Unreachable."""
    lo, hi = -60.0, top          # raising the femur always raises the foot
    if not leg_fk(hi, flex)[1] <= down <= leg_fk(lo, flex)[1]:
        raise Unreachable("the femur cannot hold the foot at that height")
    for _ in range(40):
        mid = (lo + hi) / 2
        if leg_fk(mid, flex)[1] > down:
            lo = mid
        else:
            hi = mid
    return hi
