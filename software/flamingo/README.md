# CRABORA flamingo

Stand up, pick one foot up, pause, put it back down.

This is the first step toward a carefully built tripod gait. A tripod
gait lifts three feet at once and moves the body while they are up. If
that goes wrong, there are a dozen possible reasons. Flamingo moves one
joint of one leg and then waits, so there is only one thing to look at.

**Status: not yet run on the robot** (2026-12-08). The logic is tested on
a simulated bus only.

## Running it

The web service holds the servo ports, so stop it first. Flamingo
refuses to start while it is running.

```bash
sudo systemctl stop crabora-agentix
cd ~/crabora/software
.venv/bin/python3 flamingo/flamingo.py --dry-run   # the plan, moves nothing
.venv/bin/python3 flamingo/flamingo.py             # stand, then lift leg 2
sudo systemctl start crabora-agentix               # when finished
```

| option | what it does | default |
|---|---|---|
| `--already-up` | skip the stand-up, for repeat tries | stands first |
| `--leg N` | which leg to lift | 2 |
| `--lift DEG` | how far the femur turns, 5-40 | 20 |
| `--hold SEC` | pause this long instead of waiting for Enter | wait for Enter |
| `--speed N` | femur speed, 100-600 steps/s | 200 |
| `--height MM` | standing height | 100 |
| `--min-volts V` | put the foot down below this supply voltage | 6.5 |
| `--no-pause` | skip the y/N prompts, `stand.py`'s too | asks |

## What happens, step by step

1. **Stand.** Runs `stand/stand.py` as it is, with its own prompts. It
   settles onto its belly first, even if it was already standing. If all
   six legs do not finish, flamingo stops here.
2. **Check.** Reads all 18 joints and moves nothing. Every joint must be
   powered and near its goal, the body must be no more than 25 mm below
   the standing height, and the supply must be at least 0.3 V above
   `--min-volts`. Then it asks before lifting.
3. **Lift.** Leg 2's femur turns up 20 degrees, in about a second. No
   other joint is sent anything; the other five legs just keep holding.
4. **Pause.** Holds until you press Enter, checking the supply voltage
   on the five planted legs' femurs, one about every 0.1 s.
5. **Lower.** The femur returns to the exact goal it had before the lift,
   not to a computed pose, so the stance ends as it began. Torque stays
   on and the robot stays standing.

## Where the foot goes

Only the femur turns. The knee keeps its angle, so the femur and tibia
swing together like one rigid piece and the foot follows an arc: up, and
also **outward**. From the normal 100 mm stand:

| `--lift` | foot rises | foot swings out |
|---|---|---|
| 10° | 23 mm | 19 mm |
| **20°** | **48 mm** | **33 mm** |
| 30° | 76 mm | 43 mm |
| 40° | 105 mm | 48 mm |

Keep that space beside the leg clear.

These figures, and the height printed during the pause, come from joint
angles. They cannot see the body sagging or the printed parts flexing.
`tests/test_07_tripod_lift.py` once computed 64 mm for feet that never
left the floor. **Trust your eyes over the number.**

## If something goes wrong

Each of these ends the run and sends the foot back down:

- the femur stalls on the way up
- the supply sags during the pause: low twice in a row on one servo, or
  0.5 V under the limit once (the same rule as `scurry.py`)
- a bus error
- Ctrl-C

If the foot cannot get back to its standing position, it says so. Support
the robot before doing anything else. To drop all torque, use
`utils/all_limp.py --yes`; the robot will fall, so hold it.

## What to look for

- Does the foot really leave the floor?
- Does the body lean toward the lifted leg, or sink?
- Does the foot come back down where it started, or drag?

If leg 2 looks solid, try `--leg 4` and `--leg 6`. Those three are
tripod B. Lifting all three together is the next step, and flamingo does
not do that yet.

## Tests

```bash
python3 flamingo/test_flamingo.py    # simulated servos, no robot needed
```

They check that only the one femur is ever commanded, that every failure
above sends it home, and that it refuses to lift from a limp, low or
out-of-position stance.
