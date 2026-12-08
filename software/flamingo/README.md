# CRABORA flamingo

Stand up, lean away from one leg, pick its foot up, pause, put it back
down.

This is the first step toward a carefully built tripod gait. A tripod
gait lifts three feet at once and moves the body while they are up. If
that goes wrong, there are a dozen possible reasons. Flamingo lifts one
leg and then waits, so there is only one thing to look at.

**Status (2026-12-08):** run on the robot on leg 2, lifts of 20-55
degrees and leans of 0-10 mm, no faults. At the defaults the foot ends up
about 2 inches (50 mm) off the floor, by eye. Leg 2 stepped forward 20
degrees and leg 4 stepped 30. Leg 6's first step did not count: coxa IDs
51 and 61 were swapped, so leg 5's coxa turned with its foot planted.
That is fixed (`doc/servoNotes.md`), and all six legs have since stepped in
two full 40 mm steps. Lifting three legs at once (`stool.py`) has run, but
not all three feet left the floor. **Check leg 6 before standing again**:
see "Leg 6" below.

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
| `--lift DEG` | how far the femur turns, 5-60 | 55 |
| `--lean MM` | how far the two neighbours push down first, 0-15 | 10 |
| `--swing DEG` | turn the raised leg before planting it: + front, - back | 0 (straight down) |
| `--step MM` | land the foot this far straight ahead of its normal spot, up to 60 either way | off |
| `--hold SEC` | pause this long instead of waiting for Enter | wait for Enter |
| `--speed N` | femur speed, 150-600 steps/s | 200 |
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
3. **Lean.** The neighbours, legs 1 and 3, push down 10 mm with their
   femurs and tibias, tipping the body away from leg 2.
4. **Lift.** Leg 2's femur turns up 55 degrees, in about three seconds.
   Nothing else moves. It prints how far the body tilted from standing,
   if the IMU is there.
5. **Pause.** Holds until you press Enter, checking the supply voltage
   on the five planted legs' femurs, one about every 0.1 s.
6. **Lower.** The femur returns to the exact goal it had before the lift,
   then the neighbours return to theirs. They are the recorded goals, not
   a computed pose, so the stance ends as it began. Torque stays on and
   the robot stays standing.

## Taking a step: `--swing`

```bash
.venv/bin/python3 flamingo/flamingo.py --already-up --swing 20    # forward
.venv/bin/python3 flamingo/flamingo.py --already-up --swing -20   # back again
```

After the pause, the coxa turns the raised leg toward the front, it
pauses again, and the foot goes down **there and stays there**. That is
one step of one leg. The body does not move: in a gait, that comes from
all the planted coxas turning back together.

From centre, 20 degrees moves the foot about 62 mm. The swing is relative
to where the leg is now, so the same number negative steps it back. It
refuses to leave a coxa more than 30 degrees off centre, half the gap to
the next leg. If the coxa stalls or you press Ctrl-C part-way, the foot
goes down wherever the swing had got to.

## Stepping straight ahead: `--step`

```bash
.venv/bin/python3 flamingo/flamingo.py --already-up --leg 2 --step 40
.venv/bin/python3 flamingo/flamingo.py --already-up --leg 2 --step 0   # normal spot
```

A 30 degree swing moved leg 2's foot 86 mm ahead, leg 4's 58 and leg 6's
30, each with a different sideways shift. `--step 40` puts any leg's foot
40 mm straight ahead of its normal standing spot, wherever it is now, so
all the feet step the same way. That is what `glide.py` needs.

It moves the knee and femur as well as the coxa. A rear leg folds to step
forward, which makes the foot hang lower, so the femur lifts further to
make up for it. If a joint stalls part-way, the leg goes back in the air
and lands where it started.

## One whole step, one leg at a time

```bash
F=".venv/bin/python3 flamingo/flamingo.py --already-up"
$F --leg 2 --step 40;  $F --leg 4 --step 40;  $F --leg 6 --step 40
.venv/bin/python3 flamingo/glide.py --distance 40 --stay
$F --leg 1 --step 0;   $F --leg 3 --step 0;   $F --leg 5 --step 0
```

Three feet go ahead, the body slides over them, and the other three catch
up (`--step 0` is their normal spot under the body's NEW position). First
run 2026-12-08: no stalls or faults, supply 7.3 V or better, and every
joint back at its normal standing angle. Run twice; Tom watched the second
and it walked the 40 mm well.

## Where the foot goes

Only the femur turns. The knee keeps its angle, so the femur and tibia
swing together like one rigid piece and the foot follows an arc: up, and
also **outward**. From the normal 100 mm stand:

| `--lift` | foot rises | foot swings out |
|---|---|---|
| 10° | 23 mm | 19 mm |
| 20° | 48 mm | 33 mm |
| 35° | 90 mm | 46 mm |
| **55°** | **148 mm** | **45 mm** |

Keep that space beside the leg clear.

These figures, and the height printed during the pause, come from joint
angles. They cannot see the body sagging or the printed parts flexing.
`tests/test_07_tripod_lift.py` once computed 64 mm for feet that never
left the floor. **Trust your eyes over the number.**

## Why it leans first

On the first run, 20 degrees should have put the foot 44 mm up, and it
never left the floor. Leg 2 had been holding up the right side. As it
lifts, legs 1 and 3 take its share of the weight and give, so the body
tips toward leg 2. The IMU showed the tilt building until roughly 20-25
degrees of lift, then levelling off.

Pushing legs 1 and 3 down first cancels part of that. Leg 2, 35 degree
lift:

| `--lean` | body tilt toward leg 2 with the foot up |
|---|---|
| 0 | 1.9° |
| 3 mm | 1.6° |
| 6 mm | 1.4° |
| 10 mm | 1.0° |

That is about 0.09 degrees per mm, so a fully level body would need
around 20 mm, more than `--lean` allows. The rest has to come from less
give in legs 1 and 3: check their screws.

## The missing 100 mm

At 55 degrees with a 10 mm lean, the joint angles say the foot is 147 mm
up. It measured about 50. The remaining 1.1 degrees of tilt explains only
part of that; the rest is **not explained yet**. Suspects: the whole body
sinking evenly (the IMU cannot see that), flex in the printed parts, and
slack in leg 2's own femur or knee joint, which would let the foot hang
low. Check leg 2's screws first. Other legs may need a different lift.

The printed roll is NEGATIVE when the body tips toward leg 2 (right), and
pitch is off the same way for legs 4 and 6: every reading points to the
opposite corner. A roll call confirmed the leg numbers, so the suspect is
`MOUNT_YAW_DEG = 180` in `imu_lib.py`. Tip the body by hand and check
before anything steers by it. The sizes are fine; only the direction is
in doubt.

## If something goes wrong

Each of these ends the run and sends the foot back down:

- the femur stalls on the way up
- the supply sags during the pause: low twice in a row on one servo, or
  0.5 V under the limit once (the same rule as `scurry.py`)
- a neighbour stalls while leaning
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
tripod B. `stool.py`, below, lifts all three together.

## Moving the body: `glide.py`

Flamingo moves a foot and leaves the body still. `glide.py` does the
opposite: all six feet stay planted and the body slides forward over
them. It is the half of a step that gets the robot anywhere.

```bash
.venv/bin/python3 flamingo/glide.py --plan-only   # reads joints, moves nothing
.venv/bin/python3 flamingo/glide.py               # 30 mm forward, pause, back
.venv/bin/python3 flamingo/glide.py --stay        # leave the body forward
```

Turning all the coxas back by the same angle would not work: the legs
point six ways, so each foot would be pulled a different distance and
direction. Glide works out separate coxa, femur and tibia angles for each
leg, from wherever its foot is now, in 5 mm moves.

**Tape a mark beside a couple of feet first.** If a foot leaves its mark,
a joint or the geometry is off. A sag, a stall or Ctrl-C stops it where it
is, with six feet down and torque on.

Run on the robot 2026-12-08: 30 mm forward and back with legs 2, 4 and 6
already swung 30 degrees, twice. No stalls. Tom watched the tape marks:
the feet stayed in place and the body moved forward and back.

## Standing on three legs: `stool.py`

```bash
.venv/bin/python3 flamingo/stool.py               # legs 2 4 6 up 10 degrees, 3 s
.venv/bin/python3 flamingo/stool.py --lift 30 --hold 5
```

Lifts a whole tripod together, holds, and puts it back. No stepping. It
asks whether the other three legs and the servo supply can hold the robot
on their own, which a tripod gait needs at every step.

The femurs rise 5 degrees at a time so the weight moves over gradually.
After each bit, and all through the hold, it checks the standing legs and
puts the feet down if the supply sags, a servo draws over 1.5 A, or a joint
droops more than 9 degrees. Power is logged to `logs/power/`. Work up from
a small lift, with hands ready to catch the body.

### Results so far: not proven

Legs 2, 4 and 6 lifted, 2026-12-08, no stalls or faults:

| lift | hold | lowest supply | peak current, all 18 servos | standing legs during the hold |
|---|---|---|---|---|
| 10° | 3 s | 7.3 V | 0.54 A | 0.21 A, droop 1.4° |
| 35° | 5 s | 7.3 V | 0.91 A | 0.29 A, droop 1.6° |
| 35° | 10 s | 7.2 V | 1.07 A | 0.30 A, droop 1.6° |

Not all three feet left the floor. After the last run Tom reported "two
didnt come off ground" (leg 2, or two of the legs: not settled). Nobody
checked leg 4's foot. The standing legs' current and droop hardly changed
on the way up, which also suggests they never took the full weight.

So the good power numbers do **not** show that three legs, or the supply,
can hold the robot. Currents are the servos' own estimates. Stool does not
lean first, and flamingo needed 55 degrees plus a lean to clear leg 2, so
55 degrees is the next try, once leg 6 checks out.

### Leg 6: look at this first

After the last run, with the robot back on six legs, Tom saw leg 6's foot
still off the floor. Its femur servo (62) read 3 degrees from its normal
standing goal, under one of the highest loads of the six femurs, as if the
foot were pressing on the floor. **Not explained.** With the power off,
compare it with leg 5: a loose or slipped femur horn, a loose screw, a
cracked part, or something caught in the leg.

## Tests

```bash
python3 flamingo/test_flamingo.py    # simulated servos, no robot needed
python3 flamingo/test_glide.py
python3 flamingo/test_stool.py
```

`feet.py` is the geometry flamingo and glide share.

They check that only the lifted femur and its two neighbours are ever
commanded, in the right order, that every failure above sends them home, and that it refuses to lift from a limp, low or
out-of-position stance.
