## Notes on Servo

Project is based on Feetech STS3215 servos

### Dimension of servo is:

45.2 mm x 24.7 mm x 35 mm (Length x Width x Height)

### Electrical

Electrical connection from servo is via 3 pin Molex 5264 (power, signal, ground)

Servos are daisy chained within a leg (tibia, femur, coxa)

Coxa is wired upstream to the URT.

### Six-leg interconnect (URT-2)

3x FE-URT-2 boards are used for the 6-leg hexapod. Each FE-URT-2 has two
servo-bus connector ports built in, so it natively joins 2 legs' coxa
cables with no splitter or extra part needed:

- one board: legs 1 & 2
- one board: legs 3 & 4
- one board: legs 5 & 6

(as found by a bus scan 2026-12-08; the software doesn't require this
specific pairing)

**2026-12-08: coxa IDs 51 and 61 were swapped.** A roll call on the test
stand (moving one joint at a time in ID order) showed servo 51 on leg 6 and
61 on leg 5. Their stored IDs were exchanged. Legs 5 and 6 share a board, so
a bus scan cannot catch this; only watching can. Do a roll call after
replacing or refitting any servo.

Power is routed into each FE-URT-2 (not a separate power bus); the
URT-2's bus connectors carry both power and signal downstream to its two
legs. `software/crabora_bus.py`'s `MultiBus` opens every URT the Mac can
see and auto-discovers which servo lives on which URT at runtime, so the
leg-to-URT pairing above doesn't need to be hardcoded anywhere.


