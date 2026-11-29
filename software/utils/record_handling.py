#!/usr/bin/env python3
"""
record_handling -- capture what each kind of handling looks like on the IMU
==========================================================================

Step 1 of the pick-me-up reactions plan (doc/Crabora-pickup-reactions-plan.xlsx).
feel.py's thresholds are first guesses; these traces are what they get
tuned from.

Talks to the running agentix service rather than opening the IMU
itself, so the service does not have to be stopped and the servo
currents come along too (the service owns the servo bus). Each run
counts down, records, and saves a CSV in doc/imu-logs/ on THIS machine,
so it can run from the Mac against the Pi.

Do each one a few times:

    lift      lift straight up off the floor, hold it a moment
    carry     walk around holding it
    setdown   (start held) put it down and let go
    tilt      tip it past 45 degrees and back
    upside    turn it upside down, hold, turn it back
    shake     shake it
    spin      spin it flat, like a turntable
    tap       knock on the deck once while it sits still
    walk      let it walk (no handling) -- the false-alarm check

Try lift both ways: with it limp/sitting, and standing under torque
(that's when the servo-current tell works).

Usage:
    python3 utils/record_handling.py lift
    python3 utils/record_handling.py tap --seconds 5
    python3 utils/record_handling.py shake --host crabora.local
    python3 utils/record_handling.py --list
"""

import argparse
import datetime
import json
import os
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), "doc", "imu-logs")

KINDS = {
    "lift": "lift it straight up off the floor and hold it",
    "carry": "walk around holding it",
    "setdown": "put it down and let go",
    "tilt": "tip it past 45 degrees, then back",
    "upside": "turn it upside down, hold, turn it back",
    "shake": "shake it",
    "spin": "spin it flat like a turntable",
    "tap": "knock on the deck once",
    "walk": "start a walk from the web UI, hands off",
    "still": "leave it alone (the baseline)",
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("kind", nargs="?", help="what you are about to do")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--host", default="localhost",
                    help="where agentix runs (default localhost)")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--countdown", type=int, default=3)
    ap.add_argument("--note", default="", help="added to the file name")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    if args.list or not args.kind:
        for k, what in KINDS.items():
            print(f"  {k:8s} {what}")
        return 0
    if args.kind not in KINDS:
        print(f"unknown kind {args.kind!r}; --list shows them. (Anything "
              f"else? Use it anyway with --note.)")
        return 2

    base = f"http://{args.host}:{args.port}"
    try:
        with urllib.request.urlopen(f"{base}/api/feel", timeout=5) as r:
            state = json.load(r)["result"]
    except (urllib.error.URLError, OSError, KeyError, ValueError) as e:
        print(f"cannot reach agentix at {base}: {e}")
        return 1
    if not state.get("running"):
        print(f"agentix is up but the IMU reader is not: {state.get('error')}")
        return 1

    print(f"\n  {args.kind}: {KINDS[args.kind]}  ({args.seconds:g} s)")
    for n in range(args.countdown, 0, -1):
        print(f"  {n}...", flush=True)
        time.sleep(1)
    print("  GO", flush=True)

    req = urllib.request.Request(
        f"{base}/api/feel/record",
        data=json.dumps({"seconds": args.seconds}).encode(),
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=args.seconds + 10) as r:
            text = r.read().decode()
            samples = r.headers.get("X-Samples", "?")
    except urllib.error.HTTPError as e:
        print(f"  recording failed: {e.code} {e.read().decode()[:200]}")
        return 1
    except (urllib.error.URLError, OSError) as e:
        print(f"  recording failed: {e}")
        return 1

    os.makedirs(LOG_DIR, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    note = f"-{args.note}" if args.note else ""
    path = os.path.join(LOG_DIR, f"{args.kind}{note}-{stamp}.csv")
    with open(path, "w") as f:
        f.write(text)
    fired = [ln.rsplit(",", 1)[-1] for ln in text.splitlines()[1:]]
    fired = [e for e in fired if e.strip()]
    print(f"  stop. {samples} samples -> {os.path.relpath(path)}")
    print(f"  feel.py fired: {', '.join(fired) if fired else 'nothing'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
