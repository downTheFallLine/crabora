"""
feel -- what it feels like to be picked up.

Turns the IMU (and, when the robot is holding a pose, the servo
currents) into a handful of events a person would name:

    LIFTED       picked up off the floor
    SET_DOWN     put back down after a LIFTED
    TILTED       held at more than ~45 degrees
    UPSIDE_DOWN  turned over
    SHAKEN       shaken about
    SPUN         spun round flat
    TAPPED       a short knock while it was sitting still
    LONELY       nobody has touched it for a long time

Each event picks a line and a sound from reactions.json (the Pi picks,
so every open laptop says the same thing) and is published on a small
event hub that app.py streams to browsers at /api/events. ALL AUDIO IS
ON THE LAPTOP: the robot has no speaker (Tom, 2026-11-29). Nothing here
moves a servo. The one thing it may do to a motion is ask it to stop
(LIFTED while walking: someone has picked it up), which is the same
polite request STOP makes before it drops torque.

THE THRESHOLDS ARE FIRST GUESSES. They come from typical numbers for a
hand-held ~2 kg object, not from this robot. Record each handling with
utils/record_handling.py and tune THRESHOLDS from the logs before
trusting any of it.

How "lifted" is told:
  - standing under torque: the leg currents collapse when no foot
    carries weight. Far the strongest tell, and immune to bounces.
  - sitting or limp: a disturbance from rest that pushes upward
    (az above the learned resting az) and keeps going. A tap pushes too, but settles
    within a fraction of a second, which is how the two are split.

Its own motion would look like all of these, so while a motion runs
(and for SETTLE_S after) only UPSIDE_DOWN and load-lifted are reported.
"""

import collections
import csv
import io
import json
import math
import os
import random
import statistics
import sys
import threading
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_SOFTWARE = os.path.dirname(_HERE)
for _d in (_SOFTWARE, os.path.join(_SOFTWARE, "walk")):
    if _d not in sys.path:
        sys.path.insert(0, _d)

REACTIONS_PATH = os.path.join(_HERE, "reactions.json")

SAMPLE_HZ = 100          # the MPU-6050 is set to 125 Hz by imu_lib
AMPS_EVERY_S = 0.5       # servo current poll while no motion runs
AMPS_FRESH_S = 1.0       # a current older than this is not "now"
SETTLE_S = 2.0           # body sways for a moment after a motion ends
RETRY_IMU_S = 10.0

# First guesses -- see the module docstring. Units in the names.
THRESHOLDS = {
    # still = gravity only, nothing turning. Gravity is measured against
    # the robot's own resting reading (this MPU-6050 sits at ~1.035 g,
    # not 1.000), learned while the gyro is quiet.
    "still_g": 0.06,             # |g| within this of the resting |g|
    "rest_learn_tau_s": 2.0,     # how slowly the resting reading follows
    "rest_learn_max_g": 0.15,    # only learn while |g| is this close to 1
    "still_rate": 3.0,           # deg/s, gyro zeroed
    "still_rate_unzeroed": 10.0, # deg/s, if zero_gyro() has not worked yet
    "rest_s": 1.0,               # still this long = resting
    "cooldown_s": 2.5,           # same event again no sooner than this

    # lifted from rest, by feel
    # Tuned 2026-12-03 from doc/imu-logs/20261203-161359-lift-limp.csv:
    # a brisk lift peaked +0.14 g over resting az, a gentle one +0.08 g
    # (missed at the old 0.15). Resting noise is about +-0.02 g.
    "lift_up_g": 0.06,           # az above resting az by this during the disturbance
    "lift_confirm_s": 0.35,      # and still moving this long after it began
    "handled_after_s": 0.8,      # moved about this long, no lift = handled quietly

    # lifted, by load (robot standing under torque)
    "lift_base_amps": 0.5,       # resting total must be at least this
    "lift_load_frac": 0.25,      # total falls below this fraction of resting
    "lift_load_s": 0.6,          # for this long
    "lift_min_servos": 6,        # fresh readings needed to trust a total
    "lift_idle_max_amps": 0.15,  # during a motion: every fresh servo below this

    # set down
    "setdown_s": 1.5,            # still this long ...
    "setdown_az": 0.85,          # ... and upright
    "setdown_load_frac": 0.6,    # or the legs carry this much again

    # tap = short disturbance that settles at once
    "tap_settle_s": 0.3,
    "tap_max_s": 0.15,

    "upside_az": -0.7,           # g
    "upside_s": 0.3,
    "upright_az": 0.3,           # back above this re-arms UPSIDE_DOWN

    "tilt_deg": 45.0,
    "tilt_s": 0.4,
    "tilt_rearm_deg": 30.0,

    "window_s": 0.6,             # for shake and spin
    "shake_rate": 120.0,         # deg/s RMS over the window
    "shake_g": 0.5,              # a jolt: |g - 1| above this
    "shake_jolts": 6,            # jolts in the window
    "spin_rate": 150.0,          # deg/s mean yaw rate over the window
}

EVENT_TYPES = ("LIFTED", "SET_DOWN", "TILTED", "UPSIDE_DOWN", "SHAKEN",
               "SPUN", "TAPPED", "LONELY")
# Reported even while the robot is running a motion of its own.
DURING_MOTION = ("UPSIDE_DOWN", "LIFTED")
# Motions during which near-zero leg current means someone lifted it.
# Not relax/sit/lay_down/nudge: those unload the legs themselves.
LOAD_LIFT_MOTIONS = ("walk", "scurry", "turn", "dance", "scare")


# =============================================================
# DETECTOR -- pure: samples in, event names out. No hardware, so the
# tests can drive it with made-up traces.
# =============================================================
class Detector:
    def __init__(self, thresholds=None):
        self.th = {**THRESHOLDS, **(thresholds or {})}
        self.state = "unsettled"      # unsettled | rest | handled
        self.lifted = False
        self.still_since = None
        self.dist_start = None        # a disturbance that began at rest
        self.dist_up = 0.0
        self.rest_g = 1.0             # resting |g| and az, learned
        self.rest_az = 1.0
        self.last_t = None
        self.win = collections.deque()
        self.last_fire = {}
        self.upside = False
        self.tilted = False
        self.rest_amps = collections.deque(maxlen=20)
        self.load_base = None
        self._since = {}

    def forget_load(self):
        """Drop the learned resting load (after a motion, or STOP)."""
        self.rest_amps.clear()
        self.load_base = None
        self._since.pop("setdown_load", None)

    # a condition that must hold for `secs` before it counts
    def _held(self, key, cond, t, secs):
        if not cond:
            self._since.pop(key, None)
            return False
        return t - self._since.setdefault(key, t) >= secs

    def _fire(self, out, kind, t):
        if t - self.last_fire.get(kind, -1e9) < self.th["cooldown_s"]:
            return
        self.last_fire[kind] = t
        out.append(kind)

    def feed(self, t, ax, ay, az, gx, gy, gz, amps=None, amps_n=0,
             amps_max=None, moving=False, zeroed=True):
        th, out = self.th, []
        g = math.sqrt(ax * ax + ay * ay + az * az)
        rate = math.sqrt(gx * gx + gy * gy + gz * gz)
        still_rate = th["still_rate"] if zeroed else th["still_rate_unzeroed"]
        # Learn the resting reading while nothing turns and it's level-ish
        # and upright. Slow, so a lift's push barely moves it.
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        if (rate < still_rate and abs(g - 1.0) < th["rest_learn_max_g"]
                and az > th["setdown_az"] and not moving):
            k = min(1.0, dt / th["rest_learn_tau_s"])
            self.rest_g += k * (g - self.rest_g)
            self.rest_az += k * (az - self.rest_az)
        still = abs(g - self.rest_g) < th["still_g"] and rate < still_rate

        self.win.append((t, g, rate, gx, gy, gz))
        while self.win and self.win[0][0] < t - th["window_s"]:
            self.win.popleft()

        # --- always on: turned over ---------------------------------
        if not self.upside and self._held("upside", az < th["upside_az"], t,
                                          th["upside_s"]):
            self.upside = True
            self.state = "handled"
            self._fire(out, "UPSIDE_DOWN", t)
        elif self.upside and az > th["upright_az"]:
            self.upside = False

        # --- always on: lifted by load ------------------------------
        loaded = (amps is not None and amps_n >= th["lift_min_servos"])
        if moving:
            # Swinging legs draw current too, so the test is that every
            # fresh servo is near idle, not a fraction of a baseline.
            low = loaded and amps_max is not None and \
                amps_max < th["lift_idle_max_amps"]
        else:
            low = (loaded and self.load_base is not None
                   and self.load_base >= th["lift_base_amps"]
                   and amps < self.load_base * th["lift_load_frac"])
        if self._held("lowload", low, t, th["lift_load_s"]) and not self.lifted:
            self.lifted = True
            self.state = "handled"
            self.dist_start = None
            self.still_since = None
            self._fire(out, "LIFTED", t)

        if moving:
            # Its own motion: forget everything that motion looks like,
            # the resting load included -- a sit or relax changes it, and
            # a stale baseline would read the new, lighter load as a lift.
            self.forget_load()
            self.state = "unsettled" if not self.lifted else self.state
            self.still_since = None
            self.dist_start = None
            for k in ("tilt", "setdown_load"):
                self._since.pop(k, None)
            return [e for e in out if e in DURING_MOTION]

        self.still_since = (self.still_since or t) if still else None
        still_for = t - self.still_since if self.still_since else 0.0

        # --- shaken, spun -------------------------------------------
        if len(self.win) >= 10:
            n = len(self.win)
            rms = math.sqrt(sum(w[2] ** 2 for w in self.win) / n)
            jolts = sum(1 for w in self.win if abs(w[1] - 1.0) > th["shake_g"])
            if rms > th["shake_rate"] and jolts >= th["shake_jolts"]:
                self._fire(out, "SHAKEN", t)
                self.state = "handled"
                self.dist_start = None
            mean_gz = sum(w[5] for w in self.win) / n
            other = sum(math.hypot(w[3], w[4]) for w in self.win) / n
            if abs(mean_gz) > th["spin_rate"] and other < 0.6 * abs(mean_gz):
                self._fire(out, "SPUN", t)
                self.state = "handled"
                self.dist_start = None

        # --- tilted (not upside down: that has its own event) -------
        roll = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        lean = max(abs(roll), abs(pitch)) if az > -0.3 else 0.0
        if not self.tilted and not self.upside and self._held(
                "tilt", lean > th["tilt_deg"] and abs(g - 1.0) < 0.3, t,
                th["tilt_s"]):
            self.tilted = True
            self._fire(out, "TILTED", t)
        elif self.tilted and lean < th["tilt_rearm_deg"]:
            self.tilted = False

        # --- rest -> lifted / tapped / handled -> set down ----------
        if self.state == "unsettled":
            if still_for >= th["rest_s"]:
                self.state = "rest"

        elif self.state == "rest":
            # Learn the resting load, but never from the drop itself: a
            # gentle lift is "still" to the accelerometer, and averaging
            # those readings in would chase the baseline down after them.
            if loaded and still and not (
                    self.load_base and amps < self.load_base * th["lift_load_frac"]):
                self.rest_amps.append(amps)
                self.load_base = statistics.median(self.rest_amps)
            if self.dist_start is None:
                if not still:
                    self.dist_start, self.dist_up = t, az - self.rest_az
            else:
                self.dist_up = max(self.dist_up, az - self.rest_az)
                if still_for >= th["tap_settle_s"]:
                    length = self.still_since - self.dist_start
                    if length <= th["tap_max_s"]:
                        self._fire(out, "TAPPED", t)
                    self.dist_start = None
                elif (still_for == 0.0 and self.dist_up > th["lift_up_g"]
                      and t - self.dist_start >= th["lift_confirm_s"]):
                    self.lifted = True
                    self.state = "handled"
                    self.dist_start = None
                    self._fire(out, "LIFTED", t)
                elif t - self.dist_start > th["handled_after_s"]:
                    self.state = "handled"          # pushed about, not lifted
                    self.dist_start = None

        elif self.state == "handled":
            # Standing under torque, the legs say when it is down: held
            # gently in two hands it can be as still as on the floor.
            by_load = (loaded and self.load_base is not None
                       and self.load_base >= th["lift_base_amps"])
            settled = (not by_load and still_for >= th["setdown_s"]
                       and az > th["setdown_az"])
            on_feet = self._held(
                "setdown_load",
                by_load and amps > self.load_base * th["setdown_load_frac"],
                t, th["lift_load_s"])
            if settled or on_feet:
                if self.lifted:
                    self._fire(out, "SET_DOWN", t)
                self.lifted = False
                self.state = "rest"
                self.dist_start = None
        return out


# =============================================================
# REACTIONS -- what it says. reactions.json is meant to be edited by
# hand (by kids), so a broken file keeps the last good one and says so.
# =============================================================
class Reactor:
    def __init__(self, path=REACTIONS_PATH):
        self.path = path
        self.table = {"events": {}}
        self.error = None
        self._mtime = None
        self._last_line = {}
        self.mood = 0.0
        self._mood_t = time.monotonic()
        self.reload()

    def reload(self):
        try:
            m = os.path.getmtime(self.path)
        except OSError as e:
            self.error = f"cannot read {os.path.basename(self.path)}: {e}"
            return
        if m == self._mtime:
            return
        self._mtime = m
        try:
            with open(self.path) as f:
                table = json.load(f)
            if not isinstance(table.get("events"), dict):
                raise ValueError('needs an "events" section')
            self.table, self.error = table, None
        except (OSError, ValueError) as e:
            self.error = (f"{os.path.basename(self.path)} has a mistake, "
                          f"still using the last good one: {e}")

    def _decay(self):
        now = time.monotonic()
        half = float(self.table.get("mood_half_life_s", 60))
        self.mood *= 0.5 ** ((now - self._mood_t) / max(half, 1.0))
        self._mood_t = now

    @property
    def grumpy(self):
        self._decay()
        return self.mood >= float(self.table.get("grumpy_after", 4))

    def react(self, kind):
        """{label, line, sound, urgent, mood} for one event."""
        self.reload()
        if kind != "LONELY":
            self._decay()
            self.mood += 1.0
        spec = self.table["events"].get(kind, {})
        pool = (spec.get("grumpy") if self.grumpy else None) or \
            spec.get("lines") or []
        pool = [p for p in pool if isinstance(p, str) and p.strip()]
        line = None
        if pool:
            choices = [p for p in pool if p != self._last_line.get(kind)] or pool
            line = random.choice(choices)
            self._last_line[kind] = line
        return {
            "label": spec.get("label") or kind.replace("_", " ").title(),
            "line": line,
            "sound": spec.get("sound"),
            "urgent": bool(spec.get("urgent")),
            "mood": "grumpy" if self.grumpy else "happy",
        }

    @property
    def lonely_after_s(self):
        try:
            return float(self.table.get("lonely_after_s", 900))
        except (TypeError, ValueError):
            return 900.0


# =============================================================
# EVENT HUB -- a short history plus a condition to wait on. The web
# stream reads from here; anything else that wants to tell the laptop
# something (a game calling "Red light!") can publish here too.
# =============================================================
class Events:
    def __init__(self, keep=50):
        self._buf = collections.deque(maxlen=keep)
        self._cond = threading.Condition()
        # Ids keep rising across restarts: a browser reconnects with
        # Last-Event-ID from the previous run, and ids that restarted at 1
        # sat below it, so that tab heard nothing until the new run had
        # outnumbered the old one (seen 2026-12-03 after a reboot). Each id
        # is the clock in ms (or one more than the last, in a burst), so a
        # later run always starts above an earlier one -- a restart takes
        # seconds.
        self._next = int(time.time() * 1000)
        self.listeners = 0

    def publish(self, kind, **fields):
        with self._cond:
            self._next = max(self._next, int(time.time() * 1000))
            ev = {"id": self._next, "type": kind, "mono": time.monotonic(),
                  **fields}
            self._next += 1
            self._buf.append(ev)
            self._cond.notify_all()
        return ev

    def after(self, since):
        with self._cond:
            return [dict(e) for e in self._buf if e["id"] > since]

    def wait(self, since, timeout):
        """Events newer than `since`, waiting up to `timeout` for one."""
        with self._cond:
            self._cond.wait_for(
                lambda: self._buf and self._buf[-1]["id"] > since, timeout)
        return self.after(since)

    @property
    def last_id(self):
        with self._cond:
            return self._buf[-1]["id"] if self._buf else 0

    def listening(self, delta):
        with self._cond:
            self.listeners = max(0, self.listeners + delta)


def for_browser(ev):
    """An event as sent to a browser: its age, not its timestamp. The
    Pi's clock and the laptop's need not agree (no RTC, maybe no NTP on
    the hotspot), but an age measured here at send time always means
    the same thing."""
    out = {k: v for k, v in ev.items() if k != "mono"}
    out["age_s"] = round(time.monotonic() - ev["mono"], 2)
    return out


# =============================================================
# FEEL -- the background reader that ties it together
# =============================================================
class Feel:
    def __init__(self, arbiter, events=None, reactor=None,
                 stop_walk_when_lifted=True):
        self.arb = arbiter
        self.events = events or Events()
        self.reactor = reactor or Reactor()
        self.detector = Detector()
        self.stop_walk_when_lifted = stop_walk_when_lifted
        self.imu = None
        self.zeroed = False
        self.error = "not started"
        self.counts = collections.Counter()
        self._latest = None
        self._amps = (None, 0, None)          # total, n fresh, max
        self._stop = threading.Event()
        self._threads = []
        self._recorders = []
        self._rec_lock = threading.Lock()
        self._last_activity = time.monotonic()
        self._last_lonely = 0.0

    # --- lifecycle ---------------------------------------------------
    def start(self):
        for target in (self._imu_loop, self._amps_loop):
            th = threading.Thread(target=target, daemon=True,
                                  name=f"feel-{target.__name__}")
            th.start()
            self._threads.append(th)
        return self

    def stop(self):
        self._stop.set()

    # --- what other code may ask ---------------------------------------
    def latest(self, max_age=0.5):
        """The newest IMU reading, or None if the reader is not running.
        tools.imu_state uses this so the I2C bus has one owner."""
        r = self._latest
        if r is None or time.monotonic() - r.t > max_age:
            return None
        return r

    def describe(self):
        r = self.latest()
        return {
            "running": self.imu is not None,
            "error": self.error,
            "gyro_zeroed": self.zeroed,
            "state": self.detector.state,
            "lifted": self.detector.lifted,
            "load_base_amps": (round(self.detector.load_base, 2)
                               if self.detector.load_base else None),
            "reading": None if r is None else {
                "ax": round(r.ax, 3), "ay": round(r.ay, 3),
                "az": round(r.az, 3), "g": round(r.g_total, 3)},
            "counts": dict(self.counts),
            "listeners": self.events.listeners,
            "mood": "grumpy" if self.reactor.grumpy else "happy",
            "reactions_error": self.reactor.error,
            "thresholds": "first guesses -- tune from utils/record_handling.py logs",
        }

    def torque_dropped(self):
        """STOP released every servo: the legs carry nothing now, and
        that is not a lift. Called by app.py's /api/stop."""
        self.detector.forget_load()

    def inject(self, kind):
        """A pretend event, for testing the laptop side with no robot."""
        if kind not in EVENT_TYPES:
            raise ValueError(f"no such event {kind!r}; one of "
                             f"{', '.join(EVENT_TYPES)}")
        return self._publish(kind, test=True)

    def record(self, seconds):
        """Raw samples for the next `seconds`, as CSV text."""
        rows = []
        with self._rec_lock:
            self._recorders.append(rows)
        try:
            self._stop.wait(seconds)
        finally:
            with self._rec_lock:
                self._recorders.remove(rows)
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["t_s", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps",
                    "gz_dps", "g_total", "roll_deg", "pitch_deg",
                    "amps_total", "amps_servos", "amps_max", "motion",
                    "state", "events"])
        t0 = rows[0][0] if rows else 0.0
        for row in rows:
            w.writerow([f"{row[0] - t0:.3f}"] + list(row[1:]))
        return buf.getvalue(), len(rows)

    # --- internals ---------------------------------------------------
    def _motion_running(self):
        m = getattr(self.arb, "motion", None)
        if m:
            return m
        ended = getattr(self.arb, "motion_ended", 0.0)
        return "settling" if time.monotonic() - ended < SETTLE_S else None

    def _publish(self, kind, **extra):
        self.counts[kind] += 1
        if kind != "LONELY":
            self._last_activity = time.monotonic()
        r = self.reactor.react(kind)
        return self.events.publish("reaction", event=kind, **r, **extra)

    def _open_imu(self):
        from imu_lib import Imu, ImuError        # noqa: PLC0415
        imu = Imu().open()
        try:
            imu.zero_gyro(seconds=1.5)
            self.zeroed = True
        except ImuError:
            self.zeroed = False                    # moving; retry when still
        return imu

    def _imu_loop(self):
        period = 1.0 / SAMPLE_HZ
        still_since = None
        while not self._stop.is_set():
            if self.imu is None:
                try:
                    self.imu = self._open_imu()
                    self.error = None
                except Exception as e:             # noqa: BLE001
                    self.imu = None
                    self.error = f"{type(e).__name__}: {e}"
                    self._stop.wait(RETRY_IMU_S)
                    continue
            t_next = time.monotonic() + period
            try:
                r = self.imu.read()
            except Exception as e:                 # noqa: BLE001
                self.error = f"IMU read failed: {type(e).__name__}: {e}"
                try:
                    self.imu.close()
                finally:
                    self.imu = None
                continue
            self._latest = r
            motion = self._motion_running()
            amps, n, amax = self._amps
            if motion and motion not in LOAD_LIFT_MOTIONS:
                # relax, sit, lay_down and the settle after any motion
                # unload the legs on purpose: not a lift.
                amps, n, amax = None, 0, None
            fired = self.detector.feed(
                r.t, r.ax, r.ay, r.az, r.gx, r.gy, r.gz,
                amps=amps, amps_n=n, amps_max=amax,
                moving=bool(motion), zeroed=self.zeroed)
            for kind in fired:
                self._publish(kind, during=motion)
                if (kind == "LIFTED" and motion and motion != "settling"
                        and self.stop_walk_when_lifted):
                    self.arb.request_stop()

            # A gyro that could not be zeroed at startup (it was moving)
            # gets another go once it has sat still for 2 s.
            if not self.zeroed and not motion:
                if r.is_still or (abs(r.g_total - 1) < 0.05 and
                                  max(abs(r.gx), abs(r.gy), abs(r.gz)) < 10):
                    still_since = still_since or r.t
                    if r.t - still_since > 2.0:
                        try:
                            self.imu.zero_gyro(seconds=1.5)
                            self.zeroed = True
                        except Exception:          # noqa: BLE001
                            still_since = None
                else:
                    still_since = None

            self._maybe_lonely(motion)

            with self._rec_lock:
                if self._recorders:
                    row = (r.t, round(r.ax, 4), round(r.ay, 4), round(r.az, 4),
                           round(r.gx, 2), round(r.gy, 2), round(r.gz, 2),
                           round(r.g_total, 4), round(r.roll_deg, 1),
                           round(r.pitch_deg, 1),
                           "" if amps is None else round(amps, 3), n,
                           "" if amax is None else round(amax, 3),
                           motion or "", self.detector.state,
                           " ".join(fired))
                    for rows in self._recorders:
                        rows.append(row)
            if self.detector.state != "rest" and not motion:
                self._last_activity = time.monotonic()
            delay = t_next - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    def _maybe_lonely(self, motion):
        if motion or self.events.listeners == 0:
            return
        now = time.monotonic()
        after = self.reactor.lonely_after_s
        if after <= 0:
            return
        if now - self._last_activity > after and now - self._last_lonely > after:
            self._last_lonely = now
            self._publish("LONELY")

    def _amps_loop(self):
        """Servo currents, on their own thread: a full read of 18 servos
        holds the bus for tens of milliseconds, which would leave holes
        in the 100 Hz IMU stream."""
        try:
            from gait_lib import LAST_CURRENT    # noqa: PLC0415
        except Exception:                          # noqa: BLE001
            return                                 # no servo SDK: IMU only
        while not self._stop.wait(AMPS_EVERY_S):
            if not getattr(self.arb, "available", False):
                self._amps = (None, 0, None)
                continue
            if not self._motion_running():
                self.arb.try_currents()            # never waits
            now = time.monotonic()
            fresh = [a for a, when in list(LAST_CURRENT.values())
                     if now - when < AMPS_FRESH_S]
            self._amps = ((sum(fresh), len(fresh), max(fresh))
                          if fresh else (None, 0, None))
