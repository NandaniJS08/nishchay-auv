#!/usr/bin/env python3
"""
RoboFest Gujarat 6.0 - AUV mission state machine
=================================================
Plain Python state machine (no SMACH / BehaviorTree library). The mission only
READS topics and PUBLISHES orders; the control node turns the orders into
thruster commands. Same idea as Cabrillo's "mission API": the mission code
reads like the paper plan (see the tables in build_finale / build_poc).

Run (ROS 2 Jazzy, after `source /opt/ros/jazzy/setup.bash`):
    python3 mission_node.py --ros-args -p mission:=finale        # or poc
    python3 mission_node.py --ros-args -p mission:=finale -p cruise_depth:=0.9
Test with NO ROS at all (fake pool, runs in a second):
    python3 fake_pool.py --offline
Draw the bonus 2D map from a mission log:
    python3 mission_node.py --plot mission_20261203_141500.json

TOPICS IN (what the mission reads)
  /depth               std_msgs/Float32   metres, positive DOWN
  /yaw                 std_msgs/Float32   heading 0-360 deg, clockwise (IMU)
  /vision/detections   std_msgs/String    one camera frame of detections (FORMAT below)
  /vision/qr           std_msgs/String    text of a QR code that was just decoded
  /acoustic/bearing    std_msgs/Float32   pinger direction in deg relative to the nose,
                                          + = right, NaN = nothing heard
  /leak                std_msgs/Bool      true = water inside -> surface now
  /mission/start       std_msgs/Bool      true = go (magnetic start switch on the Teensy)

TOPICS OUT (orders, re-sent every tick so the control node can detect a dead mission)
  /cmd/enable   Bool     false = thrusters must stay off
  /cmd/depth    Float32  target depth (m)
  /cmd/yaw      Float32  target heading (deg)
  /cmd/surge    Float32  forward/back effort -1..1 (open loop, no DVL)
  /cmd/sway     Float32  right/left effort   -1..1 (open loop)
  /cmd/drop     Int32    release ball number N (sent once per drop)
  /mission/state String  current state name
  /mission/log   String  human-readable events

DETECTION FORMAT (/vision/detections)
  JSON:  {"objects":[{"label":"gate","cam":"front","cx":0.1,"cy":0.0,
                      "w":0.4,"h":0.3,"conf":0.9}, ...]}
  or short text, easy to type with `ros2 topic pub` (objects split by ';'):
         "gate front 0.1 0.0 0.4 0.3 0.9; drum_blue front -0.5 0 0.1 0.3 0.8"
  cx, cy : box centre, -1..+1, 0 = image centre, +cx = right, +cy = down
  w, h   : box size as a fraction of the image width / height (0..1)
  cam    : "front" or "down" (down camera mounted with image top = robot nose)
  labels : gate, drum_blue, drum_red, green_mat, qr_object
"""
import json
import math
import os
import sys
import time

DRUM_HEIGHT_M = 1.22      # drums are 2 ft diameter x 4 ft tall (rulebook)

# =============================================================================
# 1. SETTINGS - everything you will tune at the pool lives here.
#    Each one is also a ROS parameter (-p name:=value; write floats as 1.0, not 1).
# =============================================================================
P = {
    "tick_hz": 10.0,
    # --- mode -------------------------------------------------------------
    "gate_mode": "full",       # "full" = fwd, U-turn, reverse, U-turn, fwd again
                               # "single" = forward once (if the gate run is a separate lane)
    "qr_sweep": True,          # do the zig-zag QR search after the reverse gate pass
    "balls": 1,                # how many balls the dropper holds
    "has_down_cam": True,      # False -> drop after a timed overshoot past the drum
    # --- depths (m, positive down) - MEASURE AT THE VENUE ------------------
    "cruise_depth": 0.8,       # depth for the gate (aim at the gate's middle)
    "transit_depth": 0.45,     # depth for crossing to the mat: ABOVE the drum tops
    "scan_depth": 0.45,        # depth over the drums = pool depth - 1.22 - robot half
                               # height - 0.15 m clearance (never break the surface)
    "max_depth": 1.2,          # never command deeper than this (pool depth - 0.3)
    "depth_tol": 0.10,
    "heading_tol": 6.0,
    # --- motion (effort -1..1) and calibrated speeds for dead reckoning ----
    "slow": 0.25,
    "cruise": 0.5,
    "speed_fwd_mps": 0.6,      # measured speed at effort 1.0 forward
    "speed_side_mps": 0.4,     # measured speed at effort 1.0 sideways
    "turn_rate_dps": 30.0,     # how fast the heading target is swung in turns
    "uturn_dir": 1,            # +1 = U-turns go right (clockwise), -1 = left
    "servo_gain": 0.8,         # visual steering: fraction of the bearing error per tick
    "center_gain": 0.6,        # down-camera centring gain
    # --- cameras / detections ---------------------------------------------
    "hfov_deg": 70.0,
    "vfov_deg": 50.0,
    "min_conf": 0.5,
    "confirm_ticks": 3,        # target must be seen this many ticks in a row
    "det_max_age": 0.5,        # detections older than this (s) are ignored
    # --- step time limits and distances (s) ------------------------------
    "dive_timeout_s": 20.0,
    "gate_search_s": 30.0,
    "gate_approach_s": 60.0,
    "gate_close_w": 0.70,      # gate box this wide (fraction of image) = close enough
    "gate_pass_s": 10.0,       # straight run that carries the robot through + ~1 m past
    "gate_blind_s": 14.0,      # straight run if the gate was never seen
    "sweep_deg": 30.0,         # nose swing while searching
    "turn_timeout_s": 20.0,
    "qr_sweep_s": 60.0,
    "qr_leg_s": 6.0,
    "qr_step_s": 3.0,
    "qr_side": 1,              # +1 = zig-zag drifts right, -1 = left
    "qr_target": 5,            # stop sweeping once this many codes are read
    "transit_s": 40.0,
    "mat_search_s": 40.0,
    "drum_scan_s": 30.0,
    "scan_sweep_deg": 50.0,
    "drum_approach_s": 60.0,
    "drum_close_h": 0.70,      # drum box this tall in the front camera = nearly there
    "over_search_s": 15.0,     # creep this long waiting for the down camera to see the drum
    "drum_center_tol": 0.15,
    "dropper_offset_m": 0.20,  # no-down-camera mode: how far the dropper sits behind the
                               # camera; creep = (range from drum size + this) / speed
    "drop_wait_s": 2.5,
    "clear_s": 5.0,            # back away from the drums before diving again
    "home_straight_s": 5.0,    # after the last gate pass, run on to the start zone
    "poc_hold_s": 45.0,        # PoC: hold depth + heading demo
    "poc_leg_s": 5.0,          # PoC: forward leg - keep it SHORT of the gate (2 m ahead)
    "poc_look_s": 40.0,
    # --- global failsafes (mission clock, s since start) -------------------
    "t_force_return": 480.0,   # 8:00 -> stop whatever you are doing and go home
    "t_force_surface": 570.0,  # 9:30 -> surface where you are
    "sensor_timeout_s": 3.0,   # /depth or /yaw silent this long -> surface
    "start_delay_s": 0.0,      # >0: start by itself N s after launch (no start switch)
    "max_visits": 3,           # a state entered more often than this is skipped
    "log_dir": ".",
}


# =============================================================================
# 2. Small helpers
# =============================================================================
def wrap360(a):
    return a % 360.0


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Det:
    """One detection box from the vision node."""
    __slots__ = ("label", "cam", "cx", "cy", "w", "h", "conf")

    def __init__(self, label, cam="front", cx=0.0, cy=0.0, w=0.1, h=0.1, conf=1.0):
        self.label, self.cam = label, cam
        self.cx, self.cy, self.w, self.h, self.conf = cx, cy, w, h, conf

    def __repr__(self):
        return f"{self.label}@{self.cam}(cx={self.cx:+.2f} cy={self.cy:+.2f} w={self.w:.2f} h={self.h:.2f})"


def parse_detections(text):
    """JSON or short text -> list of Det. Bad input -> empty list (never crash)."""
    text = (text or "").strip()
    out = []
    if not text:
        return out
    try:
        if text[0] in "{[":
            data = json.loads(text)
            objs = data.get("objects", []) if isinstance(data, dict) else data
            for o in objs:
                out.append(Det(str(o["label"]), str(o.get("cam", "front")),
                               float(o.get("cx", 0.0)), float(o.get("cy", 0.0)),
                               float(o.get("w", 0.1)), float(o.get("h", 0.1)),
                               float(o.get("conf", 1.0))))
        else:
            for part in text.split(";"):
                f = part.split()
                if not f:
                    continue
                nums = [float(v) for v in f[2:7]]
                nums += [0.0, 0.0, 0.1, 0.1, 1.0][len(nums):]
                out.append(Det(f[0], f[1] if len(f) > 1 else "front", *nums))
    except (ValueError, KeyError, TypeError, AttributeError, IndexError):
        return []
    return out


class Confirm:
    """True once the condition has held for n ticks in a row."""

    def __init__(self, n):
        self.n, self.c = max(1, int(n)), 0

    def update(self, ok):
        self.c = self.c + 1 if ok else 0
        return self.c >= self.n


# =============================================================================
# 3. The "mission API": what states are allowed to read and order.
#    Control and vision are hidden behind it (Cabrillo-style).
# =============================================================================
class Robot:
    def __init__(self, params, publish, clock):
        self.p = params
        self._publish = publish          # publish(key, value)
        self.now = clock                 # seconds (time.monotonic or sim time)
        # latest sensor values
        self.depth = self.yaw = None
        self.t_depth = self.t_yaw = -1e9
        self.dets, self.t_dets, self._t_dets_used = [], -1e9, -1e9
        self.pinger, self.t_pinger = None, -1e9
        self.leak = False
        self.start = False
        # mission bookkeeping
        self.home = None                 # heading at start = direction of the gate
        self.t0 = None                   # mission clock start
        self.locked_heading = None
        self.cmd = {"enable": False, "depth": 0.0, "yaw": 0.0, "surge": 0.0, "sway": 0.0}
        # dead-reckoned position (m): x = forward from start, y = right
        self.x = self.y = 0.0
        self._t_last, self._t_path = None, -1e9
        self.path, self.events = [], []
        self.qr = {}                     # text -> where/when it was read
        self.drum_obs, self.pinger_obs = [], []
        self.balls_used = 0
        self.drops = []
        self.log_file = None

    # ---------- inputs (called by ROS subscribers or the fake pool) ----------
    def on_depth(self, v):
        self.depth, self.t_depth = float(v), self.now()

    def on_yaw(self, v):
        self.yaw, self.t_yaw = float(v) % 360.0, self.now()

    def on_detections(self, text):
        self.dets, self.t_dets = parse_detections(text), self.now()

    def on_qr(self, text):
        text = (text or "").strip()
        if text and text not in self.qr and self.t0 is not None:
            self.qr[text] = {"t": round(self.mission_time(), 1),
                             "x": round(self.x, 2), "y": round(self.y, 2)}
            self.log(f"QR #{len(self.qr)} read: {text!r}")

    def on_pinger(self, v):
        v = float(v)
        if math.isnan(v):
            return
        self.pinger, self.t_pinger = v, self.now()
        if self.home is not None and self.yaw is not None:
            self.pinger_obs.append((round(self.x, 2), round(self.y, 2),
                                    round(wrap180(self.yaw - self.home + v), 1)))

    def on_leak(self, v):
        if v and not self.leak:
            self.log("LEAK DETECTED")
        self.leak = bool(v)

    def on_start(self, v):
        if v:
            self.start = True

    # ---------- orders ----------
    def enable(self, on=True):
        self.cmd["enable"] = bool(on)

    def set_depth(self, d):
        self.cmd["depth"] = clamp(float(d), 0.0, self.p["max_depth"])

    def set_heading(self, h):
        self.cmd["yaw"] = wrap360(float(h))

    def forward(self, effort):
        self.cmd["surge"] = clamp(float(effort), -1.0, 1.0)

    def strafe(self, effort):
        self.cmd["sway"] = clamp(float(effort), -1.0, 1.0)

    def stop(self):
        self.cmd["surge"] = self.cmd["sway"] = 0.0

    def drop(self):
        n = self.balls_used
        self.balls_used += 1
        self.drops.append({"ball": n, "t": round(self.mission_time(), 1),
                           "x": round(self.x, 2), "y": round(self.y, 2)})
        self._publish("drop", n)
        self.log(f"DROP ball {n} at x={self.x:.1f} y={self.y:.1f}")
        return n

    def flush(self):
        """Re-send all setpoints (called every tick)."""
        for k in ("enable", "depth", "yaw", "surge", "sway"):
            self._publish(k, self.cmd[k])

    # ---------- questions ----------
    def rel(self, offset):
        """Heading 'offset' degrees from the start heading (0 = towards the gate)."""
        base = self.home if self.home is not None else (self.yaw or 0.0)
        return wrap360(base + offset)

    def mission_time(self):
        return 0.0 if self.t0 is None else self.now() - self.t0

    def sensors_ok(self):
        n, to = self.now(), self.p["sensor_timeout_s"]
        return n - self.t_depth < to and n - self.t_yaw < to

    def at_depth(self):
        return self.depth is not None and abs(self.depth - self.cmd["depth"]) < self.p["depth_tol"]

    def heading_error(self, target=None):
        target = self.cmd["yaw"] if target is None else target
        return 180.0 if self.yaw is None else wrap180(target - self.yaw)

    def at_heading(self, target=None):
        return abs(self.heading_error(target)) < self.p["heading_tol"]

    def see_all(self, label, cam=None):
        """Fresh detections with this label (or tuple of labels), biggest first."""
        if self.now() - self.t_dets > self.p["det_max_age"]:
            return []
        labels = (label,) if isinstance(label, str) else tuple(label)
        res = [d for d in self.dets
               if d.label in labels and (cam is None or d.cam == cam)
               and d.conf >= self.p["min_conf"]]
        res.sort(key=lambda d: d.w * d.h, reverse=True)
        return res

    def see(self, label, cam=None):
        res = self.see_all(label, cam)
        return res[0] if res else None

    def bearing_of(self, det):
        """Degrees from the nose to a front-camera detection (+ = right)."""
        return det.cx * self.p["hfov_deg"] / 2.0

    def pinger_bearing(self, max_age=3.0):
        if self.pinger is not None and self.now() - self.t_pinger < max_age:
            return self.pinger
        return None

    # ---------- bookkeeping every tick: dead reckoning + map observations ----------
    def update(self):
        now = self.now()
        p = self.p
        if (self._t_last is not None and self.cmd["enable"]
                and self.yaw is not None and self.home is not None):
            dt = min(now - self._t_last, 0.5)
            psi = math.radians(wrap180(self.yaw - self.home))
            v = self.cmd["surge"] * p["speed_fwd_mps"]
            s = self.cmd["sway"] * p["speed_side_mps"]
            self.x += (v * math.cos(psi) - s * math.sin(psi)) * dt
            self.y += (v * math.sin(psi) + s * math.cos(psi)) * dt
        self._t_last = now
        if self.home is None:
            return
        if now - self._t_path >= 0.5:
            self._t_path = now
            self.path.append((round(self.mission_time(), 1), round(self.x, 2),
                              round(self.y, 2), round(self.depth or 0.0, 2)))
        # every new camera frame: estimate where each drum is (for the 2D map)
        if self.t_dets > self._t_dets_used and self.yaw is not None:
            self._t_dets_used = self.t_dets
            for d in self.dets:
                if (d.cam == "front" and d.label in ("drum_blue", "drum_red")
                        and d.conf >= p["min_conf"] and 0.05 < d.h < 0.95):
                    ang = math.radians(d.h * p["vfov_deg"])
                    rng = DRUM_HEIGHT_M / (2.0 * math.tan(ang / 2.0))
                    if rng > 12.0:
                        continue
                    brg = math.radians(wrap180(self.yaw - self.home) + self.bearing_of(d))
                    self.drum_obs.append((d.label, self.x + rng * math.cos(brg),
                                          self.y + rng * math.sin(brg)))

    # ---------- logging / map ----------
    def log(self, msg):
        line = f"[{self.mission_time():6.1f}s] {msg}"
        self.events.append(line)
        print(line, flush=True)
        self._publish("log", line)

    def build_map(self):
        """Group drum sightings into drums; guess which red drum is the pinger."""
        clusters = []
        for label, x, y in self.drum_obs:
            for c in clusters:
                if c["label"] == label and math.hypot(c["x"] - x, c["y"] - y) < 1.0:
                    n = c["n"]
                    c["x"], c["y"], c["n"] = (c["x"] * n + x) / (n + 1), (c["y"] * n + y) / (n + 1), n + 1
                    break
            else:
                clusters.append({"label": label, "x": x, "y": y, "n": 1})
        drums = [c for c in clusters if c["n"] >= 3]
        reds = [c for c in drums if c["label"] == "drum_red"]
        if reds and self.pinger_obs:
            def err(c):
                return sum(abs(wrap180(math.degrees(math.atan2(c["y"] - py, c["x"] - px)) - b))
                           for px, py, b in self.pinger_obs) / len(self.pinger_obs)
            min(reds, key=err)["pinger"] = True
        for c in drums:
            c["x"], c["y"] = round(c["x"], 2), round(c["y"], 2)
        return drums

    def save_log(self):
        drums = self.build_map()
        for d in drums:
            self.log(f"MAP {d['label']}{' (PINGER)' if d.get('pinger') else ''}: "
                     f"x={d['x']:.1f} m, y={d['y']:.1f} m ({d['n']} sightings)")
        data = {"params": self.p, "events": self.events, "qr": self.qr, "drums": drums,
                "drops": self.drops, "path": self.path, "pinger_obs": self.pinger_obs[-300:]}
        try:
            os.makedirs(self.p["log_dir"], exist_ok=True)
            fn = os.path.join(self.p["log_dir"], time.strftime("mission_%Y%m%d_%H%M%S.json"))
            with open(fn, "w") as f:
                json.dump(data, f, indent=1)
            self.log_file = fn
            self.log(f"log saved: {fn}")
        except OSError as e:
            self.log(f"could not save log: {e}")
        return self.log_file


# =============================================================================
# 4. States. Each one: enter() sets the orders, tick() returns an outcome
#    ("done", "lost", ...) or None to keep going. If it runs past self.timeout,
#    on_timeout() picks the outcome (default "timeout").
# =============================================================================
class State:
    def __init__(self):
        self.timeout = None

    def enter(self, r):
        pass

    def tick(self, r, t):
        return None

    def on_timeout(self, r):
        return "timeout"


class WaitStart(State):
    """Thrusters off until the start switch (or start_delay_s)."""

    def enter(self, r):
        r.enable(False)
        r.stop()
        self.t_msg = -10.0

    def tick(self, r, t):
        if r.depth is None or r.yaw is None:
            if t - self.t_msg > 5.0:
                r.log("waiting for /depth and /yaw ...")
                self.t_msg = t
            return None
        delay = r.p["start_delay_s"]
        if r.start or (delay > 0 and t >= delay):
            r.home, r.t0, r.x, r.y = r.yaw, r.now(), 0.0, 0.0
            r.set_heading(r.home)
            r.enable(True)
            r.log(f"START - home heading {r.home:.1f} deg (robot must point at the gate)")
            return "done"
        return None


class Dive(State):
    def enter(self, r):
        self.timeout = r.p["dive_timeout_s"]
        r.stop()
        r.set_heading(r.home)
        r.set_depth(r.p["cruise_depth"])
        self.ok = Confirm(2 * r.p["tick_hz"])

    def tick(self, r, t):
        return "done" if self.ok.update(r.at_depth()) else None


class Hold(State):
    """PoC stability demo: hold depth and heading, log the worst error."""

    def __init__(self, secs_key):
        super().__init__()
        self.secs_key = secs_key

    def enter(self, r):
        r.stop()
        self.dz = self.dpsi = 0.0

    def tick(self, r, t):
        if t > 3.0:
            self.dz = max(self.dz, abs(r.depth - r.cmd["depth"]))
            self.dpsi = max(self.dpsi, abs(r.heading_error()))
        if t >= r.p[self.secs_key]:
            r.log(f"hold done: worst depth error {self.dz:.2f} m, heading error {self.dpsi:.1f} deg")
            return "done"
        return None


class GateSearch(State):
    """Creep towards where the gate should be; swing the nose if not seen."""

    def __init__(self, offset):
        super().__init__()
        self.offset = offset

    def enter(self, r):
        self.timeout = r.p["gate_search_s"]
        self.h0 = r.rel(self.offset)
        r.set_depth(r.p["cruise_depth"])
        r.set_heading(self.h0)
        r.strafe(0.0)
        r.forward(r.p["slow"])
        self.seen = Confirm(r.p["confirm_ticks"])

    def tick(self, r, t):
        if self.seen.update(r.see("gate", "front") is not None):
            return "done"
        if t > 8.0:
            r.set_heading(self.h0 + r.p["sweep_deg"] * math.sin(2 * math.pi * (t - 8.0) / 12.0))
        return None


class GateApproach(State):
    """Steer the gate to the image centre and close in until it is big."""

    def enter(self, r):
        self.timeout = r.p["gate_approach_s"]
        r.strafe(0.0)
        r.forward(r.p["slow"])
        self.t_seen, self.last_w = 0.0, 0.0

    def tick(self, r, t):
        p = r.p
        g = r.see("gate", "front")
        if g:
            self.t_seen, self.last_w = t, g.w
            r.set_heading(r.yaw + p["servo_gain"] * r.bearing_of(g))
            dz = clamp(r.cmd["depth"] + 0.02 * g.cy, p["cruise_depth"] - 0.3, p["cruise_depth"] + 0.3)
            r.set_depth(dz)
            speed = p["cruise"] if g.w < 0.35 else p["slow"]     # hurry while far away
            r.forward(speed if abs(r.bearing_of(g)) < 15 else 0.0)
            if g.w >= p["gate_close_w"]:
                r.locked_heading = r.cmd["yaw"]
                r.log(f"gate centred and close (w={g.w:.2f}) - locking heading {r.locked_heading:.0f}")
                return "done"
        elif t - self.t_seen > 2.0:
            if self.last_w > 0.5 * p["gate_close_w"]:
                r.locked_heading = r.cmd["yaw"]
                r.log("gate left the image while close - passing on locked heading")
                return "done"
            return "lost"
        return None


class Straight(State):
    """Hold a heading and drive for a fixed time. offset=None -> locked heading."""

    def __init__(self, offset, secs_key, effort_key="cruise", depth_key="cruise_depth"):
        super().__init__()
        self.offset, self.secs_key = offset, secs_key
        self.effort_key, self.depth_key = effort_key, depth_key

    def enter(self, r):
        if self.offset is None:
            h = r.locked_heading if r.locked_heading is not None else r.yaw
        else:
            h = r.rel(self.offset)
        r.locked_heading = None
        r.set_heading(h)
        r.set_depth(r.p[self.depth_key])
        r.strafe(0.0)
        r.forward(r.p[self.effort_key])

    def tick(self, r, t):
        if t >= r.p[self.secs_key]:
            r.stop()
            return "done"
        return None


class Turn(State):
    """Turn in place to start-heading + offset. The target is swung gradually so a
    180 deg turn always goes the chosen way (uturn_dir)."""

    def __init__(self, offset, depth_key="cruise_depth"):
        super().__init__()
        self.offset, self.depth_key = offset, depth_key

    def enter(self, r):
        self.timeout = r.p["turn_timeout_s"]
        r.stop()
        r.set_depth(r.p[self.depth_key])
        self.target = r.rel(self.offset)
        self.start = r.yaw
        self.diff = wrap180(self.target - self.start)
        if abs(self.diff) > 170.0:
            self.diff = abs(self.diff) * (1 if r.p["uturn_dir"] >= 0 else -1)
        self.ok = Confirm(r.p["tick_hz"])

    def tick(self, r, t):
        frac = min(1.0, t * r.p["turn_rate_dps"] / max(abs(self.diff), 1e-6))
        r.set_heading(self.start + self.diff * frac)
        if frac >= 1.0 and self.ok.update(r.at_heading(self.target)):
            return "done"
        return None


class QRSweep(State):
    """Zig-zag (forward leg, side step, back leg, side step) at constant heading,
    so the down camera passes over the QR objects, then come back to where the
    sweep started (dead reckoning) so the gate is in front of us again.
    QR reading itself runs all mission long in the vision node; this just gives
    it more floor to look at."""

    def enter(self, r):
        self.timeout = r.p["qr_sweep_s"] + 30.0        # sweep + time to come back
        self.h = r.cmd["yaw"]
        self.x0, self.y0 = r.x, r.y
        self.returning = False
        r.set_depth(r.p["cruise_depth"])
        r.set_heading(self.h)
        r.log(f"QR sweep start ({len(r.qr)} codes so far)")

    def tick(self, r, t):
        p = r.p
        if not self.returning and (len(r.qr) >= p["qr_target"] or t >= p["qr_sweep_s"]):
            self.returning = True
            r.log(f"QR sweep over: {len(r.qr)} codes - going back to the sweep start")
        if self.returning:
            return "done" if self._go_back(r) else None
        leg, step, e = p["qr_leg_s"], p["qr_step_s"], p["slow"]
        side = e if p["qr_side"] >= 0 else -e
        ph = t % (2 * (leg + step))
        if ph < leg:
            r.forward(e), r.strafe(0.0)
        elif ph < leg + step:
            r.forward(0.0), r.strafe(side)
        elif ph < 2 * leg + step:
            r.forward(-e), r.strafe(0.0)
        else:
            r.forward(0.0), r.strafe(side)
        return None

    def _go_back(self, r):
        """Drive (surge + sway, heading held) to the point where the sweep began."""
        dx, dy = self.x0 - r.x, self.y0 - r.y
        if math.hypot(dx, dy) < 0.15:
            r.stop()
            return True
        psi = math.radians(wrap180(r.yaw - r.home))
        fwd = dx * math.cos(psi) + dy * math.sin(psi)
        side = -dx * math.sin(psi) + dy * math.cos(psi)
        lim = r.p["slow"]
        r.forward(clamp(fwd * 1.5, -lim, lim))
        r.strafe(clamp(side * 1.5, -lim, lim))
        return False

    def on_timeout(self, r):
        r.stop()
        return "done"


TARGET_ZONE = ("green_mat", "drum_blue", "drum_red")


class Transit(State):
    """Head for the far half of the pool above drum height until the zone is seen."""

    def __init__(self, offset):
        super().__init__()
        self.offset = offset

    def enter(self, r):
        self.timeout = r.p["transit_s"]
        r.set_heading(r.rel(self.offset))
        r.set_depth(r.p["transit_depth"])
        r.strafe(0.0)
        r.forward(r.p["cruise"])
        self.seen = Confirm(r.p["confirm_ticks"])

    def tick(self, r, t):
        d = r.see(TARGET_ZONE)
        if self.seen.update(d is not None):
            r.stop()
            r.log(f"target zone in sight: {d}")
            return "done"
        return None


class SpinScan(State):
    """Turn a full circle looking for labels; if creep, then move on and repeat."""

    def __init__(self, labels, timeout_key, creep=True, offset=0):
        super().__init__()
        self.labels, self.timeout_key, self.creep, self.offset = labels, timeout_key, creep, offset

    def enter(self, r):
        self.timeout = r.p[self.timeout_key]
        r.stop()
        r.set_depth(r.p["transit_depth"])
        self.h0 = r.yaw
        self.seen = Confirm(r.p["confirm_ticks"])

    def tick(self, r, t):
        d = r.see(self.labels)
        if self.seen.update(d is not None):
            r.stop()
            if d.cam == "front":
                r.set_heading(r.yaw + r.bearing_of(d))
            r.log(f"found {d}")
            return "done"
        cyc = t % 16.0
        if cyc < 12.0 or not self.creep:
            r.forward(0.0)
            r.set_heading(self.h0 + 30.0 * (t % 12.0))
        else:
            r.set_heading(r.rel(self.offset))
            r.forward(r.p["slow"])
        return None


class DrumScan(State):
    """At the mat: rise above the drums, swing left/right to find the blue drum.
    The pinger is listened to the whole time (Robot.on_pinger)."""

    def enter(self, r):
        self.timeout = r.p["drum_scan_s"]
        r.stop()
        r.set_depth(r.p["scan_depth"])
        self.h0 = r.cmd["yaw"]
        self.blue = Confirm(r.p["confirm_ticks"])
        self.saw_red = False
        r.log("at the zone: rising to scan depth, looking for BLUE, listening for the pinger")

    def tick(self, r, t):
        if not r.at_depth() and t < 10.0:
            return None                      # get above the drums before swinging
        if r.see("drum_red"):
            self.saw_red = True
        b = r.see("drum_blue")
        if self.blue.update(b is not None):
            if b.cam == "front":
                r.set_heading(r.yaw + r.bearing_of(b))
            pb = r.pinger_bearing(10.0)
            r.log("BLUE drum identified" + (f"; pinger heard at {pb:+.0f} deg" if pb is not None else ""))
            return "blue"
        r.set_heading(self.h0 + r.p["scan_sweep_deg"] * math.sin(2 * math.pi * t / 16.0))
        return None

    def on_timeout(self, r):
        if r.pinger_bearing(10.0) is not None:
            r.log("no blue drum - going for the PINGER drum")
            return "pinger"
        if self.saw_red:
            r.log("no blue drum, no pinger - going for a red drum")
            return "red"
        r.log("no drums found")
        return "none"


class DrumApproach(State):
    """Front camera brings us close, then the down camera centres us over the drum top."""

    def __init__(self, target):                 # "blue" | "red" | "pinger"
        super().__init__()
        self.target = target
        self.label = "drum_blue" if target == "blue" else "drum_red"

    def enter(self, r):
        self.timeout = r.p["drum_approach_s"]
        r.set_depth(r.p["scan_depth"])
        r.strafe(0.0)
        self.phase, self.t_seen, self.t_over = "front", 0.0, 0.0
        self.creep_s = 3.0
        self.centred = Confirm(2 * r.p["tick_hz"])
        r.log(f"approach {self.target.upper()} drum")

    def _pick(self, r):
        dets = r.see_all(self.label, "front")
        if not dets:
            return None
        if self.target == "pinger":
            b = r.pinger_bearing()
            if b is not None:
                return min(dets, key=lambda d: abs(r.bearing_of(d) - b))
        return dets[0]                           # biggest = nearest

    def tick(self, r, t):
        p = r.p
        if self.phase == "front":
            if p["has_down_cam"] and r.see(self.label, "down"):
                self.phase, self.t_over = "over", t
                return None
            d = self._pick(r)
            if d:
                self.t_seen = t
                r.set_heading(r.yaw + p["servo_gain"] * r.bearing_of(d))
                speed = p["cruise"] if d.h < 0.3 else p["slow"]
                r.forward(speed if abs(r.bearing_of(d)) < 15 else 0.0)
                if d.h >= p["drum_close_h"]:
                    self.phase, self.t_over = "over", t
                    # range from the drum's apparent height -> how long to creep (no down cam)
                    rng = DRUM_HEIGHT_M / (2.0 * math.tan(math.radians(min(d.h, 0.95) * p["vfov_deg"]) / 2.0))
                    self.creep_s = (rng + p["dropper_offset_m"]) / (p["slow"] * p["speed_fwd_mps"])
            elif self.target == "pinger" and r.pinger_bearing() is not None:
                self.t_seen = t
                r.set_heading(r.yaw + r.pinger_bearing())
                r.forward(p["slow"])
            elif t - self.t_seen > 3.0:
                r.stop()
                return "lost"
            return None

        # phase "over": creep until the down camera sees the drum top, then centre on it
        if not p["has_down_cam"]:
            r.forward(p["slow"])
            if t - self.t_over >= self.creep_s:
                r.stop()
                return "done"
            return None
        d = r.see(self.label, "down")
        if d is None:
            r.strafe(0.0)
            r.forward(p["slow"])
            if t - self.t_over > p["over_search_s"]:
                r.stop()
                return "lost"
            return None
        self.t_over = t
        g, lim = p["center_gain"], p["slow"]
        r.forward(clamp(-g * d.cy, -lim, lim))    # image top = nose, so -cy = ahead
        r.strafe(clamp(g * d.cx, -lim, lim))
        ok = abs(d.cx) < p["drum_center_tol"] and abs(d.cy) < p["drum_center_tol"]
        if self.centred.update(ok):
            r.stop()
            r.log(f"centred over {self.target} drum")
            return "done"
        return None


class Drop(State):
    def enter(self, r):
        r.stop()
        r.drop()

    def tick(self, r, t):
        if t >= r.p["drop_wait_s"]:
            return "more" if r.balls_used < r.p["balls"] else "done"
        return None


class Surface(State):
    def enter(self, r):
        self.timeout = 30.0
        r.stop()
        r.set_depth(0.0)
        if not r.sensors_ok():
            r.enable(False)                  # no sensors: thrusters off, float up
        self.up = Confirm(r.p["tick_hz"])

    def tick(self, r, t):
        if self.up.update(r.depth is not None and r.depth < 0.15):
            r.enable(False)
            return "done"
        return None

    def on_timeout(self, r):
        r.enable(False)
        return "done"


class Done(State):
    def enter(self, r):
        r.enable(False)
        r.stop()
        r.log(f"MISSION COMPLETE - {len(r.qr)} QR codes, {len(r.drops)} drops")
        r.save_log()


# =============================================================================
# 5. The engine: runs the current state, applies the global failsafes,
#    follows the transition table.
# =============================================================================
class Mission:
    def __init__(self, robot, states, first, force_return_to, return_chain):
        self.r, self.states = robot, states
        self.force_return_to, self.return_chain = force_return_to, set(return_chain)
        self.visits, self.finished, self.name = {}, False, None
        self.goto(first, "init")

    def goto(self, name, why):
        r = self.r
        if name not in self.states:
            r.log(f"unknown state {name!r} - surfacing")
            name = "SURFACE"
        self.visits[name] = self.visits.get(name, 0) + 1
        self.force_timeout = (self.visits[name] > r.p["max_visits"]
                              and name not in ("SURFACE", "DONE"))
        r.log(f"{self.name} --{why}--> {name}"
              + ("  (entered too often: skipping it)" if self.force_timeout else ""))
        self.name, self.state, self.t_enter = name, self.states[name][0], r.now()
        r._publish("state", name)
        self.state.timeout = None
        self.state.enter(r)
        if name == "DONE":
            self.finished = True

    def tick(self):
        self.r.update()
        if not self.finished:
            self._step()
        self.r.flush()

    def _step(self):
        r, name = self.r, self.name
        if r.t0 is not None and name not in ("SURFACE", "DONE"):
            mt = r.mission_time()
            if r.leak:
                return self.goto("SURFACE", "LEAK")
            if not r.sensors_ok():
                return self.goto("SURFACE", "SENSOR TIMEOUT")
            if mt > r.p["t_force_surface"]:
                return self.goto("SURFACE", "TIME UP")
            if mt > r.p["t_force_return"] and name not in self.return_chain:
                return self.goto(self.force_return_to, "TIME - go home")
        t = r.now() - self.t_enter
        out = None if self.force_timeout else self.state.tick(r, t)
        if out is None and (self.force_timeout or
                            (self.state.timeout is not None and t > self.state.timeout)):
            out = self.state.on_timeout(r)
        if out:
            nxt = self.states[name][1].get(out)
            if nxt is None:
                r.log(f"{name} gave {out!r} but has no route for it - surfacing")
                nxt = "SURFACE"
            self.goto(nxt, out)


# =============================================================================
# 6. THE MISSIONS - these tables are the paper plan.
#    add(NAME, State, outcome="NEXT_STATE", ...)
# =============================================================================
def _builder():
    S = {}

    def add(name, state, **routes):
        S[name] = (state, routes)

    def gate(tag, offset, nxt):
        """Find gate -> centre and close in -> drive through. Blind pass if never seen."""
        add(f"{tag}_SEARCH", GateSearch(offset), done=f"{tag}_APPROACH", timeout=f"{tag}_BLIND")
        add(f"{tag}_APPROACH", GateApproach(), done=f"{tag}_PASS", lost=f"{tag}_SEARCH",
            timeout=f"{tag}_PASS")
        add(f"{tag}_PASS", Straight(None, "gate_pass_s"), done=nxt)
        add(f"{tag}_BLIND", Straight(offset, "gate_blind_s"), done=nxt)

    return S, add, gate


def build_finale(p):
    S, add, gate = _builder()
    add("WAIT_START", WaitStart(), done="DIVE")
    add("DIVE", Dive(), done="GATE1_SEARCH", timeout="SURFACE")
    # --- Task 1: qualification gate (offsets are relative to the start heading) ---
    if p["gate_mode"] == "full":
        gate("GATE1", 0, "UTURN1")                       # forward pass
        add("UTURN1", Turn(180), done="GATE2_SEARCH", timeout="GATE2_SEARCH")
        gate("GATE2", 180, "QR_SWEEP" if p["qr_sweep"] else "UTURN2")   # reverse pass
        add("QR_SWEEP", QRSweep(), done="UTURN2", timeout="UTURN2")     # task 2 (QR)
        add("UTURN2", Turn(0), done="GATE3_SEARCH", timeout="GATE3_SEARCH")
        gate("GATE3", 0, "TRANSIT")                      # through again towards the mat
    else:
        gate("GATE1", 0, "TRANSIT")
    # --- Task 2: go to the green mat ---
    add("TRANSIT", Transit(0), done="DRUM_SCAN", timeout="MAT_SEARCH")
    add("MAT_SEARCH", SpinScan(TARGET_ZONE, "mat_search_s"), done="DRUM_SCAN", timeout="RETURN_TURN")
    # --- Task 3 + 4: identify drums, drop the ball (blue 30 > pinger 20 > red 10) ---
    add("DRUM_SCAN", DrumScan(), blue="APPROACH_BLUE", pinger="APPROACH_PINGER",
        red="APPROACH_RED", none="RETURN_TURN")
    add("APPROACH_BLUE", DrumApproach("blue"), done="DROP_1", lost="DRUM_SCAN", timeout="APPROACH_RED")
    add("APPROACH_PINGER", DrumApproach("pinger"), done="DROP_1", lost="APPROACH_RED",
        timeout="APPROACH_RED")
    add("APPROACH_RED", DrumApproach("red"), done="DROP_1", lost="DRUM_SCAN", timeout="RETURN_TURN")
    add("DROP_1", Drop(), done="RETURN_TURN", more="APPROACH_PINGER_2")
    add("APPROACH_PINGER_2", DrumApproach("pinger"), done="DROP_2", lost="RETURN_TURN",
        timeout="RETURN_TURN")
    add("DROP_2", Drop(), done="RETURN_TURN", more="RETURN_TURN")
    # --- Task 6: return through the gate and surface in the start zone ---
    add("RETURN_TURN", Turn(180, "scan_depth"), done="RETURN_CLEAR", timeout="RETURN_CLEAR")
    add("RETURN_CLEAR", Straight(180, "clear_s", "slow", "scan_depth"), done="GATE4_SEARCH")
    gate("GATE4", 180, "HOME_STRAIGHT")
    add("HOME_STRAIGHT", Straight(180, "home_straight_s"), done="SURFACE")
    add("SURFACE", Surface(), done="DONE")
    add("DONE", Done())
    chain = {n for n in S if n.startswith(("RETURN", "GATE4", "HOME", "SURFACE", "DONE"))}
    return S, "WAIT_START", "RETURN_TURN", chain


def build_poc(p):
    """Stage 1 (Proof of Concept) tasks in one run."""
    S, add, gate = _builder()
    add("WAIT_START", WaitStart(), done="DIVE")
    add("DIVE", Dive(), done="HOLD", timeout="SURFACE")
    add("HOLD", Hold("poc_hold_s"), done="OUT")                        # task 5 stability
    add("OUT", Straight(0, "poc_leg_s"), done="TURN_BACK")              # task 1 navigation
    add("TURN_BACK", Turn(180), done="BACK", timeout="BACK")
    add("BACK", Straight(180, "poc_leg_s"), done="TURN_GATE")
    add("TURN_GATE", Turn(0), done="GATE1_SEARCH", timeout="GATE1_SEARCH")
    gate("GATE1", 0, "LOOK")                                            # task 2 gate once
    add("LOOK", SpinScan(("drum_blue", "drum_red", "qr_object"), "poc_look_s", creep=False),
        done="DROP", timeout="DROP")                                    # task 3 detection
    add("DROP", Drop(), done="SURFACE", more="SURFACE")                 # task 4 payload
    add("SURFACE", Surface(), done="DONE")
    add("DONE", Done())
    return S, "WAIT_START", "SURFACE", {"SURFACE", "DONE"}


BUILDERS = {"finale": build_finale, "poc": build_poc}


# =============================================================================
# 7. Bonus: 2D map picture from a mission log
# =============================================================================
def plot_map(fn):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    with open(fn) as f:
        data = json.load(f)
    fig, ax = plt.subplots(figsize=(9, 6))
    if data["path"]:
        ax.plot([q[1] for q in data["path"]], [-q[2] for q in data["path"]], "-",
                color="0.6", lw=1, label="robot path (dead reckoning)")
    ax.add_patch(plt.Rectangle((-0.7, -0.7), 1.4, 1.4, fill=False, ls="--", color="k"))
    ax.text(0, -1.0, "start", ha="center")
    for d in data["drums"]:
        col = "tab:blue" if d["label"] == "drum_blue" else "tab:red"
        ax.add_patch(plt.Circle((d["x"], -d["y"]), 0.3, color=col))
        if d.get("pinger"):
            ax.add_patch(plt.Circle((d["x"], -d["y"]), 0.5, fill=False, color="k", lw=2))
            ax.text(d["x"], -d["y"] + 0.6, "pinger", ha="center")
    for text, q in data["qr"].items():
        ax.plot(q["x"], -q["y"], "ks", ms=5)
        ax.text(q["x"] + 0.1, -q["y"] + 0.1, text, fontsize=7)
    for d in data["drops"]:
        ax.plot(d["x"], -d["y"], "gx", ms=10, mew=2)
    ax.set_aspect("equal")
    ax.set_xlabel("metres forward from start")
    ax.set_ylabel("metres to the left (+) / right (-)")
    ax.set_title("AUV mission map - drums, QR reads, drops")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left")
    out = os.path.splitext(fn)[0] + "_map.png"
    fig.savefig(out, dpi=120, bbox_inches="tight")
    return out


# =============================================================================
# 8. ROS 2 wrapper
# =============================================================================
def ros_main(argv):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, Int32, String

    rclpy.init(args=argv)
    node = Node("auv_mission")
    node.declare_parameter("mission", "finale")
    p = dict(P)
    for k, v in P.items():
        node.declare_parameter(k, v)
        p[k] = node.get_parameter(k).value
    mission_name = node.get_parameter("mission").value

    out = {"enable": (Bool, "/cmd/enable"), "depth": (Float32, "/cmd/depth"),
           "yaw": (Float32, "/cmd/yaw"), "surge": (Float32, "/cmd/surge"),
           "sway": (Float32, "/cmd/sway"), "drop": (Int32, "/cmd/drop"),
           "state": (String, "/mission/state"), "log": (String, "/mission/log")}
    conv = {Bool: bool, Float32: float, Int32: int, String: str}
    pubs = {k: node.create_publisher(t, topic, 10) for k, (t, topic) in out.items()}

    def publish(key, value):
        typ = out[key][0]
        msg = typ()
        msg.data = conv[typ](value)
        pubs[key].publish(msg)

    robot = Robot(p, publish, time.monotonic)
    node.create_subscription(Float32, "/depth", lambda m: robot.on_depth(m.data), 10)
    node.create_subscription(Float32, "/yaw", lambda m: robot.on_yaw(m.data), 10)
    node.create_subscription(String, "/vision/detections", lambda m: robot.on_detections(m.data), 10)
    node.create_subscription(String, "/vision/qr", lambda m: robot.on_qr(m.data), 10)
    node.create_subscription(Float32, "/acoustic/bearing", lambda m: robot.on_pinger(m.data), 10)
    node.create_subscription(Bool, "/leak", lambda m: robot.on_leak(m.data), 10)
    node.create_subscription(Bool, "/mission/start", lambda m: robot.on_start(m.data), 10)

    states, first, ret, chain = BUILDERS[mission_name](p)
    mission = Mission(robot, states, first, ret, chain)
    node.create_timer(1.0 / p["tick_hz"], mission.tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:                               # Ctrl-C: thrusters off
            robot.enable(False)
            robot.stop()
            robot.flush()
        except Exception:
            pass
        if not mission.finished:
            robot.save_log()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "--plot":
        print(plot_map(sys.argv[2]))
    else:
        ros_main(sys.argv)
