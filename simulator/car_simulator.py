#!/usr/bin/env python3
# car_simulator.py — virtual Human Following Robot speaking the real car's HTTP language for dashboard/follower testing.
"""
car_simulator.py - a fake Human Following Robot car for the laptop.

It speaks exactly the real car's language, so the dashboard and the
person-following script can be tested end-to-end while the physical
car is away being repaired:

  GET /            simulator page: top-down room view, drag the person,
                   switch motor pairing, watch every reaction
  GET /dashboard   the car's Mini Tesla Dashboard (same as on the car)
  GET /cmd?d=F&s=200   drive command (F B L R G H S, tests 1 and 2)
  GET /status      JSON: camera state, command, 4 sensor distances
  GET /stream      MJPEG video (synthetic camera view, or --webcam)

The virtual car copies the firmware's behaviour: same pairing logic
(front/rear = straight only, left/right = turn, diagonal = strafe),
same 15 cm front/back safety block, same 600 ms command watchdog.

Run:   py car_simulator.py            (then open http://127.0.0.1:8080)
       py car_simulator.py --webcam   (stream your webcam instead, so
                                       person_follow.py YOLO can see
                                       a real person; needs opencv)
No installs needed for the default mode (Python standard library).
"""

import argparse
import logging
import json
import math
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

# ---------------- virtual room (centimetres) ----------------
ROOM_W, ROOM_H = 600, 450
OBSTACLES = [  # x, y, w, h (cm), label
    (430, 60, 90, 60, "table"),
    (80, 320, 110, 55, "chair"),
]
FRONT_STOP_CM = 15
BACK_STOP_CM = 15
CMD_TIMEOUT = 0.6          # seconds, same watchdog as the firmware
MAX_SPEED_CMS = 55.0       # virtual top speed at PWM 255


class Car:
    def __init__(self):
        self.lock = threading.Lock()
        self.x, self.y = 150.0, 225.0
        self.heading = 0.0            # radians, 0 = facing +x (right)
        self.cmd = "S"
        self.speed = 0
        self.last_cmd = time.time()
        self.pairing = "DIAGONAL"   # proven real-car pairing (Ahmad manual test, 20 Dec 2026)
        self.person_x, self.person_y = 380.0, 225.0
        self.person2_x, self.person2_y = 480.0, 340.0
        self.two_person = False
        self.locked = 1          # which person follow mode tracks
        self.escaping = False    # reversing out from a blocked nose
        self.escape_until = 0.0  # timed escape (ray flickers at corners)
        self.avoid_side = None   # committed arc side around an obstacle
        self.escape_tries = 0    # failed escapes without progress
        self.best_dist = None    # closest person distance this episode
        self.blocked_wait = False  # stopped after 2 tries, waiting
        self.wait_person = None  # person position when we gave up
        self.wall_side = None    # 'L'/'R': obstacle kept on this side
        self.wall_until = 0.0
        self.last_side = 1       # sign of diff when person last in front
        self.walk2_target = (120.0, 110.0)
        self.blocked = False
        self.chan_a = self.chan_b = 0
        self.auto_walk = False
        self.follow = False       # built-in follow-the-person mode
        self.dash_follow = False  # dashboard Follow toggle (laptop brain)
        self.snapshots = False    # dashboard snapshot toggle (phone events)
        self.walk_target = (450.0, 120.0)
        self.events = []
        self.actions = []   # debug: last control hits
        self.trail = []

    def log(self, msg):
        # No consecutive duplicates of the same event type, ignoring
        # numbers (safety block distances change every tick).
        import re
        key = re.sub(r"[0-9]+", "#", msg)
        if self.events and re.sub(r"[0-9]+", "#",
                                   self.events[0][9:]) == key:
            return
        stamp = time.strftime("%H:%M:%S")
        self.events = ([f"{stamp} {msg}"] + self.events)[:30]

    # --- firmware applyDrive(), translated 1:1 ---
    def channels(self):
        s, c = self.speed, self.cmd
        if c == "1":
            return s, 0
        if c == "2":
            return 0, s
        if self.pairing == "FRONT_REAR":
            table = {"F": (s, s), "G": (s, s), "H": (s, s), "B": (-s, -s),
                     "Q": (-s, -s), "E": (-s, -s)}
        elif self.pairing == "DIAGONAL":
            # Proven real-car map (pattern test 24 Dec 2026):
            # F=A+,B- B=A-,B+ L=A-,B- R=A+,B+
            table = {"F": (s, -s), "B": (-s, s), "L": (-s, -s),
                     "R": (s, s), "G": (0, -s),
                     "H": (s, 0), "Q": (-s, 0),
                     "E": (0, s)}
        else:  # LEFT_RIGHT tank steering; G/H forward arcs, Q/E reverse arcs
            table = {"F": (s, s), "B": (-s, -s), "L": (-s, s),
                     "R": (s, -s), "G": (s // 2, s), "H": (s, s // 2),
                     "Q": (-(s // 2), -s), "E": (-s, -(s // 2))}
        return table.get(c, (0, 0))

    def ray(self, angle):
        """Distance in cm from car centre along angle to wall/obstacle/person."""
        dx, dy = math.cos(angle), math.sin(angle)
        best = 999.0
        # room walls
        if dx > 1e-6:
            best = min(best, (ROOM_W - self.x) / dx)
        if dx < -1e-6:
            best = min(best, -self.x / dx)
        if dy > 1e-6:
            best = min(best, (ROOM_H - self.y) / dy)
        if dy < -1e-6:
            best = min(best, -self.y / dy)
        # obstacles (slab test)
        for ox, oy, ow, oh, _label in OBSTACLES:
            tmin, tmax = 0.0, best
            ok = True
            for p, d, lo, hi in ((self.x, dx, ox, ox + ow),
                                 (self.y, dy, oy, oy + oh)):
                if abs(d) < 1e-9:
                    if p < lo or p > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - p) / d, (hi - p) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin, tmax = max(tmin, t1), min(tmax, t2)
                    if tmin > tmax:
                        ok = False
                        break
            if ok and 0 < tmin < best:
                best = tmin
        # people as 30 cm circles (both, when 2-person mode is on:
        # sensors report whichever body is nearest, like real sonar)
        people = [(self.person_x, self.person_y)]
        if self.two_person:
            people.append((self.person2_x, self.person2_y))
        for person_x, person_y in people:
            px, py = person_x - self.x, person_y - self.y
            proj = px * dx + py * dy
            if proj > 0:
                perp2 = px * px + py * py - proj * proj
                if perp2 < 15 * 15:
                    best = min(best, proj - math.sqrt(15 * 15 - perp2))
        return int(best) if best < 400 else 999

    def distances(self):
        h = self.heading
        return (self.ray(h), self.ray(h + math.pi),
                self.ray(h - math.pi / 2), self.ray(h + math.pi / 2))

    def follow_command(self):
        """Built-in follow mode: same decision shape as the laptop
        script (turn at edge, arc when off-centre, stop at following
        distance), computed from true person position. Pairing still
        limits physics: FRONT_REAR cannot turn, DIAGONAL strafes."""
        dist_f, _b, dist_l, dist_r = self.distances()
        if self.blocked_wait:
            # Stopped after 2 failed tries. Resume only when the way
            # ahead is genuinely clear (person moved / obstacle gone).
            person_moved = (self.wait_person is not None and math.hypot(
                self.person_x - self.wait_person[0],
                self.person_y - self.wait_person[1]) > 60)
            if dist_f > 110 or person_moved:
                self.blocked_wait = False
                self.escape_tries = 0
                self.best_dist = None
                self.log("path clear, resuming follow")
            else:
                return "S", 0
        if dist_f < 18 and not self.escaping:
            # Count tries: an escape that does not get us closer to
            # the person than before is a failed try. Two in a row
            # without progress -> stop instead of looping forever.
            person_d = math.hypot(self.person_x - self.x,
                                  self.person_y - self.y)
            if self.best_dist is None or person_d < self.best_dist - 30:
                self.best_dist = person_d
                self.escape_tries = 1
            else:
                self.escape_tries += 1
            if self.escape_tries > 2:
                self.blocked_wait = True
                self.wait_person = (self.person_x, self.person_y)
                self.log("blocked: 2 escape tries without progress, "
                         "stopping and waiting")
                return "S", 0
            self.escaping = True
            self.escape_until = time.time() + 1.2
        if self.escaping and time.time() > self.escape_until:
            self.escaping = False
            # Bug algorithm: follow the obstacle edge instead of
            # charging at the person through it again.
            # obstacle side, but travel direction must head toward
            # the person, not the long way around the room
            to_person = math.atan2(self.person_y - self.y,
                                   self.person_x - self.x)
            rel = (to_person - self.heading + math.pi) % (2 * math.pi) - math.pi
            self.wall_side = "R" if rel > 0 else "L"
            self.wall_until = time.time() + 12
            self.log(f"wall-following obstacle on {self.wall_side} side")
        if self.escaping:
            # Nose against something (table/wall/person): reverse out
            # automatically instead of sitting in safety block. Arc
            # so the nose swings toward the freer side.
            if dist_l > dist_r + 15:
                return "E", 200
            if dist_r > dist_l + 15:
                return "Q", 200
            return "B", 200
        if self.wall_side:
            tx0, ty0 = self.person_x, self.person_y
            # exit when segment to person is clear of obstacles
            clear = dist_f > 70
            for ox, oy, ow, oh, _l in OBSTACLES:
                for i in range(25):
                    px = self.x + (tx0 - self.x) * i / 24
                    py = self.y + (ty0 - self.y) * i / 24
                    if ox - 25 < px < ox + ow + 25 and oy - 25 < py < oy + oh + 25:
                        clear = False
            if clear or time.time() > self.wall_until:
                self.wall_side = None
                # do NOT reset escape tries here: only real progress
                # toward the person resets them, else wall-follow ->
                # charge -> escape loops forever around one obstacle
                self.log("wall-follow done, resuming follow")
            else:
                side_d = dist_l if self.wall_side == "L" else dist_r
                # keep obstacle ~45 cm on the chosen side; if front
                # blocks, turn away from the obstacle side
                if dist_f < 35:
                    return ("R" if self.wall_side == "L" else "L"), 200
                if side_d > 70:      # drifting away: arc toward it
                    return ("G" if self.wall_side == "L" else "H"), 185
                if side_d < 28:      # too close: arc away
                    return ("H" if self.wall_side == "L" else "G"), 185
                return "F", 185
        tx, ty = ((self.person2_x, self.person2_y)
                  if self.two_person and self.locked == 2
                  else (self.person_x, self.person_y))
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        diff = math.atan2(dy, dx) - self.heading
        while diff > math.pi:
            diff -= 2 * math.pi
        while diff < -math.pi:
            diff += 2 * math.pi
        if abs(diff) < 2.6:
            self.last_side = 1 if diff >= 0 else -1
        elif abs(diff) > 2.9:
            # Person directly behind: angle wraps at +/-pi and the
            # turn direction flips on centimetres. Use the side the
            # person was last seen leaving the frame instead.
            return ("R" if self.last_side > 0 else "L"), 215
        if dist < 55:
            # Near zone: never stop-then-turn. Off-centre -> reverse
            # arc to fix position while backing to distance. Nose
            # rotation in reverse is opposite the travel arc:
            # person-left (diff<0) needs E, person-right needs Q.
            if diff < -0.18:
                return "E", 185
            if diff > 0.18:
                return "Q", 185
            return ("B", 185) if dist < 38 else ("S", 0)
        # Obstacle between car and person: arc around the freer side,
        # committed to that side until clear (re-choosing flips G/H).
        if dist_f < 90 and dist_f < dist - 25 and abs(diff) < 0.65:
            if self.avoid_side is None:
                self.avoid_side = "G" if dist_l >= dist_r else "H"
            return self.avoid_side, 185
        if dist_f > 110:
            self.avoid_side = None
        speed = 255 if dist > 160 else 185
        if abs(diff) > 0.65:
            return ("L" if diff < 0 else "R"), 215
        if diff < -0.18:
            return "G", speed
        if diff > 0.18:
            return "H", speed
        return "F", speed

    def person_blocked(self, x, y):
        """Person is a 16 cm radius circle; walls and obstacles block."""
        if x < 18 or x > ROOM_W - 18 or y < 18 or y > ROOM_H - 18:
            return True
        for ox, oy, ow, oh, _label in OBSTACLES:
            cx = max(ox, min(x, ox + ow))
            cy = max(oy, min(y, oy + oh))
            if math.hypot(x - cx, y - cy) < 18:
                return True
        # the car itself: 68x40 body + person radius, keep 50 cm centres
        if math.hypot(x - self.x, y - self.y) < 50:
            return True
        return False

    def person2_blocked(self, x, y):
        if self.person_blocked(x, y):
            return True
        return math.hypot(x - self.person_x, y - self.person_y) < 36

    def move_person2(self, x, y):
        if not self.person2_blocked(x, y):
            self.person2_x, self.person2_y = x, y
        elif not self.person2_blocked(x, self.person2_y):
            self.person2_x = x
        elif not self.person2_blocked(self.person2_x, y):
            self.person2_y = y

    def move_person(self, x, y):
        """Move with sliding: try full move, then x-only, then y-only."""
        if self.two_person and math.hypot(
                x - self.person2_x, y - self.person2_y) < 36:
            return
        if not self.person_blocked(x, y):
            self.person_x, self.person_y = x, y
        elif not self.person_blocked(x, self.person_y):
            self.person_x = x
        elif not self.person_blocked(self.person_x, y):
            self.person_y = y

    def step(self, dt):
        with self.lock:
            if self.follow:
                self.cmd, self.speed = self.follow_command()
                self.last_cmd = time.time()
            if time.time() - self.last_cmd > CMD_TIMEOUT and self.cmd != "S":
                self.cmd, self.speed = "S", 0     # watchdog stop
                self.log("watchdog stop (no command for 600 ms)")
            a, b = self.channels()
            dist_f, dist_b, _, _ = self.distances()
            self.blocked = False
            was_blocked = self.blocked
            if self.cmd in "FGH" and dist_f < FRONT_STOP_CM:
                a = b = 0
                self.blocked = True
            if self.cmd in "BQE" and dist_b < BACK_STOP_CM:
                a = b = 0
                self.blocked = True
            if self.blocked and not was_blocked:
                self.log(f"safety block (F={dist_f} B={dist_b} cm)")
            self.chan_a, self.chan_b = a, b
            va = a / 255.0 * MAX_SPEED_CMS
            vb = b / 255.0 * MAX_SPEED_CMS
            if self.pairing == "DIAGONAL":
                # Mecanum motion from the command vector: forward/back
                # along heading, strafe perpendicular, heading fixed.
                vec = {"F": (1, 0), "B": (-1, 0), "L": (0, -1),
                       "R": (0, 1), "G": (1, -0.5), "H": (1, 0.5),
                       "Q": (-1, -0.5), "E": (-1, 0.5)}
                fx, fy = vec.get(self.cmd, (0, 0))
                if a == 0 and b == 0:
                    fx = fy = 0
                spd = self.speed / 255.0 * MAX_SPEED_CMS
                self.x += (math.cos(self.heading) * fx
                           - math.sin(self.heading) * fy) * spd * dt
                self.y += (math.sin(self.heading) * fx
                           + math.cos(self.heading) * fy) * spd * dt
            else:
                v = (va + vb) / 2.0
                # Canvas y grows downward, so heading increase = clockwise
                # on screen. A left turn (A reverse, B forward) must
                # DECREASE heading; (va - vb) gives that sign.
                turn = (va - vb) / 60.0 if self.pairing == "LEFT_RIGHT" else 0.0
                self.heading += turn * dt
                self.x += math.cos(self.heading) * v * dt
                self.y += math.sin(self.heading) * v * dt
            self.x = min(max(self.x, 20), ROOM_W - 20)
            self.y = min(max(self.y, 20), ROOM_H - 20)
            if not self.trail or math.hypot(self.x - self.trail[-1][0],
                                            self.y - self.trail[-1][1]) > 8:
                self.trail = (self.trail + [[round(self.x), round(self.y)]])[-120:]
            if self.auto_walk:
                tx, ty = self.walk_target
                dx, dy = tx - self.person_x, ty - self.person_y
                d = math.hypot(dx, dy)
                if d < 12 or self.person_blocked(tx, ty):
                    import random
                    for _ in range(20):
                        cand = (random.uniform(60, ROOM_W - 60),
                                random.uniform(60, ROOM_H - 60))
                        if not self.person_blocked(*cand):
                            self.walk_target = cand
                            break
                else:
                    step = 38 * dt     # person walks ~38 cm/s
                    ux, uy = dx / d, dy / d
                    nx, ny = (self.person_x + ux * step,
                              self.person_y + uy * step)
                    if not self.person_blocked(nx, ny):
                        self.person_x, self.person_y = nx, ny
                    else:
                        # detour: sidestep perpendicular to travel
                        for sx, sy in ((-uy, ux), (uy, -ux)):
                            px = self.person_x + sx * step
                            py = self.person_y + sy * step
                            if not self.person_blocked(px, py):
                                self.person_x, self.person_y = px, py
                                break
                        else:
                            self.walk_target = (self.person_x,
                                                self.person_y)
            if self.auto_walk and self.two_person:
                tx, ty = self.walk2_target
                dx, dy = tx - self.person2_x, ty - self.person2_y
                d = math.hypot(dx, dy)
                if d < 12 or self.person2_blocked(tx, ty):
                    import random
                    for _ in range(20):
                        cand = (random.uniform(60, ROOM_W - 60),
                                random.uniform(60, ROOM_H - 60))
                        if not self.person2_blocked(*cand):
                            self.walk2_target = cand
                            break
                else:
                    step = 34 * dt
                    self.move_person2(self.person2_x + dx / d * step,
                                      self.person2_y + dy / d * step)


VERSION = "v39"
logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s | %(levelname)-5s | %(name)s | %(message)s",
                    datefmt="%H:%M:%S")
log = logging.getLogger("simulator")
CAR = Car()
USE_WEBCAM = False


def physics_loop():
    last = time.time()
    while True:
        now = time.time()
        CAR.step(min(now - last, 0.1))
        last = now
        time.sleep(0.05)


# ---------------- synthetic camera frame (pure-python PNG) ----------------
def png_bytes(w, h, rows):
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + bytes(row) for row in rows)
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 1))
            + chunk(b"IEND", b""))


def camera_frame():
    """Simple first-person view: floor, horizon, person block by bearing."""
    w, h = 320, 240
    with CAR.lock:
        people = [(CAR.person_x, CAR.person_y, CAR.locked == 1)]
        if CAR.two_person:
            people.append((CAR.person2_x, CAR.person2_y,
                           CAR.locked == 2))
        car_x, car_y, heading, blocked = (CAR.x, CAR.y, CAR.heading,
                                          CAR.blocked)
    fov = math.radians(60)
    figures = []
    for person_x, person_y, is_locked in people:
        px, py = person_x - car_x, person_y - car_y
        dist = max(math.hypot(px, py), 1.0)
        bearing = ((math.atan2(py, px) - heading + math.pi)
                   % (2 * math.pi) - math.pi)
        if abs(bearing) >= fov:
            continue
        person_h = min(int(9000 / dist), h)
        figures.append((dist, int(w / 2 + (bearing / fov) * w),
                        max(int(person_h * 0.35), 4), h - person_h,
                        is_locked))
    figures.sort(reverse=True)   # far first, near paints over
    rows = []
    for y in range(h):
        base = (135, 180, 220) if y < h // 2 else (90, 90, 95)
        row = bytearray(base * w)
        for _dist, cx, person_w, top, is_locked in figures:
            if top <= y < h:
                x0 = max(cx - person_w // 2, 0)
                x1 = min(cx + person_w // 2, w)
                if blocked and is_locked:
                    colour = (200, 40, 40)
                elif is_locked:
                    colour = (230, 170, 30)    # locked: amber
                else:
                    colour = (34, 211, 238)    # other person: cyan
                for x in range(x0, x1):
                    row[x * 3:x * 3 + 3] = bytes(colour)
        rows.append(row)
    return png_bytes(w, h, rows)


def synthetic_frames():
    # JPEG when OpenCV is available (MJPEG readers reject PNG parts),
    # PNG otherwise (browsers accept either)
    try:
        import cv2
        import numpy as np
    except ImportError:
        cv2 = None
    while True:
        if cv2 is not None:
            png = np.frombuffer(camera_frame(), dtype=np.uint8)
            img = cv2.imdecode(png, cv2.IMREAD_COLOR)
            ok, jpg = cv2.imencode(".jpg", img)
            if ok:
                yield jpg.tobytes(), "image/jpeg"
            else:
                yield camera_frame(), "image/png"
        else:
            yield camera_frame(), "image/png"
        time.sleep(0.1)


class SharedWebcam:
    """ONE VideoCapture shared by every stream client. Windows
    webcams serve a single opener; dashboard + follow script +
    room page each opening their own capture starved each other."""

    def __init__(self):
        import threading
        self.lock = threading.Lock()
        self.frame = None
        self.dead = False
        self.started = False

    def _run(self):
        import os
        os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
        import cv2
        cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap = cv2.VideoCapture(0)  # fall back to default backend
        fails = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                fails += 1
                if fails > 50:
                    self.dead = True
                    log.error("webcam not delivering frames - "
                              "synthetic camera fallback")
                    cap.release()
                    return
                time.sleep(0.1)
                continue
            fails = 0
            ok, jpg = cv2.imencode(".jpg", frame)
            if ok:
                with self.lock:
                    self.frame = jpg.tobytes()

    def frames(self):
        import threading
        if not self.started:
            self.started = True
            threading.Thread(target=self._run, daemon=True).start()
        while not self.dead:
            with self.lock:
                data = self.frame
            if data:
                yield data, "image/jpeg"
            time.sleep(0.05)
        yield from synthetic_frames()


WEBCAM = SharedWebcam()


def webcam_frames():
    yield from WEBCAM.frames()


# ---------------- pages ----------------
SIM_PAGE = """<!DOCTYPE html><html><head><meta charset='utf-8'>
<title>Human Following Robot - Simulator</title>
<style>
/* ---- Design tokens: Option C blueprint. One palette, semantic
   names; every surface below consumes tokens, never raw colours.
   The car dashboard and laptop overlay will reuse these names. ---- */
:root{
  --bg:#0a2a52; --surface:#0d3464; --surface-2:#0a2a52;
  --border:#2a5b96; --border-strong:#4a86c4;
  --text:#eaf4ff; --text-muted:#9fc3ea;
  --accent:#ffd166; --on-accent:#3a2a00;
  --ok:#4ade80; --warn:#ffd166; --danger:#ff7b72; --info:#7fd4ff;
  --room:#0c3060; --room-grid:#1d4e89; --obstacle:#15508f;
  --radius:6px; --radius-lg:10px;
  --font:'Consolas','SF Mono','Courier New',monospace;
  --shadow:0 0 0 1px var(--border),0 14px 34px rgba(0,0,0,.35);
}
*{box-sizing:border-box;font-family:var(--font);margin:0}
body{background:
  linear-gradient(var(--room-grid) 1px,transparent 1px),
  linear-gradient(90deg,var(--room-grid) 1px,transparent 1px),
  var(--bg);
  background-size:34px 34px,34px 34px,auto;
  color:var(--text);padding:22px}
header{display:flex;justify-content:space-between;align-items:center;
  margin-bottom:16px;flex-wrap:wrap;gap:10px;max-width:1400px;margin-inline:auto}
h1{font-size:23px;letter-spacing:1px;text-transform:uppercase}
h1::before{content:'▣ ';color:var(--accent)}
.sub{color:var(--text-muted);font-size:13px;margin-top:4px}
.pill{background:var(--accent);color:var(--on-accent);padding:8px 18px;
  border-radius:999px;font-weight:700;font-size:14px;letter-spacing:1px}
.pill.wait{background:var(--surface-2);color:var(--text-muted);
  border:1px dashed var(--border-strong)}
.pill.lost{background:var(--warn);color:var(--on-accent)}
.grid{display:grid;grid-template-columns:1.9fr 1fr;gap:16px;
  max-width:1400px;margin:auto}
@media(max-width:900px){.grid{grid-template-columns:1fr}}
.card{background:var(--surface);border:1px solid var(--border);
  border-radius:var(--radius-lg);padding:16px;box-shadow:var(--shadow);
  position:relative}
.card::before,.card::after{content:'+';position:absolute;color:var(--border-strong);
  font-size:14px;line-height:1}
.card::before{top:4px;left:7px}.card::after{bottom:4px;right:7px}
.card h2{font-size:12px;text-transform:uppercase;letter-spacing:2px;
  color:var(--text-muted);margin-bottom:12px;
  border-bottom:1px dashed var(--border);padding-bottom:8px}
canvas{width:100%;aspect-ratio:4/3;display:block;border-radius:var(--radius);background:var(--room);
  border:1px solid var(--border);touch-action:none;cursor:grab}
.sensors{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.sensor{background:var(--surface-2);border:1px dashed var(--border);
  border-radius:var(--radius);padding:12px;text-align:center}
.sensor b{font-size:28px;display:block}
.sensor span{color:var(--text-muted);font-size:11px;
  text-transform:uppercase;letter-spacing:2px}
.warn{color:var(--warn)!important}.danger{color:var(--danger)!important}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
button{background:var(--surface-2);color:var(--text);
  border:1px solid var(--border);border-radius:var(--radius);
  padding:13px 6px;font-size:14px;cursor:pointer;user-select:none;
  touch-action:none;letter-spacing:.5px;transition:border-color .15s,background .15s}
button:hover{border-color:var(--accent);color:var(--accent)}
button.on{background:var(--accent);color:var(--on-accent);
  font-weight:700;border-color:var(--accent)}
.pad .go{background:var(--accent);color:var(--on-accent);font-weight:700}
.row{display:flex;gap:8px;margin-top:12px;flex-wrap:wrap}
.row button{flex:1;min-width:140px}
.log{font-size:13px;line-height:1.9;color:var(--text-muted);white-space:pre-wrap}
a{color:var(--info)}
</style></head><body>
<header><div><h1>Human Following Robot — Simulator</h1>
<div class='sub'>ESP32-CAM · L298N · 4× HC-SR04 · laptop YOLO brain · v39 ·
<a href='/dashboard' target='_blank'>car dashboard</a></div></div>
<div class='pill wait' id='statePill'>● WAIT</div></header>
<div class='grid'>
<div class='card'><h2>Room · 6.0 × 4.5 m · drag the person</h2>
<canvas id='c' width='600' height='450'></canvas>
<div class='row'>
<button id='followBtn'>▶ Follow person</button>
<button id='walk'>Person auto-walk: off</button>
<button id='reset'>↺ Reset car</button>
<button id='twoBtn'>2-person mode: off</button></div>
<div class='row'>
<button data-p='LEFT_RIGHT'>Left/Right (turn)</button>
<!-- Other pairing modes held until the real car's behaviour is seen.
     Uncomment to re-enable:
<button data-p='FRONT_REAR'>Front/Rear (straight)</button>
<button data-p='DIAGONAL'>Diagonal (strafe)</button>
--></div></div>
<div style='display:flex;flex-direction:column;gap:16px'>
<div class='card'><h2>Ultrasonic sensors</h2><div class='sensors'>
<div class='sensor'><span>Front</span><b id='sF'>--</b><span>cm</span></div>
<div class='sensor'><span>Back</span><b id='sB'>--</b><span>cm</span></div>
<div class='sensor'><span>Left</span><b id='sL'>--</b><span>cm</span></div>
<div class='sensor'><span>Right</span><b id='sR'>--</b><span>cm</span></div>
</div></div>
<div class='card'><h2 id='driveTitle'>Drive · channels A 0 · B 0</h2>
<div class='pad'>
<button data-cmd='G'>↖</button><button data-cmd='F' class='go'>↑</button><button data-cmd='H'>↗</button>
<button data-cmd='L'>←</button><button data-cmd='S'>■</button><button data-cmd='R'>→</button>
<button data-cmd='Q'>↙</button><button data-cmd='B'>↓</button><button data-cmd='E'>↘</button>
</div></div>
<div class='card'><h2>Channel test</h2><div class='row' style='margin:0'>
<button data-cmd='1'>Ch A only</button><button data-cmd='2'>Ch B only</button>
</div></div>
<div class='card'><h2>Event log</h2><div class='log' id='events'></div></div>
</div></div>
<script>
window.onerror=function(msg,url,line){
  fetch('/sim/clientlog?m='+encodeURIComponent(
    'JS ERROR line '+line+': '+msg));
  var el=document.getElementById('events');
  if(el)el.textContent='JS ERROR line '+line+': '+msg;
  var p=document.getElementById('statePill');
  if(p){p.textContent='ERROR';p.className='pill lost';}};
</script>
<script>
var cv=document.getElementById('c'),ctx=cv.getContext('2d');
var drag=false,drag2=false,timer=null,localLog=[];
var st={x:150,y:225,heading:0,cmd:'S',speed:0,chanA:0,chanB:0,blocked:false,
pairing:'LEFT_RIGHT',person:[380,225],obstacles:[[430,60,90,60],[80,320,80,80]],
events:['script alive, waiting for state...'],trail:[],autoWalk:false,
person2:[480,340],twoPerson:false,locked:1,
follow:false,F:999,B:999,L:999,R:999};
function debugLog(m){localLog.unshift(m);localLog.splice(4);
  fetch('/sim/clientlog?m='+encodeURIComponent(m));}
function send(c){debugLog('press '+c);
  fetch('/cmd?d='+c+'&s='+(c=='S'?0:210)).then(function(r){return r.json();})
  .then(function(j){debugLog('server cmd='+j.cmd);})
  .catch(function(e){debugLog('FETCH FAILED '+e);});}
function pos(e){var r=cv.getBoundingClientRect();
  return [(e.clientX-r.left)*600/r.width,(e.clientY-r.top)*450/r.height];}
cv.onpointerdown=function(e){var p=pos(e);
  if(Math.hypot(p[0]-st.person[0],p[1]-st.person[1])<34)drag=true;
  else if(st.twoPerson&&
    Math.hypot(p[0]-st.person2[0],p[1]-st.person2[1])<34)drag2=true;};
cv.onpointermove=function(e){var p=pos(e);
  if(drag)fetch('/sim/person?x='+p[0]+'&y='+p[1]);
  else if(drag2)fetch('/sim/person2?x='+p[0]+'&y='+p[1]);};
window.addEventListener('pointerup',function(){drag=false;drag2=false;});
var padBtns=document.querySelectorAll('button[data-cmd]');
for(var i=0;i<padBtns.length;i++){(function(b){
  var c=b.getAttribute('data-cmd');
  b.addEventListener('pointerdown',function(e){e.preventDefault();send(c);
    timer=setInterval(function(){send(c);},200);});
  function rel(){if(timer){clearInterval(timer);timer=null;send('S');}}
  b.addEventListener('pointerup',rel);
  b.addEventListener('pointerleave',rel);})(padBtns[i]);}
var pairBtns=document.querySelectorAll('button[data-p]');
for(var i=0;i<pairBtns.length;i++){(function(b){
  b.onclick=function(){fetch('/sim/pairing?p='+b.getAttribute('data-p'));};
  })(pairBtns[i]);}
document.getElementById('followBtn').onclick=function(){
  debugLog('press FOLLOW');
  fetch('/sim/follow?on='+(st.follow?0:1));};
document.getElementById('walk').onclick=function(){
  fetch('/sim/autowalk?on='+(st.autoWalk?0:1));};
document.getElementById('reset').onclick=function(){fetch('/sim/reset');};
document.getElementById('twoBtn').onclick=function(){
  fetch('/sim/twoperson?on='+(st.twoPerson?0:1));};
function fmt(v){return v>=999?'--':v;}
function sensor(id,v){var el=document.getElementById(id);
  el.textContent=fmt(v);
  el.className=v<15?'danger':(v<40?'warn':'');}
function draw(){
  ctx.clearRect(0,0,600,450);
  ctx.strokeStyle='#1d4e89';ctx.lineWidth=1;var x,y,i;
  for(x=0;x<=600;x+=50){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,450);ctx.stroke();}
  for(y=0;y<=450;y+=50){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(600,y);ctx.stroke();}
  ctx.fillStyle='#15508f';
  for(i=0;i<st.obstacles.length;i++){var o=st.obstacles[i];
    ctx.fillStyle='#15508f';
    ctx.fillRect(o[0],o[1],o[2],o[3]);
    ctx.strokeStyle='#2a5b96';ctx.strokeRect(o[0],o[1],o[2],o[3]);
    if(o[4]){ctx.fillStyle='#9fc3ea';ctx.font='13px Consolas';
      ctx.textAlign='center';
      ctx.fillText(o[4],o[0]+o[2]/2,o[1]+o[3]/2+4);}}
  ctx.strokeStyle='#ffd166';ctx.lineWidth=3;ctx.beginPath();
  for(i=0;i<st.trail.length;i++){var p=st.trail[i];
    if(i)ctx.lineTo(p[0],p[1]);else ctx.moveTo(p[0],p[1]);}
  ctx.stroke();
  var rays=[[0,st.F],[Math.PI,st.B],[-Math.PI/2,st.L],[Math.PI/2,st.R]];
  ctx.strokeStyle='#7fd4ff';ctx.lineWidth=2;
  for(i=0;i<rays.length;i++){var off=rays[i][0],d=Math.min(rays[i][1],220);
    ctx.beginPath();ctx.moveTo(st.x,st.y);
    ctx.lineTo(st.x+Math.cos(st.heading+off)*d,
               st.y+Math.sin(st.heading+off)*d);ctx.stroke();}
  ctx.save();ctx.translate(st.x,st.y);ctx.rotate(st.heading);
  ctx.fillStyle=st.blocked?'#ff7b72':'#eaf4ff';
  ctx.fillRect(-34,-20,68,40);
  ctx.fillStyle='#15508f';ctx.fillRect(-20,-13,34,26);
  ctx.fillStyle='#0a2a52';
  var wheels=[[-24,-22],[24,-22],[-24,22],[24,22]];
  for(i=0;i<wheels.length;i++){ctx.beginPath();
    ctx.arc(wheels[i][0],wheels[i][1],8,0,7);ctx.fill();}
  ctx.restore();
  ctx.strokeStyle='#ffd166';ctx.lineWidth=2;ctx.beginPath();
  ctx.arc(st.person[0],st.person[1],26,0,7);ctx.stroke();
  ctx.fillStyle='#ffd166';ctx.beginPath();
  ctx.arc(st.person[0],st.person[1],16,0,7);ctx.fill();
  if(st.twoPerson){
    ctx.strokeStyle='#22d3ee';ctx.lineWidth=2;ctx.beginPath();
    ctx.arc(st.person2[0],st.person2[1],26,0,7);ctx.stroke();
    ctx.fillStyle='#22d3ee';ctx.beginPath();
    ctx.arc(st.person2[0],st.person2[1],16,0,7);ctx.fill();
    ctx.fillStyle='#a5f3fc';ctx.font='14px Consolas';ctx.textAlign='center';
    ctx.fillText('person 2'+(st.locked==2?' (locked)':''),
      st.person2[0],st.person2[1]-36);
    var lp=st.locked==2?st.person2:st.person;
    ctx.strokeStyle='#4ade80';ctx.lineWidth=3;ctx.beginPath();
    ctx.arc(lp[0],lp[1],34,0,7);ctx.stroke();
  }
  var dist=Math.round(Math.hypot(st.person[0]-st.x,st.person[1]-st.y));
  ctx.fillStyle='#eaf4ff';ctx.font='14px Consolas';ctx.textAlign='center';
  ctx.fillText('person 1 '+dist+' cm'+(st.twoPerson&&st.locked==1?' (locked)':''),st.person[0],st.person[1]-36);
  sensor('sF',st.F);sensor('sB',st.B);sensor('sL',st.L);sensor('sR',st.R);
  document.getElementById('driveTitle').textContent=
    'Drive cmd '+st.cmd+' channels A '+st.chanA+' B '+st.chanB+
    (st.blocked?' SAFETY BLOCK':'');
  var pill=document.getElementById('statePill');
  pill.textContent=st.follow?'FOLLOW':(st.cmd!='S'?'MANUAL':'WAIT');
  pill.className='pill'+(st.follow?'':(st.cmd!='S'?' lost':' wait'));
  var fb=document.getElementById('followBtn');
  fb.textContent=st.follow?'Stop following':'Follow person';
  fb.className=st.follow?'on':'';
  for(var j=0;j<pairBtns.length;j++)
    pairBtns[j].className=
      pairBtns[j].getAttribute('data-p')==st.pairing?'on':'';
  document.getElementById('events').textContent=
    localLog.concat(st.events).join(String.fromCharCode(10));
  var tb=document.getElementById('twoBtn');
  tb.textContent='2-person mode: '+(st.twoPerson?'on':'off');
  tb.className=st.twoPerson?'on':'';
  var w=document.getElementById('walk');
  w.textContent='Person auto-walk: '+(st.autoWalk?'on':'off');
  w.className=st.autoWalk?'on':'';
}
draw();
setInterval(function(){
  fetch('/sim/state').then(function(r){return r.json();})
  .then(function(j){st=j;draw();})
  .catch(function(e){
    document.getElementById('statePill').textContent='NO LINK';});
},100);
</script></body></html>"""

DASHBOARD_PAGE = SIM_PAGE  # replaced below from firmware-style template


DASHBOARD_D = "<!DOCTYPE html><html><head><meta charset='utf-8'>\n<meta name='viewport' content='width=device-width,initial-scale=1'>\n<title>Human Following Robot - Dashboard</title>\n<style>\n:root{--bg:#f2f4f7;--surface:#fff;--border:#e1e5ec;--text:#171a20;\n--muted:#6e7682;--accent:#2563eb;--on-accent:#fff;--ok:#22c55e;\n--warn:#a16207;--danger:#dc2626;--dark:#171a20;--radius:24px;\n--font:system-ui,-apple-system,'Segoe UI',Roboto,sans-serif}\n*{box-sizing:border-box;font-family:var(--font);margin:0}\nbody{background:var(--bg);color:var(--text);padding:20px}\nheader{max-width:1200px;margin:0 auto 16px;display:flex;\njustify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px}\nh1{font-size:22px}.sub{color:var(--muted);font-size:13px;margin-top:2px}\n.grid{max-width:1200px;margin:auto;display:grid;\ngrid-template-columns:1.7fr 1fr;gap:16px}\n@media(max-width:860px){.grid{grid-template-columns:1fr}}\n.card{background:var(--surface);border:1px solid var(--border);\nborder-radius:var(--radius);padding:20px}\n.card h2{font-size:13px;text-transform:uppercase;letter-spacing:1.5px;\ncolor:var(--muted);margin-bottom:12px}\nimg.cam{width:100%;border-radius:16px;background:#111;display:block;aspect-ratio:4/3;object-fit:cover}\n.chip{display:inline-block;padding:6px 14px;border-radius:999px;\nfont-size:13px;font-weight:600;margin-top:12px;margin-right:8px}\n.chip.ok{background:#dcfce7;color:#168039}\n.chip.warn{background:#fef9c3;color:var(--warn)}\n.follow{background:var(--dark);color:#fff;border:none}\n.follow h2{color:#a0a8b4}\n.follow .state{font-size:44px;font-weight:800;color:var(--ok)}\n.follow.off .state{color:#8a93a3}\n.switch{float:right;width:110px;height:56px;border-radius:28px;\nbackground:#464c58;position:relative;cursor:pointer;transition:background .2s}\n.switch.on{background:var(--ok)}\n.switch::after{content:'';position:absolute;top:6px;left:6px;width:44px;\nheight:44px;border-radius:50%;background:#fff;transition:left .2s}\n.switch.on::after{left:60px}\n.follow p{color:#a0a8b4;font-size:14px;margin-top:6px;clear:both}\n.big{font-size:58px;font-weight:800;line-height:1}\n.unit{color:var(--muted);font-size:18px}\n.bar{height:12px;border-radius:6px;background:#e8ecf2;margin-top:14px}\n.bar i{display:block;height:100%;border-radius:6px;background:var(--ok);\ntransition:width .3s}\n.srow{display:flex;justify-content:space-between;padding:9px 0;\nborder-bottom:1px solid var(--border);font-size:16px}\n.srow:last-child{border:none}\n.srow b{font-size:22px}.danger{color:var(--danger)}\n.pad{display:grid;grid-template-columns:repeat(3,92px);gap:12px}\n.pad button{height:92px;font-size:34px;border:1px solid var(--border);\nborder-radius:18px;background:var(--surface);cursor:pointer;\ntouch-action:none;user-select:none;color:var(--text)}\n.pad button.go{background:var(--accent);color:var(--on-accent);border:none}\n.pad button:active{transform:scale(.96)}\ninput[type=range]{width:100%;accent-color:var(--accent);height:36px}\n.testbtn{padding:14px 22px;border:1px solid var(--border);\nborder-radius:16px;background:var(--surface);font-size:16px;\nfont-weight:600;cursor:pointer;margin-right:10px;touch-action:none;user-select:none}\n.status{background:#fef9c3;border-color:#fde047}\n.status .main{font-size:24px;font-weight:700}\n.status p{color:var(--muted);font-size:14px;margin-top:6px}\n.col{display:flex;flex-direction:column;gap:16px}\n.row2{display:grid;grid-template-columns:1fr 1fr;gap:16px}\n</style></head><body>\n<header><div><h1><svg width='30' height='30' viewBox='0 0 100 100' style='vertical-align:-6px;margin-right:8px'><path fill='#cc0000' d='M50 8 L92 22 L86 34 L56 26 L54 92 L46 92 L44 26 L14 34 L8 22 Z'/><path fill='#cc0000' d='M28 12 Q50 2 72 12 L70 18 Q50 10 30 18 Z'/></svg>Human Following Robot</h1>\n<div class='sub'>ESP32-CAM car dashboard</div></div>\n<div class='sub' id='conn'>connecting...</div></header>\n<div class='grid'>\n<div class='col'>\n<div class='card'><h2>Camera</h2><div style='position:relative'><img class='cam' id='cam'><canvas id='overlay' style='position:absolute;inset:0;width:100%;height:100%;pointer-events:none'></canvas></div>\n<span class='chip ok' id='camChip'>Camera</span>\n<span class='chip warn' id='stateChip'>Manual</span></div>\n<div style='display:flex;gap:20px;flex-wrap:wrap'>\n<div class='pad' id='pad'>\n<button data-cmd='G'>&#8598;</button><button data-cmd='F' class='go'>&#8593;</button><button data-cmd='H'>&#8599;</button>\n<button data-cmd='L'>&#8592;</button><button data-cmd='S'>&#9632;</button><button data-cmd='R'>&#8594;</button>\n<button data-cmd='Q'>&#8601;</button><button data-cmd='B'>&#8595;</button><button data-cmd='E'>&#8600;</button>\n</div>\n<div style='flex:1;min-width:220px'>\n<h2 style='font-size:13px;text-transform:uppercase;letter-spacing:1.5px;color:var(--muted)'>Speed <span id='speedval'>200</span></h2>\n<input type='range' id='speed' min='80' max='255' value='200'>\n<h2 style='font-size:13px;text-transform:uppercase;letter-spacing:1.5px;color:var(--muted);margin:14px 0 10px'>Channel test</h2>\n<button class='testbtn' data-cmd='1'>Ch A</button>\n<button class='testbtn' data-cmd='2'>Ch B</button>\n<p style='color:var(--muted);font-size:13px;margin-top:14px'>\nKeys: W fwd, X reverse, A/D turn, Q/E fwd arcs, Z/C reverse arcs. Release = stop. Manual press cancels follow.</p>\n</div></div></div>\n<div class='col'>\n<div class='card follow off' id='followCard'><h2>Follow mode</h2>\n<div class='switch' id='followSwitch'></div>\n<div class='state' id='followState'>OFF</div>\n<p>Car tracks the locked person (laptop YOLO brain).</p></div>\n<div class='row2'>\n<div class='card'><h2>Ahead</h2><span class='big' id='distF'>--</span>\n<span class='unit'>cm</span><div class='bar'><i id='distBar' style='width:40%'></i></div></div>\n<div class='card'><h2>Sensors</h2>\n<div class='srow'><span>Back</span><b id='sB'>--</b></div>\n<div class='srow'><span>Left</span><b id='sL'>--</b></div>\n<div class='srow'><span>Right</span><b id='sR'>--</b></div></div>\n</div>\n<div class='card'><h2>Phone snapshots</h2>\n<div class='switch' id='snapSwitch' style='background:#e1e5ec'></div>\n<div class='state' id='snapState' style='font-size:32px;font-weight:800;color:#8a93a3'>OFF</div>\n<p style='color:var(--muted);font-size:14px;margin-top:6px;clear:both'>Save a snapshot only when a phone (watched object) is first seen. No spam.</p></div>\n<div class='card'><h2>Event log</h2>\n<div id='eventLog' style='font-family:ui-monospace,monospace;font-size:13px;line-height:1.7;color:var(--text);max-height:220px;overflow:auto'>no events yet</div></div>\n<div class='card status'><h2>Status</h2>\n<div class='main' id='statusMain'>Manual control</div>\n<p id='statusSub'>cmd S - sensors guarding</p></div>\n</div></div>\n<script>\nwindow.onerror=function(m,u,l){\nfetch('/sim/clientlog?m='+encodeURIComponent('DASH JS ERROR '+l+': '+m))\n.catch(function(){});};\nvar timer=null,followOn=false,snapOn=false;\nvar camEl=document.getElementById('cam');\nvar rawStream='http://'+location.hostname+':'+(location.port=='8080'?'8080':'81')+'/stream';\ncamEl.src=rawStream;\nfunction send(c){var s=document.getElementById('speed').value;\nfetch('/cmd?d='+c+'&s='+(c=='S'?0:s)+'&src=ui').catch(function(){});}\nfunction start(c){stopT();send(c);\ntimer=setInterval(function(){send(c);},200);}\nfunction stopT(){if(timer){clearInterval(timer);timer=null;}}\nfunction release(){stopT();send('S');}\nvar btns=document.querySelectorAll('button[data-cmd]');\nfor(var i=0;i<btns.length;i++){(function(b){\nvar c=b.getAttribute('data-cmd');\nb.addEventListener('pointerdown',function(e){e.preventDefault();start(c);});\nb.addEventListener('pointerup',release);\nb.addEventListener('pointerleave',function(){if(timer)release();});\n})(btns[i]);}\nvar keys={w:'F',x:'B',a:'L',d:'R',q:'G',e:'H',z:'Q',c:'E'};\nwindow.addEventListener('keydown',function(ev){\nvar c=keys[ev.key.toLowerCase()];if(c&&!ev.repeat)start(c);});\nwindow.addEventListener('keyup',function(ev){\nif(keys[ev.key.toLowerCase()])release();});\ndocument.getElementById('speed').addEventListener('input',function(ev){\ndocument.getElementById('speedval').textContent=ev.target.value;});\nfunction setFollow(on){followOn=on;\ndocument.getElementById('followSwitch').className='switch'+(on?' on':'');\ndocument.getElementById('followCard').className='card follow'+(on?'':' off');\ndocument.getElementById('followState').textContent=on?'ON':'OFF';\ndocument.getElementById('stateChip').textContent=on?'Following':'Manual';\ndocument.getElementById('statusMain').textContent=\non?'Following person':'Manual control';}\ndocument.getElementById('followSwitch').onclick=function(){\nvar on=!followOn;setFollow(on);\nfetch('/follow?on='+(on?1:0)).catch(function(){\nfetch('/sim/follow?on='+(on?1:0)).catch(function(){});});};\nfunction setSnap(on){snapOn=on;\ndocument.getElementById('snapSwitch').className='switch'+(on?' on':'');\ndocument.getElementById('snapState').textContent=on?'ON':'OFF';\ndocument.getElementById('snapState').style.color=on?'var(--ok)':'#8a93a3';}\ndocument.getElementById('snapSwitch').onclick=function(){\nvar on=!snapOn;setSnap(on);\nfetch('/snapshots?on='+(on?1:0)).catch(function(){});};\n\nvar ov=document.getElementById('overlay');\nfunction drawState(s){var r=camEl.getBoundingClientRect();\nov.width=r.width;ov.height=r.height;\nvar c=ov.getContext('2d');c.clearRect(0,0,ov.width,ov.height);\nif(s.box){c.strokeStyle='#3ce678';c.lineWidth=3;\nc.strokeRect(s.box[0]*ov.width,s.box[1]*ov.height,\n(s.box[2]-s.box[0])*ov.width,(s.box[3]-s.box[1])*ov.height);}\n\n(s.people||[]).forEach(function(b){c.strokeStyle='#a0a0a0';c.lineWidth=1;\nc.strokeRect(b[0]*ov.width,b[1]*ov.height,(b[2]-b[0])*ov.width,(b[3]-b[1])*ov.height);});\n(s.objects||[]).forEach(function(o){var b=o.box;\nc.strokeStyle=o.watch?'#ff00ff':'#ff9f1a';c.lineWidth=2;\nc.strokeRect(b[0]*ov.width,b[1]*ov.height,(b[2]-b[0])*ov.width,(b[3]-b[1])*ov.height);\nc.fillStyle=o.watch?'#ff00ff':'#ff9f1a';c.font='bold 13px system-ui';\nc.fillText(o.label.toUpperCase(),b[0]*ov.width,b[1]*ov.height-5);});\nc.fillStyle='rgba(12,14,18,0.82)';\nc.fillRect(12,12,190,40);c.fillRect(ov.width-112,12,100,40);\nc.fillRect(12,ov.height-56,ov.width-24,44);\nc.fillStyle=s.follow_off?'#eb3c3c':'#3ce678';\nc.beginPath();c.arc(32,32,7,0,7);c.fill();\nc.fillStyle='#fff';c.font='bold 15px system-ui';\nc.fillText(s.follow_off?'FOLLOW OFF':s.state,48,38);\nc.fillText(s.fps+' fps',ov.width-92,38);\nc.fillStyle='#ffd166';c.font='bold 20px system-ui';\nc.fillText(s.cmd+' '+s.speed,26,ov.height-26);\nc.fillStyle='#e8e6e3';c.font='15px system-ui';\nc.fillText(s.reason,120,ov.height-28);}\nsetInterval(function(){\nfetch('http://127.0.0.1:8090/state').then(function(r){return r.json();})\n.then(drawState).catch(function(){\nvar c=ov.getContext('2d');c.clearRect(0,0,ov.width,ov.height);});\n},200);\nfunction fmt(v){return v>=999?'--':v;}\nsetInterval(function(){\nfetch('/status').then(function(r){return r.json();}).then(function(j){\ndocument.getElementById('conn').textContent='connected';\nvar f=document.getElementById('distF');f.textContent=fmt(j.F);\nf.className='big'+(j.F<15?' danger':'');\ndocument.getElementById('distBar').style.width=\nMath.min(100,j.F/3)+'%';\ndocument.getElementById('distBar').style.background=\nj.F<15?'var(--danger)':(j.F<40?'#eab308':'var(--ok)');\ndocument.getElementById('sB').textContent=fmt(j.B);\ndocument.getElementById('sL').textContent=fmt(j.L);\ndocument.getElementById('sR').textContent=fmt(j.R);\ndocument.getElementById('sR').className=j.R<15?'danger':'';\ndocument.getElementById('camChip').textContent=\nj.cam?'Camera OK':'Camera error';\ndocument.getElementById('statusSub').textContent=\n'cmd '+j.cmd+' - sensors guarding';\nif(typeof j.follow!=='undefined'&&j.follow!==followOn)setFollow(j.follow);\nif(typeof j.snapshots!=='undefined'&&j.snapshots!==snapOn)setSnap(j.snapshots);\nif(j.events)document.getElementById('eventLog').innerHTML=\nj.events.map(function(e){return '<div>'+e+'</div>';}).join('')||'no events yet';\n}).catch(function(){\ndocument.getElementById('conn').textContent='no link';});\n},500);\n</script></body></html>\n"


def dashboard_page():
    return DASHBOARD_D


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_body(self, body, ctype="text/html"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path.startswith(("/cmd", "/sim/")) and u.path not in ("/sim/state", "/sim/person", "/sim/person2", "/sim/clientlog"):
            stamp = time.strftime("%H:%M:%S")
            CAR.actions = ([f"{stamp} {self.path}"] + CAR.actions)[:10]
            # log only when the command changes; hold-to-drive
            # repeats the same /cmd many times per second
            if getattr(self.server, "last_control", None) != self.path:
                self.server.last_control = self.path
                log.info("control %s", self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/":
            self.send_body(SIM_PAGE)
        elif u.path == "/dashboard":
            self.send_body(dashboard_page())
        elif u.path == "/cmd":
            with CAR.lock:
                if q.get("src") != "ui" and CAR.follow and CAR.dash_follow:
                    CAR.follow = False   # laptop brain takes over
                    CAR.log("laptop script driving (autopilot off)")
                if q.get("src") == "ui" and (CAR.follow or CAR.dash_follow):
                    CAR.follow = False
                    CAR.dash_follow = False
                    CAR.log("follow mode off (manual command)")
                if q.get("d"):
                    CAR.cmd = q["d"][0]
                if "s" in q:
                    CAR.speed = max(0, min(255, int(q["s"])))
                CAR.last_cmd = time.time()
            f, b, l, r = CAR.distances()
            self.send_body(json.dumps(
                {"cmd": CAR.cmd, "follow": CAR.follow, "actions": CAR.actions,
                         "F": f, "B": b, "L": l, "R": r}),
                "application/json")
        elif u.path == "/status":
            f, b, l, r = CAR.distances()
            self.send_body(json.dumps(
                {"cam": True, "camErr": 0, "psram": True, "cmd": CAR.cmd,
                 "follow": CAR.dash_follow, "snapshots": CAR.snapshots,
                 "events": CAR.events, "actions": CAR.actions,
                         "F": f, "B": b, "L": l, "R": r}), "application/json")
        elif u.path == "/sim/state":
            f, b, l, r = CAR.distances()
            with CAR.lock:
                state = {"x": CAR.x, "y": CAR.y, "heading": CAR.heading,
                         "cmd": CAR.cmd, "speed": CAR.speed,
                         "chanA": CAR.chan_a, "chanB": CAR.chan_b,
                         "blocked": CAR.blocked, "pairing": CAR.pairing,
                         "person": [CAR.person_x, CAR.person_y],
                         "person2": [CAR.person2_x, CAR.person2_y],
                         "twoPerson": CAR.two_person, "locked": CAR.locked,
                         "obstacles": OBSTACLES, "events": CAR.events, "trail": CAR.trail, "autoWalk": CAR.auto_walk,
                         "follow": CAR.follow, "actions": CAR.actions,
                         "F": f, "B": b, "L": l, "R": r}
            self.send_body(json.dumps(state), "application/json")
        elif u.path == "/sim/person":
            with CAR.lock:
                CAR.move_person(float(q.get("x", CAR.person_x)),
                                float(q.get("y", CAR.person_y)))
            self.send_body("{}")
        elif u.path == "/sim/twoperson":
            with CAR.lock:
                CAR.two_person = q.get("on") == "1"
                if CAR.two_person:
                    # initial lock = closer person, like the laptop
                    # script locking the largest (closest) box
                    d1 = math.hypot(CAR.person_x - CAR.x,
                                    CAR.person_y - CAR.y)
                    d2 = math.hypot(CAR.person2_x - CAR.x,
                                    CAR.person2_y - CAR.y)
                    CAR.locked = 1 if d1 <= d2 else 2
                    CAR.log(f"2-person mode ON, locked person {CAR.locked} "
                            f"(closer: {min(d1, d2):.0f} cm)")
                else:
                    CAR.locked = 1
                    CAR.log("2-person mode off")
            self.send_body("{}")
        elif u.path == "/sim/person2":
            with CAR.lock:
                CAR.move_person2(float(q.get("x", CAR.person2_x)),
                                 float(q.get("y", CAR.person2_y)))
            self.send_body("{}")
        elif u.path == "/sim/reset":
            with CAR.lock:
                CAR.x, CAR.y, CAR.heading = 150.0, 225.0, 0.0
                CAR.cmd, CAR.speed, CAR.trail = "S", 0, []
                CAR.log("car reset")
            self.send_body("{}")
        elif u.path == "/sim/autowalk":
            with CAR.lock:
                CAR.auto_walk = q.get("on") == "1"
                CAR.log("person auto-walk " + ("on" if CAR.auto_walk else "off"))
            self.send_body("{}")
        elif u.path == "/follow":
            with CAR.lock:
                CAR.dash_follow = q.get("on") == "1"
                # In the simulator the toggle also drives the built-in
                # follow autopilot, so the car moves with no laptop
                # script running. If the laptop script sends commands
                # (no src=ui), it takes over from the autopilot.
                CAR.follow = CAR.dash_follow
                CAR.log("dashboard follow toggle " +
                        ("ON" if CAR.dash_follow else "off"))
            self.send_body("{}")
        elif u.path == "/snapshots":
            with CAR.lock:
                CAR.snapshots = q.get("on") == "1"
                CAR.log("phone snapshots " +
                        ("ON" if CAR.snapshots else "off"))
            self.send_body("{}")
        elif u.path == "/event":
            with CAR.lock:
                CAR.log(q.get("m", "")[:80])
            self.send_body("{}")
        elif u.path == "/sim/clientlog":
            msg = q.get("m", "")
            if getattr(self.server, "last_browser", None) != msg:
                self.server.last_browser = msg
                log.warning("browser %s", msg)
            self.send_body("{}")
        elif u.path == "/sim/follow":
            with CAR.lock:
                CAR.follow = q.get("on") == "1"
                CAR.log("follow mode " + ("ON - car chases the person"
                        if CAR.follow else "off"))
            self.send_body("{}")
        elif u.path == "/sim/pairing":
            with CAR.lock:
                if q.get("p") in ("FRONT_REAR", "LEFT_RIGHT", "DIAGONAL"):
                    CAR.pairing = q["p"]
            self.send_body("{}")
        elif u.path == "/stream":
            self.send_response(200)
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace;boundary=frame")
            self.end_headers()
            try:
                if USE_WEBCAM:
                    for data, ctype in webcam_frames():
                        self.wfile.write(
                            b"\r\n--frame\r\nContent-Type: " + ctype.encode()
                            + b"\r\nContent-Length: "
                            + str(len(data)).encode() + b"\r\n\r\n" + data)
                else:
                    while True:
                        data = camera_frame()
                        self.wfile.write(
                            b"\r\n--frame\r\nContent-Type: image/png"
                            b"\r\nContent-Length: "
                            + str(len(data)).encode() + b"\r\n\r\n" + data)
                        time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError,
                    ConnectionAbortedError):
                pass
        else:
            self.send_response(404)
            self.end_headers()


def main():
    global USE_WEBCAM
    ap = argparse.ArgumentParser(description="Human Following Robot simulator")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--webcam", action="store_true",
                    help="stream laptop webcam (needs opencv-python)")
    args = ap.parse_args()
    USE_WEBCAM = args.webcam
    threading.Thread(target=physics_loop, daemon=True).start()
    log.info("simulator http://127.0.0.1:%s/ [%s]", args.port, VERSION)
    log.info("dashboard http://127.0.0.1:%s/dashboard", args.port)
    log.info("follow: py laptop/person_follow.py --car http://127.0.0.1:%s "
             "--stream http://127.0.0.1:%s/stream", args.port, args.port)
    class QuietServer(ThreadingHTTPServer):
        def handle_error(self, request, client_address):
            import sys
            exc = sys.exc_info()[1]
            if isinstance(exc, (ConnectionResetError,
                                ConnectionAbortedError, BrokenPipeError)):
                return  # client went away; not an error
            super().handle_error(request, client_address)
    QuietServer(("127.0.0.1", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
