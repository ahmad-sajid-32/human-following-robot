#!/usr/bin/env python3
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
OBSTACLES = [  # x, y, w, h
    (430, 60, 90, 60),
    (80, 320, 110, 55),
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
        self.pairing = "FRONT_REAR"   # matches firmware default
        self.person_x, self.person_y = 380.0, 225.0
        self.blocked = False
        self.chan_a = self.chan_b = 0
        self.auto_walk = False
        self.walk_target = (450.0, 120.0)
        self.events = []
        self.trail = []

    def log(self, msg):
        stamp = time.strftime("%H:%M:%S")
        self.events = ([f"{stamp} {msg}"] + self.events)[:8]

    # --- firmware applyDrive(), translated 1:1 ---
    def channels(self):
        s, c = self.speed, self.cmd
        if c == "1":
            return s, 0
        if c == "2":
            return 0, s
        if self.pairing == "FRONT_REAR":
            table = {"F": (s, s), "G": (s, s), "H": (s, s), "B": (-s, -s)}
        elif self.pairing == "DIAGONAL":
            table = {"F": (s, s), "B": (-s, -s), "L": (-s, s),
                     "G": (-s, s), "R": (s, -s), "H": (s, -s)}
        else:  # LEFT_RIGHT tank steering
            table = {"F": (s, s), "B": (-s, -s), "L": (-s, s),
                     "R": (s, -s), "G": (s // 2, s), "H": (s, s // 2)}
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
        for ox, oy, ow, oh in OBSTACLES:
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
        # person as a 30 cm circle
        px, py = self.person_x - self.x, self.person_y - self.y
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

    def step(self, dt):
        with self.lock:
            if time.time() - self.last_cmd > CMD_TIMEOUT and self.cmd != "S":
                self.cmd, self.speed = "S", 0     # watchdog stop
                self.log("watchdog stop (no command for 600 ms)")
            a, b = self.channels()
            dist_f, dist_b, _, _ = self.distances()
            self.blocked = False
            was_blocked = self.blocked
            if a > 0 and b > 0 and dist_f < FRONT_STOP_CM:
                a = b = 0
                self.blocked = True
            if a < 0 and b < 0 and dist_b < BACK_STOP_CM:
                a = b = 0
                self.blocked = True
            if self.blocked and not was_blocked:
                self.log(f"safety block (F={dist_f} B={dist_b} cm)")
            self.chan_a, self.chan_b = a, b
            va = a / 255.0 * MAX_SPEED_CMS
            vb = b / 255.0 * MAX_SPEED_CMS
            if self.pairing == "DIAGONAL" and a == -b and a != 0:
                # strafe: sideways, heading unchanged
                side = va  # channel A diagonal drives lateral motion
                self.x += -math.sin(self.heading) * side * dt * -1
                self.y += math.cos(self.heading) * side * dt * -1
            else:
                v = (va + vb) / 2.0
                turn = (vb - va) / 60.0 if self.pairing == "LEFT_RIGHT" else 0.0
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
                dx, dy = tx - self.x if False else tx - self.person_x, ty - self.person_y
                d = math.hypot(dx, dy)
                if d < 12:
                    import random
                    self.walk_target = (random.uniform(60, ROOM_W - 60),
                                        random.uniform(60, ROOM_H - 60))
                else:
                    step = 38 * dt     # person walks ~38 cm/s
                    self.person_x += dx / d * step
                    self.person_y += dy / d * step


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
        px, py = CAR.person_x - CAR.x, CAR.person_y - CAR.y
        heading = CAR.heading
        blocked = CAR.blocked
    dist = max(math.hypot(px, py), 1.0)
    bearing = (math.atan2(py, px) - heading + math.pi) % (2 * math.pi) - math.pi
    fov = math.radians(60)
    rows = []
    person_h = min(int(9000 / dist), h)
    person_w = max(int(person_h * 0.35), 4)
    cx = int(w / 2 + (bearing / fov) * w)
    top = h - person_h
    for y in range(h):
        if y < h // 2:
            base = (135, 180, 220)       # sky/wall
        else:
            base = (90, 90, 95)          # floor
        row = bytearray(base * w)
        if top <= y < h and abs(bearing) < fov:
            x0, x1 = max(cx - person_w // 2, 0), min(cx + person_w // 2, w)
            colour = (200, 40, 40) if blocked else (30, 90, 200)
            for x in range(x0, x1):
                row[x * 3:x * 3 + 3] = bytes(colour)
        rows.append(row)
    return png_bytes(w, h, rows)


def webcam_frames():
    import cv2  # only needed for --webcam
    cap = cv2.VideoCapture(0)
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.1)
            continue
        ok, jpg = cv2.imencode(".jpg", frame)
        if ok:
            yield jpg.tobytes(), "image/jpeg"


# ---------------- pages ----------------
SIM_PAGE = """<!DOCTYPE html><html><head><meta charset='utf-8'>
<title>Car Simulator</title>
<style>body{font-family:Arial;background:#f4f4f4;color:#171a20;margin:16px}
canvas{background:#fff;border:1px solid #ccc;border-radius:8px;max-width:100%}
button{padding:8px 14px;margin:2px;border:1px solid #ccc;border-radius:6px;background:#fff;cursor:pointer}
button.on{background:#2a6;color:#fff}</style></head><body>
<h2>Human Following Robot - Car Simulator</h2>
<p>Drag the <b style='color:#1e5ac8'>person</b> around the room. Drive from the
<a href='/dashboard' target='_blank'>dashboard</a> or the follow script.
Pairing:
<button data-p='FRONT_REAR'>Front/Rear (straight only)</button>
<button data-p='LEFT_RIGHT'>Left/Right (turn)</button>
<button data-p='DIAGONAL'>Diagonal (strafe)</button>
<button id='walk'>Person auto-walk: off</button>
<button id='reset'>Reset car</button></p>
<canvas id='c' width='600' height='450'></canvas>
<p id='info'></p><pre id='events' style='color:#555'></pre>
<script>
const cv=document.getElementById('c'),ctx=cv.getContext('2d');let st=null,drag=false;
document.querySelectorAll('button[data-p]').forEach(b=>b.onclick=()=>
fetch('/sim/pairing?p='+b.dataset.p));
function pos(e){const r=cv.getBoundingClientRect();
return[(e.clientX-r.left)*600/r.width,(e.clientY-r.top)*450/r.height];}
cv.onpointerdown=e=>{const[x,y]=pos(e);
if(st&&Math.hypot(x-st.person[0],y-st.person[1])<30)drag=true;};
cv.onpointermove=e=>{if(!drag)return;const[x,y]=pos(e);
fetch('/sim/person?x='+x+'&y='+y);};
addEventListener('pointerup',()=>drag=false);
setInterval(()=>fetch('/sim/state').then(r=>r.json()).then(j=>{st=j;draw();}),100);
function draw(){if(!st)return;ctx.clearRect(0,0,600,450);
ctx.fillStyle='#bbb';st.obstacles.forEach(o=>ctx.fillRect(o[0],o[1],o[2],o[3]));
ctx.strokeStyle='#9cf';ctx.beginPath();
st.trail.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));ctx.stroke();
ctx.fillStyle='#1e5ac8';ctx.beginPath();
ctx.arc(st.person[0],st.person[1],15,0,7);ctx.fill();
ctx.save();ctx.translate(st.x,st.y);ctx.rotate(st.heading);
ctx.fillStyle=st.blocked?'#c00':'#222';ctx.fillRect(-22,-14,44,28);
ctx.fillStyle='#2a6';ctx.fillRect(14,-4,10,8);ctx.restore();
[[0,st.F,'#fa0'],[Math.PI,st.B,'#ccc'],[-Math.PI/2,st.L,'#ccc'],[Math.PI/2,st.R,'#ccc']]
.forEach(([off,d,col])=>{ctx.strokeStyle=col;ctx.beginPath();ctx.moveTo(st.x,st.y);
ctx.lineTo(st.x+Math.cos(st.heading+off)*Math.min(d,200),
st.y+Math.sin(st.heading+off)*Math.min(d,200));ctx.stroke();});
document.getElementById('info').textContent=
'cmd '+st.cmd+' speed '+st.speed+' channels A='+st.chanA+' B='+st.chanB+
' | F '+st.F+' B '+st.B+' L '+st.L+' R '+st.R+' cm'+
(st.blocked?' | SAFETY BLOCK':'');
document.querySelectorAll('button[data-p]').forEach(b=>
b.className=b.dataset.p==st.pairing?'on':'');
document.getElementById('events').textContent=st.events.join('\n');
document.getElementById('walk').textContent=
'Person auto-walk: '+(st.autoWalk?'on':'off');
document.getElementById('walk').className=st.autoWalk?'on':'';}
document.getElementById('walk').onclick=()=>
fetch('/sim/autowalk?on='+(st&&st.autoWalk?0:1));
document.getElementById('reset').onclick=()=>fetch('/sim/reset');
</script></body></html>"""

DASHBOARD_PAGE = SIM_PAGE  # replaced below from firmware-style template


def dashboard_page():
    # Same layout as the car dashboard, relative URLs for the simulator.
    return """<!DOCTYPE html><html><head><meta charset='utf-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Mini Tesla Dashboard (Simulator)</title>
<style>*{box-sizing:border-box}body{font-family:Arial;background:#f4f4f4;color:#171a20;margin:0}
header{display:flex;justify-content:space-between;padding:14px 22px;background:#fff;border-bottom:1px solid #ddd}
h1{font-size:20px;margin:0}.logo{color:#c00;font-weight:bold;margin-right:8px}
main{display:grid;grid-template-columns:2fr 1fr;gap:16px;padding:16px;max-width:1200px;margin:auto}
.card{background:#fff;border:1px solid #ddd;border-radius:8px;overflow:hidden}
.card h2{font-size:15px;font-weight:normal;margin:0;padding:12px 16px;border-bottom:1px solid #eee}
.body{padding:16px}img{width:100%;display:block;background:#111}
.drive{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;max-width:320px;margin:auto}
button{padding:14px 0;font-size:15px;border:1px solid #ccc;border-radius:6px;background:#fff;cursor:pointer;touch-action:none;user-select:none}
.stop{background:#d32f2f;color:#fff}.fwd{grid-column:2}.bck{grid-column:2}.lft{grid-column:1}.stp{grid-column:2}.rgt{grid-column:3}
.big{font-size:28px}.danger{color:#c00;font-weight:bold}
@media(max-width:760px){main{grid-template-columns:1fr}}</style></head><body>
<header><h1><span class='logo'>T</span>Mini Tesla Dashboard</h1><div id='conn'>Simulator</div></header>
<main><div>
<div class='card'><h2>Camera</h2><img src='/stream'></div>
<div class='card' style='margin-top:16px'><h2>Distance ahead</h2>
<div class='body'><span class='big' id='distF'>--</span> cm
&nbsp; <span id='sensors'></span></div></div></div>
<div><div class='card'><h2>Drive</h2><div class='body'><div class='drive'>
<button class='fwd' data-cmd='F'>Forward</button><button class='lft' data-cmd='L'>Left</button>
<button class='stp stop' data-cmd='S'>Stop</button><button class='rgt' data-cmd='R'>Right</button>
<button class='bck' data-cmd='B'>Back</button></div>
<p>Speed <span id='speedval'>200</span>
<input type='range' id='speed' min='80' max='255' value='200' style='width:100%'></p>
<p style='color:#666;font-size:13px'>Hold a button or WASD. Release = stop.</p>
</div></div>
<div class='card' style='margin-top:16px'><h2>Status</h2><div class='body'>
<div id='camline'></div><div id='cmdline'></div>
<p>Pairing test:<br><button data-cmd='1'>Channel A only</button>
<button data-cmd='2'>Channel B only</button></p></div></div></div></main>
<script>
let timer=null;
function send(c){const s=document.getElementById('speed').value;
fetch('/cmd?d='+c+'&s='+(c=='S'?0:s)).catch(()=>{});}
function start(c){stop();send(c);timer=setInterval(()=>send(c),200);}
function stop(){if(timer){clearInterval(timer);timer=null;}}
function release(){stop();send('S');}
document.querySelectorAll('button[data-cmd]').forEach(b=>{const c=b.dataset.cmd;
b.addEventListener('pointerdown',e=>{e.preventDefault();start(c);});
b.addEventListener('pointerup',release);
b.addEventListener('pointerleave',()=>{if(timer)release();});});
const keys={w:'F',a:'L',s:'B',d:'R'};
addEventListener('keydown',e=>{const c=keys[e.key.toLowerCase()];
if(c&&!e.repeat)start(c);});
addEventListener('keyup',e=>{if(keys[e.key.toLowerCase()])release();});
document.getElementById('speed').addEventListener('input',e=>
document.getElementById('speedval').textContent=e.target.value);
function fmt(v){return v>=999?'--':v;}
setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{
const f=document.getElementById('distF');f.textContent=fmt(j.F);
f.className='big'+(j.F<15?' danger':'');
document.getElementById('sensors').textContent=
'Back '+fmt(j.B)+' Left '+fmt(j.L)+' Right '+fmt(j.R)+' cm';
document.getElementById('camline').textContent='Camera: OK (simulator)';
document.getElementById('cmdline').textContent='Command: '+j.cmd;
}).catch(()=>{}),500);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_body(self, body, ctype="text/html"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/":
            self.send_body(SIM_PAGE)
        elif u.path == "/dashboard":
            self.send_body(dashboard_page())
        elif u.path == "/cmd":
            with CAR.lock:
                if q.get("d"):
                    CAR.cmd = q["d"][0]
                if "s" in q:
                    CAR.speed = max(0, min(255, int(q["s"])))
                CAR.last_cmd = time.time()
            f, b, l, r = CAR.distances()
            self.send_body(json.dumps(
                {"cmd": CAR.cmd, "F": f, "B": b, "L": l, "R": r}),
                "application/json")
        elif u.path == "/status":
            f, b, l, r = CAR.distances()
            self.send_body(json.dumps(
                {"cam": True, "camErr": 0, "psram": True, "cmd": CAR.cmd,
                 "F": f, "B": b, "L": l, "R": r}), "application/json")
        elif u.path == "/sim/state":
            f, b, l, r = CAR.distances()
            with CAR.lock:
                state = {"x": CAR.x, "y": CAR.y, "heading": CAR.heading,
                         "cmd": CAR.cmd, "speed": CAR.speed,
                         "chanA": CAR.chan_a, "chanB": CAR.chan_b,
                         "blocked": CAR.blocked, "pairing": CAR.pairing,
                         "person": [CAR.person_x, CAR.person_y],
                         "obstacles": OBSTACLES, "events": CAR.events, "trail": CAR.trail, "autoWalk": CAR.auto_walk,
                         "F": f, "B": b, "L": l, "R": r}
            self.send_body(json.dumps(state), "application/json")
        elif u.path == "/sim/person":
            with CAR.lock:
                CAR.person_x = float(q.get("x", CAR.person_x))
                CAR.person_y = float(q.get("y", CAR.person_y))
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
            except (BrokenPipeError, ConnectionResetError):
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
    print(f"Simulator:  http://127.0.0.1:{args.port}/")
    print(f"Dashboard:  http://127.0.0.1:{args.port}/dashboard")
    print("Follow script against simulator:")
    print(f"  py person_follow.py --car http://127.0.0.1:{args.port} "
          f"--stream http://127.0.0.1:{args.port}/stream")
    ThreadingHTTPServer(("127.0.0.1", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
