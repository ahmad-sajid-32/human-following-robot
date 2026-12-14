#!/usr/bin/env python3
"""Labelled diagrams for the Human Following Robot (Cybertruck mecanum build)."""
from PIL import Image, ImageDraw, ImageFont
import math, os

OUT = os.path.dirname(os.path.abspath(__file__))
S = 2  # supersample
def F(sz, bold=False):
    p = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    return ImageFont.truetype(p, sz * S)

INK    = (30, 34, 40)
MUTED  = (95, 105, 115)
BG     = (248, 249, 251)
PANEL  = (255, 255, 255)
BLUE   = (37, 99, 235)
TEAL   = (13, 148, 136)
RED    = (220, 38, 38)
AMBER  = (217, 119, 6)
GREY   = (148, 163, 184)
DARK   = (51, 65, 85)

def canvas(w, h):
    img = Image.new("RGB", (w * S, h * S), BG)
    return img, ImageDraw.Draw(img)

def rr(d, box, r, **kw):
    d.rounded_rectangle([box[0]*S, box[1]*S, box[2]*S, box[3]*S], radius=r*S, **kw)

def rect(d, box, **kw):
    d.rectangle([box[0]*S, box[1]*S, box[2]*S, box[3]*S], **kw)

def line(d, pts, fill=INK, w=2):
    d.line([(x*S, y*S) for x, y in pts], fill=fill, width=w*S)

def txt(d, xy, s, font, fill=INK, anchor="la"):
    d.text((xy[0]*S, xy[1]*S), s, font=font, fill=fill, anchor=anchor)

def dot(d, xy, r, fill):
    d.ellipse([(xy[0]-r)*S, (xy[1]-r)*S, (xy[0]+r)*S, (xy[1]+r)*S], fill=fill)

def arrow(d, p1, p2, fill=INK, w=3):
    line(d, [p1, p2], fill=fill, w=w)
    ang = math.atan2(p2[1]-p1[1], p2[0]-p1[0])
    for da in (2.6, -2.6):
        q = (p2[0] + 14*math.cos(ang+da), p2[1] + 14*math.sin(ang+da))
        line(d, [p2, q], fill=fill, w=w)

def callout(d, label, sub, label_xy, target, side="left", color=BLUE):
    """Label text with a leader line ending in a dot on the target."""
    dot(d, target, 6, color)
    elbow = (target[0] + (-26 if side == "left" else 26), target[1])
    line(d, [target, elbow, (label_xy[0] + (150 if side == "left" else -6), label_xy[1] + 10)], fill=color, w=2)
    txt(d, label_xy, label, F(21, True), fill=INK, anchor="la" if side == "left" else "ra")
    if sub:
        txt(d, (label_xy[0], label_xy[1] + 28), sub, F(17), fill=MUTED, anchor="la" if side == "left" else "ra")

def title_block(d, w, title, sub):
    rect(d, (0, 0, w, 92), fill=(17, 24, 39))
    txt(d, (36, 18), title, F(30, True), fill=(255, 255, 255))
    txt(d, (36, 56), sub, F(18), fill=(191, 203, 220))

def footer(d, w, h, s):
    txt(d, (w/2, h - 34), s, F(16), fill=MUTED, anchor="ma")

# ============================================================ DIAGRAM 1
def diagram1():
    W, H = 1800, 1240
    img, d = canvas(W, H)
    title_block(d, W, "DIAGRAM 1 — THE FINISHED ROBOT (EXTERIOR)", "Human Following Robot  •  Cybertruck body, Mecanum wheels, ESP32-CAM + 5× HC-SR04")

    # ---- Side view (left half) ----
    txt(d, (60, 118), "SIDE VIEW", F(20, True), fill=BLUE)
    # ground
    line(d, [(60, 560), (1020, 560)], fill=GREY, w=3)
    # Cybertruck-ish angular profile, front on the right
    body = [(150, 470), (150, 330), (330, 315), (520, 200), (760, 205), (905, 330), (950, 360), (950, 470), (880, 470), (880, 505), (700, 505), (700, 470), (330, 470), (330, 505), (210, 505), (210, 470)]
    d.polygon([(x*S, y*S) for x, y in body], fill=(226, 232, 240), outline=INK)
    line(d, body + [body[0]], fill=INK, w=3)
    # window
    d.polygon([(560*S, 225*S), (735*S, 228*S), (830*S, 320*S), (620*S, 320*S)], fill=(186, 220, 245), outline=INK)
    # front sensor block + camera on the nose (right)
    rr(d, (928, 372, 968, 452), 6, fill=BLUE, outline=INK)
    dot(d, (948, 348), 13, TEAL); rr(d, (932, 330, 964, 366), 6, outline=INK, fill=(204, 251, 241))
    # wheels (mecanum)
    for cx in (270, 790):
        d.ellipse([(cx-58)*S, (447)*S, (cx+58)*S, (563)*S], fill=DARK, outline=INK, width=3*S)
        for a in range(0, 360, 45):
            x1 = cx + 14*math.cos(math.radians(a)); y1 = 505 + 14*math.sin(math.radians(a))
            x2 = cx + 48*math.cos(math.radians(a)); y2 = 505 + 48*math.sin(math.radians(a))
            line(d, [(x1, y1), (x2, y2)], fill=GREY, w=5)
    # switch + LED on body side
    rr(d, (600, 400, 636, 428), 5, fill=RED, outline=INK)
    dot(d, (660, 414), 8, BLUE)
    # side ultrasonic sensor (eyes through holes in the body side)
    rr(d, (420, 385, 520, 445), 8, fill=(219, 234, 254), outline=INK, width=2)
    dot(d, (448, 415), 15, DARK); dot(d, (492, 415), 15, DARK)
    # shell split line
    line(d, [(160, 300), (940, 300)], fill=MUTED, w=2)

    callout(d, "ESP32-CAM", "person detection, front window", (560, 130), (948, 340), side="left", color=TEAL)
    # bottom callouts in a clean 2 x 2 grid (no overlaps)
    callout(d, "Power switch + status LED", "reachable on the body side", (60, 615), (618, 414), side="left", color=RED)
    callout(d, "3× HC-SR04 ultrasonic", "in front openings — fully exposed", (560, 615), (948, 415), side="left", color=BLUE)
    callout(d, "Mecanum wheels ×4", "forward / turn / strafe sideways", (60, 725), (270, 520), side="left", color=DARK)
    callout(d, "Side HC-SR04 ×2 (1 per side)", "eyes through body holes — strafe safety", (330, 835), (470, 415), side="left", color=BLUE)
    callout(d, "Removable top shell", "cut shell only — never the chassis", (560, 725), (430, 302), side="left", color=MUTED)
    txt(d, (60, 925), "Electronics live INSIDE the body (see Diagram 2).  5 sensors total: 3 front + 2 side.", F(18), fill=MUTED)

    # ---- Front view (right side) ----
    txt(d, (1120, 118), "FRONT VIEW — SENSOR BAR", F(20, True), fill=BLUE)
    rr(d, (1180, 200, 1720, 520), 26, fill=(226, 232, 240), outline=INK, width=3)
    # camera centre top
    rr(d, (1395, 235, 1505, 315), 10, fill=(204, 251, 241), outline=INK, width=2)
    dot(d, (1450, 275), 20, TEAL); dot(d, (1450, 275), 9, INK)
    txt(d, (1450, 330), "ESP32-CAM", F(18, True), anchor="ma")
    # three sensors
    for i, (cx, name) in enumerate([(1275, "LEFT ~35°"), (1450, "FRONT"), (1625, "RIGHT ~35°")]):
        rr(d, (cx-72, 375, cx+72, 465), 10, fill=(219, 234, 254), outline=INK, width=2)
        dot(d, (cx-30, 420), 21, DARK); dot(d, (cx+30, 420), 21, DARK)
        txt(d, (cx, 478), name, F(17, True), fill=INK, anchor="ma")
    # FOV cone
    d.polygon([(1450*S, 545*S), (1260*S, 730*S), (1640*S, 730*S)], fill=(204, 251, 241))
    line(d, [(1450, 545), (1260, 730)], fill=TEAL, w=2); line(d, [(1450, 545), (1640, 730)], fill=TEAL, w=2)
    txt(d, (1450, 742), "camera field of view", F(17), fill=TEAL, anchor="ma")
    # distance bands
    txt(d, (1120, 800), "DISTANCE BANDS (front sensor)", F(20, True), fill=BLUE)
    bands = [("< 12 cm", "REVERSE — too close", RED), ("12–25 cm", "STOP — target reached", AMBER), ("25–90 cm", "FOLLOW — move toward person", TEAL), ("> 90 cm / none", "STOP — never follow objects", MUTED)]
    y = 842
    for a, b, c in bands:
        rr(d, (1120, y, 1360, y+44), 8, fill=c)
        txt(d, (1240, y+9), a, F(19, True), fill=(255, 255, 255), anchor="ma")
        txt(d, (1380, y+10), b, F(19), fill=INK)
        y += 58
    footer(d, W, H, "Concept target for the build — Build Plan v3, §5/§9. Not to scale.")
    img.save(os.path.join(OUT, "diagram-1-exterior.png"))

# ============================================================ DIAGRAM 2
def diagram2():
    W, H = 1800, 1240
    img, d = canvas(W, H)
    title_block(d, W, "DIAGRAM 2 — INSIDE THE BODY (TOP VIEW)", "Layout after the interior is removed  •  FRONT of car at the top")
    # body outline
    rr(d, (330, 150, 1470, 1060), 60, fill=PANEL, outline=INK, width=4)
    txt(d, (900, 168), "▲  FRONT", F(22, True), anchor="ma")
    # wheels + motors at corners
    for (x, y, name) in [(215, 215, "FL motor"), (1470, 215, "FR motor"), (215, 880, "BL motor"), (1470, 880, "BR motor")]:
        rr(d, (x, y, x+115, y+115), 16, fill=DARK)
        for a in range(0, 360, 45):
            cx, cy = x+57, y+57
            line(d, [(cx + 12*math.cos(math.radians(a)), cy + 12*math.sin(math.radians(a))), (cx + 44*math.cos(math.radians(a)), cy + 44*math.sin(math.radians(a)))], fill=GREY, w=5)
        txt(d, (x+57, y+128), name, F(18, True), anchor="ma")
    # sensor bar
    rr(d, (520, 205, 1280, 285), 12, fill=(219, 234, 254), outline=BLUE, width=3)
    txt(d, (900, 218), "SENSOR BAR — 3× HC-SR04 (left / front / right)", F(20, True), anchor="ma", fill=BLUE)
    txt(d, (900, 250), "faces sit in cut openings, fully exposed", F(16), anchor="ma", fill=MUTED)
    # camera
    rr(d, (810, 300, 990, 380), 12, fill=(204, 251, 241), outline=TEAL, width=3)
    dot(d, (900, 330), 15, TEAL)
    txt(d, (900, 348), "ESP32-CAM", F(19, True), anchor="ma")
    # L298N drivers
    for (x, name, sub) in [(420, "L298N #1", "front motors FL + FR"), (1150, "L298N #2", "back motors BL + BR")]:
        rr(d, (x, 430, x+230, 560), 12, fill=(254, 226, 226), outline=RED, width=3)
        txt(d, (x+115, 462), name, F(21, True), anchor="ma", fill=RED)
        txt(d, (x+115, 496), sub, F(16), anchor="ma", fill=MUTED)
        txt(d, (x+115, 522), "heatsink up — needs air", F(15), anchor="ma", fill=MUTED)
    # UNO centre
    rr(d, (690, 430, 1110, 620), 12, fill=(219, 234, 254), outline=BLUE, width=3)
    txt(d, (900, 470), "ARDUINO UNO", F(26, True), anchor="ma", fill=BLUE)
    txt(d, (900, 512), "decision logic + motor control", F(17), anchor="ma", fill=MUTED)
    txt(d, (900, 545), "USB reachable for uploading code", F(16), anchor="ma", fill=MUTED)
    # mini perfboard + level converter + buck
    rr(d, (420, 640, 760, 740), 12, fill=(254, 243, 199), outline=AMBER, width=2)
    txt(d, (590, 668), "Mini perfboard", F(19, True), anchor="ma")
    txt(d, (590, 700), "5 V / GND rails (no big breadboard)", F(15), anchor="ma", fill=MUTED)
    rr(d, (800, 640, 1080, 740), 12, fill=(254, 243, 199), outline=AMBER, width=2)
    txt(d, (940, 668), "Level converter", F(19, True), anchor="ma")
    txt(d, (940, 700), "UNO 5 V  ↔  ESP32 3.3 V serial", F(15), anchor="ma", fill=MUTED)
    rr(d, (1120, 640, 1380, 740), 12, fill=(254, 243, 199), outline=AMBER, width=2)
    txt(d, (1250, 668), "5 V buck converter", F(19, True), anchor="ma")
    txt(d, (1250, 700), "camera's own power rail", F(15), anchor="ma", fill=MUTED)
    # battery
    rr(d, (620, 800, 1180, 960), 14, fill=(226, 232, 240), outline=INK, width=3)
    txt(d, (900, 838), "BATTERY PACK — 2× 18650 (7.4 V)", F(23, True), anchor="ma")
    txt(d, (900, 878), "low + central for balance  •  main switch on the pack lead", F(17), anchor="ma", fill=MUTED)
    txt(d, (900, 912), "common ground for EVERYTHING", F(17, True), anchor="ma", fill=RED)
    # wiring hints
    line(d, [(650, 495), (690, 495)], fill=RED, w=4); line(d, [(1150, 495), (1110, 495)], fill=RED, w=4)
    line(d, [(900, 620), (900, 800)], fill=INK, w=3)
    line(d, [(900, 380), (900, 430)], fill=TEAL, w=3)
    footer(d, W, H, "Dry-fit everything with tape before fixing anything — Build Plan v3, §9. Not to scale.")
    img.save(os.path.join(OUT, "diagram-2-internal-layout.png"))

# ============================================================ DIAGRAM 3
def diagram3():
    W, H = 1800, 1240
    img, d = canvas(W, H)
    title_block(d, W, "DIAGRAM 3 — SYSTEM & WIRING BLOCK DIAGRAM", "Camera decides WHAT and WHERE  •  Ultrasonics decide HOW FAR and keep it safe  •  UNO drives the motors")

    def box(x, y, w, h, title_, lines_, edge, fillc):
        rr(d, (x, y, x+w, y+h), 14, fill=fillc, outline=edge, width=3)
        txt(d, (x+w/2, y+16), title_, F(23, True), anchor="ma", fill=edge)
        for i, s in enumerate(lines_):
            txt(d, (x+w/2, y+58+i*27), s, F(17), anchor="ma", fill=INK)

    # inputs
    box(60, 200, 400, 150, "PERSON", ["stands / walks in front", "of the robot"], TEAL, (240, 253, 250))
    box(60, 430, 400, 170, "ESP32-CAM", ["person detection", "bounding box → L / C / R", "sends:  P,L  •  P,C  •  P,R  •  N"], TEAL, (204, 251, 241))
    box(60, 700, 400, 170, "5× HC-SR04", ["distance in cm", "3 front (sequential groups)", "2 side — strafe safety", "paired Trig, Echo ×5 (plan §10)"], BLUE, (219, 234, 254))
    # UNO centre
    box(640, 400, 520, 300, "ARDUINO UNO", ["fusion logic, in order:", "1. front < 12 cm → REVERSE", "2. 12–25 cm → STOP (reached)", "3. camera direction → move", "4. no person → STOP", "", "motor pins D2–D9, speed PWM D11", "camera serial D0/D1 (9600 baud)"], INK, PANEL)
    # drivers + motors
    box(1340, 380, 400, 150, "L298N #1 + #2", ["two drivers, one per", "motor pair (front / back)"], RED, (254, 226, 226))
    box(1340, 620, 400, 170, "4× MECANUM MOTORS", ["FL • FR • BL • BR", "forward / backward", "rotate / strafe sideways"], DARK, (226, 232, 240))
    # power
    box(640, 820, 520, 210, "POWER — 2× 18650 (7.4 V)", ["main switch → L298N ×2 (motors)", "→ UNO VIN", "→ 5 V buck (≥2 A) → ESP32-CAM", "+ 470–1000 µF capacitor at camera", "COMMON GROUND everywhere"], AMBER, (254, 243, 199))

    arrow(d, (460, 510), (640, 510), fill=TEAL)            # cam -> uno
    txt(d, (550, 470), "serial", F(16), fill=TEAL, anchor="ma")
    arrow(d, (460, 785), (640, 640), fill=BLUE)            # us -> uno
    txt(d, (520, 730), "distance", F(16), fill=BLUE, anchor="ma")
    line(d, [(260, 350), (260, 430)], fill=TEAL, w=3); arrow(d, (260, 428), (260, 432), fill=TEAL)
    arrow(d, (1160, 470), (1340, 460), fill=RED)           # uno -> drivers
    txt(d, (1250, 425), "D2–D9 + D11", F(16), fill=RED, anchor="ma")
    arrow(d, (1540, 530), (1540, 620), fill=DARK)          # drivers -> motors
    # power feeds
    arrow(d, (1160, 900), (1500, 800), fill=AMBER)         # to motors
    txt(d, (1480, 830), "7.4 V", F(16), fill=AMBER, anchor="ma")
    arrow(d, (900, 820), (900, 705), fill=AMBER)           # to UNO
    footer(d, W, H, "Full pin map + movement table: Build Plan v3, §3–§4.  Camera power NEVER comes from the UNO or an L298N 5 V pin.")
    img.save(os.path.join(OUT, "diagram-3-system.png"))

diagram1(); diagram2(); diagram3()
print("done:", sorted(f for f in os.listdir(OUT) if f.startswith("diagram-")))
