# Human Following Robot — Build Plan v3: Cybertruck Mecanum Chassis

**Decision (Ahmad, 21 Nov 2026):** Build on the black Cybertruck-style RC car with 4× Mecanum wheels, instead of the 2WD BO-motor kit in the submitted proposal.
**Supersedes:** chassis / motor sections of v2. Everything in v2 about ESP32-CAM fusion, power and detection still applies.
**Status:** Do NOT gut the car until the 3 pre-gut tests in §1 pass.

---

## 1. Pre-gut tests — do these first, car still intact (30 minutes)

Once wires are cut, there is no easy way back. These tests decide whether the mecanum plan actually works.

### Test A — Wheel / motor mapping (with the stock remote)
Lift the car (on a box, all 4 wheels free). For each remote command — Forward, Backward, Left, Right, and any strafe/drift buttons — note which wheels spin and in which direction. Fill this table:

| Remote command | Front-Left | Front-Right | Back-Left | Back-Right |
|---|---|---|---|---|
| Forward | | | | |
| Backward | | | | |
| Turn left | | | | |
| Turn right | | | | |
| Strafe / drift (if any) | | | | |

**What we are checking:** Are there really **4 independent motors** (one per wheel)?
- ✅ 4 motors, wheels can spin independently → full mecanum plan below works.
- ❌ Only 2 motors (e.g. one per axle, wheels on an axle always spin together) → true strafing is mechanically impossible; the car fakes drift some other way. **Stop and report back** — the wiring plan changes to 1× L298N paired-axle drive and "mecanum" claims must be dropped from the report.

### Test B — Payload test
Tape a **~600 g** weight on top of the car (a water bottle / books ≈ the weight of UNO + 2× L298N + ESP32-CAM + sensor bar + 18650 pack + deck plate). Drive it with the remote on a flat floor.
- ✅ Drives, turns and strafes normally → toy motors have enough torque.
- ❌ Slows badly, stalls or the wheels slip → the stock motors cannot carry the robot. **Stop and report back** before cutting anything.

### Test C — Battery / voltage identification
Open the battery compartment (photo of the underside shows the large centre cover, switch, and a "2.4G" label). Note: AA cells ×? or a rechargeable pack? What voltage is printed?
- This decides whether the stock pack can be reused for motors or whether everything runs from the external 2× 18650 pack (the default plan — assume external until Test C says otherwise).

**Also:** Tell supervisor Riaz ul Amin about two changes from the submitted proposal — ESP32-CAM added, and 2-wheel chassis → 4-wheel mecanum Cybertruck — and get a verbal OK *before* the demo, so the final robot differing from the approved proposal is not a viva surprise.

---

## 2. What changes vs the 2WD plan

| Item | v2 (2WD kit) | v3 (Mecanum Cybertruck) |
|---|---|---|
| Motors | 2× BO motors | 4× stock toy motors (FL, FR, BL, BR) |
| Motor driver | 1× L298N | **2× L298N — a second one must be bought (Rs 500–800)** |
| Caster wheel | Needed | **Not needed** — 4 wheels, delete from shopping list |
| BO motors / yellow wheels | Used | Not used — keep as spares / backup chassis |
| Chassis | Acrylic plate | Cybertruck shell + a flat **equipment deck plate** mounted on top (see §5) |
| Movement | Forward / back / turn | Forward / back / turn **+ strafe left/right + diagonal** |
| Remote | — | Stock remote + PCB are removed and **stored, not thrown away** (revert path) |

---

## 3. Pin budget — how this fits on one UNO

Full per-wheel PWM (4 PWM + 8 direction pins) does **not** fit on a UNO alongside 3 ultrasonics + ESP32 serial. The v3 solution:

- **All wheels share one PWM speed line.** Every ENA/ENB pin on both L298Ns is wired to a single UNO PWM pin. Mecanum primitives use the same speed on all 4 wheels anyway, so nothing practical is lost.
- **Trade-off to state honestly:** no per-wheel speed trim. If one motor is naturally faster, the robot may drift slightly — fixed by swapping/trimming in testing, or by upgrading to a Mega 2560 later (optional, not required).

### Pin map v3

| Function | UNO pin |
|---|---|
| L298N #1 (front motors) IN1, IN2 — Front-Left | D2, D3 |
| L298N #1 IN3, IN4 — Front-Right | D4, D5 |
| L298N #2 (back motors) IN1, IN2 — Back-Left | D6, D7 |
| L298N #2 IN3, IN4 — Back-Right | D8, D9 |
| **Common speed PWM** → all ENA + ENB (both drivers, jumpers removed) | **D11** |
| Spare (status LED / buzzer) | D10 |
| Front HC-SR04 Trig / Echo | D12 / D13 |
| Left HC-SR04 Trig / Echo | A0 / A1 |
| Right HC-SR04 Trig / Echo | A2 / A3 |
| ESP32-CAM serial (SoftwareSerial, 9600 baud) RX / TX | A4 / A5 |
| USB Serial (debugging) | D0 / D1 — keep free |

Analog pins A0–A5 work as digital pins on the UNO — that is what makes this fit.
Level converter still required between UNO and ESP32-CAM (5 V ↔ 3.3 V), as in v2.

---

## 4. Mecanum movement table

Direction per wheel (F = forward, R = reverse). Assumes the common "X" roller configuration visible in the photos.

| Movement | FL | FR | BL | BR |
|---|---|---|---|---|
| Forward | F | F | F | F |
| Backward | R | R | R | R |
| Rotate right (clockwise) | F | R | F | R |
| Rotate left | R | F | R | F |
| **Strafe right** | F | R | R | F |
| **Strafe left** | R | F | F | R |
| Diagonal forward-right | F | stop | stop | F |
| Diagonal forward-left | stop | F | F | stop |

If strafing comes out reversed on the real car (roller orientation is the "O" type, or a motor is wired reversed), flip that row's signs — Test A + a first strafe test on the floor will confirm. Label every motor wire FL/FR/BL/BR with tape **before** disconnecting the stock PCB.

### Following logic, mecanum edition
Fusion rules from v2 stay, with one upgrade:
- Person in **centre**, far → Forward
- Person **slightly** off-centre → **Strafe** toward them (robot re-centres without changing heading — smooth, and a strong demo moment)
- Person **far** left/right → **Rotate** toward them, then forward
- Person centre, 20–40 cm (front ultrasonic) → Stop
- Any sensor < 10 cm → Backward; camera = no person → Stop (never follow a chair)

---

## 5. Mounting — the equipment deck

The Cybertruck body is sloped and closed, so nothing mounts on it directly.
- Cut/buy one flat acrylic or plywood plate (~car length × width) and fix it on top over the bed/roof with screws into the shell or strong double tape + cable ties. All electronics live on this deck: UNO, 2× L298N, breadboard/power rails, 18650 pack, ESP32-CAM at the front edge.
- **Sensor bar:** 3× HC-SR04 across the front will be **wider than the car body** (each sensor is ~45 mm wide). Mount them on a front bar/plate extending slightly beyond the body width, at bumper height, angled: front sensor straight, left/right sensors angled ~30–45° outward.
- ESP32-CAM sits centre, above the front sensor, tilted slightly up — it must see a standing/walking person's body at 0.5–2 m, not the floor.
- Keep the deck removable (screws, not glue) — you will rewire underneath it repeatedly during testing.

## 6. Power (unchanged principle, bigger load)

- 2× 18650 in series (7.4 V) → both L298Ns (motor power) and UNO VIN.
- **Separate 5 V buck (≥2 A) from the same pack → ESP32-CAM**, + 470–1000 µF capacitor at the camera. Four motors starting together make *more* electrical noise than two — the separate camera rail matters even more in v3.
- Common ground everywhere. Main power switch on the battery line, reachable — as promised in the proposal's safety section.
- L298N 5 V-regulator jumper: with 7.4 V input you may use one driver's 5 V output for logic, but do **not** power the ESP32-CAM from it.

## 7. Revised shopping list (delta from inventory, 21 Nov)

| Buy | Why |
|---|---|
| **L298N ×1 more** | 4 motors need 2 drivers |
| 18650 cells ×2 + check holder type | No cells seen in photos |
| 5 V buck converter ≥2 A | ESP32-CAM rail |
| Logic level converter | UNO ↔ ESP32-CAM serial |
| Capacitor 470–1000 µF | Camera rail smoothing |
| Deck plate + screws/standoffs + sensor bar material | Mounting (§5) |
| Power switch | Safety / proposal requirement |
| ~~Caster wheel~~ | **Removed — not needed on 4 wheels** |

Revised total estimate: v2 total (~Rs 12,050–17,550) **+ ~Rs 500–800** for the second L298N, minus the caster wheel — call it **~Rs 12,400–18,000**, to be confirmed with real receipts.

## 8. Build order (after §1 tests pass)

1. UNO basics: Blink, Serial, CH340 driver if needed.
2. Label + photograph stock wiring → remove stock PCB and battery (store both with the remote).
3. Wire L298N #1 + front motors only → test forward/back/rotate with wheels lifted.
4. Add L298N #2 + back motors → test all 8 movements from the table in §4, fix any reversed motor by swapping its two wires.
5. Deck + sensor bar → 3 ultrasonics, tested one at a time, then sequentially in code.
6. Fusion logic (v2 §4 rules, mecanum edition above) on ultrasonics alone → following demo v1.
7. ESP32-CAM alone (CameraWebServer) → serial link with dummy messages → full fusion demo v2.

## 9. Body modification — internal mounting variant (Ahmad's approach, 21 Nov 2026)

Ahmad's plan: modify the car's body structure itself so the UNO, sensors and ESP32-CAM fit *inside* the car, then wire everything internally. **Verdict: yes, possible** — and cleaner-looking than the top deck in §5. Rules that make it work:

**Cut the top shell, not the bottom chassis.** The underside plate holds the motors, axles and battery bay — cutting it weakens the drive. The upper Cybertruck shell is cosmetic: it can be opened up, the model interior (seats/dashboard plastic visible in the side photo) can be removed to free a large cavity, and openings can be cut in it without affecting driving.

**Fit check (board sizes vs cavity — measure the cavity once the shell is off):**
| Board | Size |
|---|---|
| Arduino UNO | 69 × 53 mm |
| L298N (each, incl. heatsink height ~29 mm) | 43 × 43 mm |
| ESP32-CAM | 40 × 27 mm |
| HC-SR04 (each) | 45 × 20 mm |
| Battery holder 2×18650 | ~75 × 40 mm |
| Full breadboard GL No.12 | **~165 × 55 mm — the problem item** |

The full-size breadboard eats most of the cavity. For an internal build, drop it: wire power through the L298N terminals + a mini breadboard (~83 × 55 mm) or a small perfboard for the 5 V/GND rails.

**Non-negotiables for internal mounting:**
1. **Sensors and camera must see out.** HC-SR04 faces must sit in cut openings at the front, fully exposed (plastic in front of them = false echoes). ESP32-CAM lens needs a front opening/window, tilted slightly up, with nothing in its field of view. Left/right ultrasonics can angle out through the front corners.
2. **Air for the L298Ns.** Two drivers + ESP32 in a closed plastic shell get hot. Leave the shell's existing vents open / drill a few holes near the drivers; do not seal the body shut, and keep the top shell removable on screws for rewiring and cooling checks.
3. **Short, secured wiring.** Everything inside a moving, vibrating car: hot-glue or zip-tie wire runs, no loose jumpers crossing the motor/gearbox housings, keep signal wires away from motor wires where practical.
4. **Order of work:** shell off → interior out → motors labelled and stock PCB removed (Tests A–C first) → dry-fit all boards with tape → mark and cut sensor/camera openings → mount on standoffs/hot glue → wire → test with shell OFF → close shell → re-test (heat + sensor check).

**Terminology fix for the report:** the sensors in hand are **ultrasonic (HC-SR04)**, not infrared. IR obstacle sensors only detect presence at 2–30 cm, give no distance, and fail on dark surfaces/sunlight — they would be a downgrade and contradict the proposal. Stick with the HC-SR04s; do not write "infrared" in any project document.

## 10. Five-sensor layout (Ahmad's addition, 21 Nov 2026)

Ahmad has 5× HC-SR04 and wants: **3 on the front + 1 on each side**, boards inside the body, only the sensor "eyes" poking through holes in the shell. Verdict: **good idea, and the holes approach is the cleanest mounting of all** — with two engineering costs below.

**Why side sensors genuinely help this robot:** a mecanum robot can strafe *sideways* into things it never saw. Side sensors are the strafe safety check (don't strafe toward a side reading < 20 cm) and catch a person stepping around the side. This is a defensible design upgrade, not decoration — say exactly that in the report. The submitted proposal says 3 sensors; this change (like the chassis and camera) goes in the supervisor heads-up.

**Holes spec (measure your own board before drilling — clones vary slightly):**
- Each HC-SR04 has 2 transducers ("eyes"), ~16 mm diameter, centres ~26 mm apart. Per sensor: **two 16–17 mm holes** (or one 45 × 20 mm rectangular slot — round holes look cleaner).
- 5 sensors = 10 holes. Eyes sit flush or protruding ~1–2 mm; the board mounts inside against the shell (hot glue / small screws through the board's corner holes).
- Drill with tape over the area, slow speed, step drill or 16 mm hole saw; practise on a hidden spot first — this plastic cracks if forced. Front face width check: 3 boards side by side ≈ 135 mm + gaps; if the nose is narrower, wrap the left/right front sensors around the front corners (which also gives their ~35° angle for free).
- Side sensors: mid-body, same height as the front ones, clear of the wheel arches.

**The pin problem — 5 sensors do NOT fit the v3 pin map, and the fix:**
Naive wiring needs 10 sensor pins; total would be 21 vs the UNO's 18 usable. v3.1 solution (no new controller):
- **Paired triggers:** Trig pins drop from 5 to 3 by firing sensors in direction-safe pairs: Group A = Front-Centre alone; Group B = Front-Left + Right-Side; Group C = Front-Right + Left-Side. Paired sensors point away from each other, so firing them together causes no crosstalk; groups still fire sequentially (40–50 ms apart). Echo pins stay individual: 5.
- **ESP32-CAM moves to hardware Serial (D0/D1)** instead of SoftwareSerial A4/A5. Trade-off: unplug the camera's serial wires when uploading code, and no USB Serial Monitor while the camera is connected — debug all sensors first with the camera disconnected.
- New totals: motors D2–D9 (8) + common PWM D11 (1) + sensor Trig D10/D12/A0 (3) + Echo D13/A1/A2/A3/A4 (5) = 17, A5 spare. **It fits — exactly.**
- Full sweep ≈ 3 groups × ~60 ms ≈ 180 ms; code reads Front-Centre every loop and alternates the other groups, so forward safety stays fast.
- Alternative if the D0/D1 trade-off annoys in practice: Arduino Mega 2560 — every sensor gets its own pins and debugging stays normal. Optional upgrade, not required.

**Code impact:** `03_following_v1` gets a 5-sensor version (ask Muse when wiring starts): front logic unchanged, plus "if strafing/turning toward a side with side distance < 20 cm → stop".

## 11. Alternative architecture — hijack the car's own board (Ahmad's proposal, 21 Nov 2026)

**Idea:** Keep the car's stock PCB, stock battery cells and stock underside switch. The Arduino does not drive motors directly — it sends trigger signals *into* the stock board, and the stock board's own motor drivers execute them. The L298Ns would not be needed at all.

**Verdict: YES, possible — if the board passes inspection (§11.2).** This is a known technique ("hijacking the toy's H-bridge stage"). It is not guaranteed: it depends entirely on how that specific PCB is built, which we cannot know until it is opened and photographed.

### 11.1 Why this is attractive
- Stock drivers are already matched to the stock motors (correct voltage/current) — no L298N ~2 V drop, no overheating guesswork, no second L298N to buy.
- Stock battery + the red underside switch (visible in the underside photo) stay in service; the switch Ahmad pointed out is enough *for the motor side*.
- Less space used inside the body, less new wiring, motors keep their factory voltage — important because the stock cells may be a low-voltage pack (e.g. 3.7 V Li or AA cells) that the L298N + 7.4 V plan would have over/under-driven.
- Ahmad confirms (21 Nov) the car has cells in it and works properly in stock form.

### 11.2 The one thing that decides it — board inspection
Inside the car there are two possible board types:
- ✅ **Separate driver stage:** a receiver/control chip *plus* identifiable motor-driver chips (e.g. MX1508, L9110, TC1508-style) or transistor H-bridges with input resistors. The driver *input* pins can be found, the receiver's outputs to them can be disconnected (lift/cut at the series resistors), and Arduino signals can be injected there — ideally through **PC817 optocouplers or transistors**, because the board's logic may be 3.3 V while the UNO outputs 5 V, and injection must not let the receiver and Arduino drive the same node at once.
- ❌ **Blob chip (COB):** one black epoxy blob doing receiver + driving in a single sealed package, motors wired straight from it. There are **no input pins to inject into** — this architecture is then impossible, and the build falls back to the L298N plan (§3) with the board removed. No way to know from outside; the underside photo cannot tell us.

Also still to confirm from Test A (§1): how many independent driver channels the board has. If it drives only 2 channels (axle pairs), Arduino injection inherits exactly that limit — injection cannot create channels the board does not have.

### 11.3 Power reality check
- If the Arduino + 5× HC-SR04 + ESP32-CAM also run from the stock cells: toy packs are small (often ~500–1200 mAh, low discharge rate). ESP32-CAM alone pulls 180–310 mA peaks; expect voltage sag and short runtime, and brown-out resets when motors + camera peak together.
- Safer split (recommended if this architecture is chosen): stock cells power **motors + stock board only** (stock switch controls them); a separate 18650 pack powers UNO/sensors/camera (its own small switch). Optocouplers between Arduino and board also isolate the two power domains cleanly — no common-ground noise from the motors reaching the camera.
- If the stock pack turns out to be 4× AA (6 V) or a 7.4 V pack in good health, a single-battery build can be re-evaluated with real numbers.

### 11.3b Inspection result (3 Dec 2026, from Ahmad's photos of the opened car)
- ✅ **No blob chip.** The board (marked **HB-ZD-3R**) carries **three discrete SOIC-20 ICs**. The middle chip sits next to a crystal → it is the 2.4 GHz receiver/controller. The two flanking chips are, by position and the motor solder pads at the board edges, almost certainly **dual H-bridge motor drivers — one chip per axle pair, 2 motors each → 4 motor channels**. This is exactly the board type where injection (§11) can work.
- ✅ **4 separate motors confirmed** visually (2 front gearboxes, 2 rear), each with its own wire pair to the board.
- ⚠️ **Chip part numbers are NOT readable** in the photos (tops look unmarked / faint). Without a datasheet, injection points must be found by **live probing**: car powered, wheels free, remote held in a command, multimeter on the driver chips' pins to find which pins change state per command. That map replaces the datasheet.
- ⚠️ **Battery still not identified.** A small board in the top shell is marked **HB-USB1** (USB charging board, red/black to the main board) → the car is USB-rechargeable, so the pack is almost certainly a **3.7 V Li-ion cell/pack** inside the chassis belly (not visible in the photos). Implications: stock motors are low-voltage parts (the 7.4 V L298N plan would have over-driven them — another point for this architecture), and the electronics still get their own pack per §11.3. Ahmad to photo the cell + label via the underside door.
- ✅ **ESP32-CAM arrived (3 Dec 2026)** — Ai-Thinker-style board. Two open checks from its photo: the OV2640 camera ribbon was **not** plugged into the FPC connector in the photo (confirm the camera module is in the package), and no ESP32-CAM-MB programmer base was visible (confirm, else FTDI needed).
- **Clear close-up received and annotated (3 Dec 2026)** — `images/pcb-annotated-connections.png` marks, on Ahmad's own photo: ① top driver chip, ③ bottom driver chip, ② middle controller (16.000 MHz crystal beside it confirms the role), ④/⑤ the driver **input pin rows — the rows facing the controller chip** (traces visibly run controller → these rows; motor outputs exit the opposite rows to the pads), ⑥ battery +/− wires (top right), ⑦ ANT pad, ⑧ C+/C− charging pads from the HB-USB1 board, ⑨ motor pads (top-left cluster + bottom clusters). Probing is now narrowed to the two yellow rows only: 4 pins per row should toggle with remote commands. First probing step: measure pack voltage across the ⑥ pads (≈4.2 V max = 1S Li-ion; ≈8.4 V = 2S; ≈6 V = AA pack) — this also settles Test C.

### 11.4 Inspection steps (before ANY soldering to the board)
1. Open the battery compartment → photo of the cells: type, count, any printed voltage/capacity. (This is Test C, still outstanding.)
2. Open the car (underside screws) → close-up photos of the PCB, **top and bottom**, chip markings readable. Send to Muse for identification.
3. If a multimeter is available and the driver stage is identified: with wheels free and remote driving the car, measure the voltage on a driver input pin (idle vs forward) — this gives the logic level the Arduino must reproduce.
4. Only after the injection points are identified on paper: disconnect receiver→driver link, inject one channel only, test that one motor under Arduino control, then scale to all channels.
**Do not solder blind.** A mistake on the only stock board ends the revert path and possibly the car.

### 11.5 What changes if this architecture is adopted
- Shopping list: delete 2nd L298N (and the 1st), add PC817 optocoupler module (4- or 8-channel) + possibly a boost/buck for the electronics pack.
- Pin map: Arduino outputs become one trigger line per driver input (same D2–D9 allocation works); speed control depends on whether the stock drivers accept PWM on their inputs — many toy drivers do; verify in Step 3 of §11.4 testing. If not, speed is fixed full — the mecanum table and following logic still work, tuning relies on short pulse bursts.
- Remote: once receiver outputs are cut, the remote no longer drives the car (keep it stored). A selector jumper (RC mode / Arduino mode) is possible but adds contention risk — decide only after inspection.
- Everything else (5-sensor layout §10, ESP32 fusion, body holes, step-by-step order) is unchanged; the Step 3 bench L298N test is replaced by the board-injection test.

---
*Prepared 21 Nov 2026, on Ahmad's chassis decision. Next action is §1 Tests A–C — results decide whether this plan proceeds as written.*
