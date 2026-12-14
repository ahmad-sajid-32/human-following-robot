# Human Following Robot — Step-by-Step Implementation

Cybertruck Mecanum chassis + Arduino UNO + 3× HC-SR04 + 2× L298N + ESP32-CAM.
Work top to bottom. **Do not skip a ✅ gate** — each gate is a test that must pass before the next step. Most student robots die because everything was wired at once and nothing can be debugged.

Starter code for Steps 2, 6 and 8 is in the `code/` folder next to this file.

---

## STEP 0 — Prep (today, 30 min)
1. Tools ready: small Phillips screwdriver set, soldering iron + solder, wire cutter, hot glue gun, masking tape + marker (for labelling wires — critical), multimeter if available, laptop with Arduino IDE 2.x.
2. Install Arduino IDE → if the UNO is not detected, install the **CH340 driver** (your UNO is the SMD clone) and re-plug.
3. Buy/order the missing items if not done: **2nd L298N**, 2× 18650 cells (match your holder), 5 V buck converter ≥2 A, logic level converter, 470–1000 µF capacitor, mini breadboard, power switch.
4. Give supervisor Riaz ul Amin a heads-up: ESP32-CAM added + mecanum Cybertruck chassis instead of 2-wheel.
✅ Gate: laptop detects the UNO (port appears in Arduino IDE).

## STEP 1 — Test the car BEFORE touching it (car intact, remote in hand)
1. **Wheel map:** Put the car upside down / on a box, wheels free. Run Forward, Backward, Left, Right and any drift/strafe button on the remote. Write down which wheels spin and which way (table in Build Plan v3 §1).
2. **Payload:** Tape ~600 g (filled water bottle) on top. Drive it around the floor with the remote for 2 minutes — forward, turns, strafe.
3. **Battery:** Open the battery compartment, photograph it, note cell type/count and any printed voltage.
4. Send the wheel table + battery photo to Muse.
✅ Gate: 4 wheels spin independently AND the car drives fine with 600 g. **If either fails, stop — do not open the car; the plan changes.**

## STEP 2 — Bench-test the UNO + sensors (nothing in the car yet)
1. Upload Blink (Examples → Basics → Blink). LED blinks = board + IDE healthy.
2. Wire **one** HC-SR04 to the UNO on the breadboard: Vcc→5V, Gnd→GND, Trig→D12, Echo→D13.
3. Upload `code/01_sensor_test` and open Serial Monitor (9600). Hold a book at 10, 20, 40 cm — readings should match within ~1–2 cm.
4. Repeat for the other two sensors, one at a time (change nothing else). Note any faulty sensor — you have no spare.
✅ Gate: all 3 sensors read 10/20/40 cm correctly, one by one.

## STEP 3 — Bench-test a motor driver (learn the L298N safely)
1. On the bench (not the car): wire ONE L298N to the UNO with ONE yellow BO motor from your kit. Battery holder (2×18650) → L298N +12V/GND; UNO GND → L298N GND (common ground!).
2. IN1→D2, IN2→D3, remove the ENA jumper, ENA→D11.
3. Simple test: set IN1 HIGH / IN2 LOW and PWM 170 on D11 — motor spins one way; swap IN1/IN2 — spins the other way.
✅ Gate: one motor runs forward and reverse at controlled speed. Now you understand the driver before the car's motors are involved.

## STEP 4 — Open the car and modify the body
1. Photograph the underside, then remove the shell screws (keep screws in a cup). Lift the top shell off.
2. Photograph ALL internal wiring before disconnecting anything.
3. Tape-label every motor wire: **FL, FR, BL, BR** (+ / – if visible). Only then disconnect the stock PCB. Store the PCB, remote and stock battery together in a bag (your revert path).
4. Remove the model interior (seats/dashboard) to free the cavity.
5. **Dry fit:** place UNO, 2× L298N, battery holder, mini breadboard in the cavity with tape. Measure/confirm everything fits with the shell back on. L298N heatsinks are ~29 mm tall — check shell clearance.
6. Mark, then cut openings in the **top shell only** (never the bottom chassis plate): 3 sensor windows at the front, 1 camera window centre-front. Cut small, test-fit, enlarge — you can remove plastic, you can't add it back.
7. Drill a few vent holes near where the L298Ns will sit.
✅ Gate: shell closes over the dry-fitted boards, sensor/camera openings line up.

## STEP 5 — Mount and power (shell still off)
1. Fix boards with standoffs / hot glue / double tape: UNO where its USB port is reachable through a shell opening or with shell off, L298Ns near the motors they drive (driver 1 front, driver 2 back), battery holder low and central (weight balance).
2. Power wiring: 18650 pack + → main switch → L298N#1 +12V, L298N#2 +12V, UNO VIN. All GNDs joined: pack –, both drivers, UNO. 
3. ESP32 rail: pack → 5 V buck converter → ESP32-CAM 5V/GND, capacitor across camera 5V/GND. **Never power the camera from the UNO or an L298N 5V pin.**
✅ Gate: switch on → UNO power LED on, drivers' LEDs on, nothing gets hot in 60 seconds, no smell. Switch off.

## STEP 6 — Wire the 4 motors and prove mecanum movement
Pin map (Build Plan v3 §3):
- Driver 1: FL = IN1/IN2 → D2/D3 · FR = IN3/IN4 → D4/D5
- Driver 2: BL = IN1/IN2 → D6/D7 · BR = IN3/IN4 → D8/D9
- **All ENA/ENB (both drivers, jumpers removed) → D11** (common speed PWM)
1. Wire front motors only → upload `code/02_mecanum_test` → car on a box, wheels free → it runs each movement for 2 s with Serial labels: forward, backward, rotate L/R, strafe L/R.
2. If a wheel spins the wrong way for its label, swap that motor's two wires. Do not fix wiring errors in code.
3. Add back motors, repeat. Fix reversals the same way.
✅ Gate: on the box, every movement matches its Serial label — including both strafes.

## STEP 7 — Mount and wire the 3 ultrasonic sensors
1. Front sensor in the centre opening: Trig D12, Echo D13. Left sensor angled ~35° left: Trig A0, Echo A1. Right sensor angled ~35° right: Trig A2, Echo A3. (Analog pins work as digital.)
2. All Vcc → 5V rail, all GND → common ground.
3. Re-run `01_sensor_test` logic extended to 3 sensors (the v1 sketch in Step 8 prints all three) — trigger them **one at a time with 30–50 ms gaps** in code; never fire together.
✅ Gate: Serial shows three live distances; waving a hand left/centre/right changes the matching reading only.

## STEP 8 — Following v1: ultrasonics only (no camera yet)
1. Upload `code/03_following_v1_ultrasonic`. Wheels lifted first: hand at 30 cm front → "FORWARD"; hand left → turn/strafe left; hand at 10 cm → backward; no hand → stop.
2. Floor test in a clear area, switch in reach. Tune only two numbers in the code at first: `SPEED_PWM` (start 150–180) and the stop band (target stops at ~25 cm).
3. Run the proposal's 6 test cases and write the results down — this table goes in your final report.
✅ Gate: robot follows a slowly walking person, stops at ~25 cm, backs up if you step into it, stops when you step away.

## STEP 9 — ESP32-CAM on the bench (when it arrives)
1. Check the package: camera ribbon seated; if it has the **MB USB base**, clip it on — if not, wire an FTDI programmer (and hold GPIO0→GND while flashing).
2. Arduino IDE: install the ESP32 board package → Board: "AI Thinker ESP32-CAM" → upload the stock **CameraWebServer** example with your Wi-Fi name/password.
3. Open the stream address in a browser/phone on the same Wi-Fi — you should see live video.
✅ Gate: live camera stream works on the bench, before the camera goes anywhere near the car.

## STEP 10 — Connect camera to robot: person detection + fusion
1. Mount the ESP32-CAM in the front window, slight upward tilt. Power from its own buck rail (Step 5).
2. Serial link camera → UNO **through the level converter**: camera UART (GPIO12 TX / GPIO13 RX) → converter → UNO SoftwareSerial RX A4 / TX A5, 9600 baud. Common ground.
3. Detection path (hybrid, from Build Plan v2): first stream to a laptop running person detection (YOLO) and have it send one-letter results; then move detection onboard (Edge Impulse FOMO / ESP-DL) so the robot is autonomous. Either way the camera sends simple lines: `P,L` / `P,C` / `P,R` / `N` (person left/centre/right, or none).
4. Fusion code (v2 of the sketch — ask Muse for it when you reach this step): camera decides direction, ultrasonics keep distance and override for safety. Camera says "no person" → robot stops, even if a chair is in front of it.
5. Test the chair test: box at 30 cm → robot must NOT follow it. Person at 30 cm → follows.
✅ Gate: robot follows a person, ignores objects, in the actual room lighting.

## STEP 11 — Close up, full test, document
1. Final wiring tidy: zip-tie/hot-glue loose wires, nothing touching gearboxes, shell on with screws.
2. Heat check: run 5 minutes, open shell — drivers warm is fine, too-hot-to-touch is not.
3. Run the full 10-case test matrix (6 original + chair, strafe re-centre, walk-away follow, low light) and record pass/fail honestly — this becomes your Results chapter.
4. Photos + a demo video of: following, stopping distance, backing up, strafing to re-centre, ignoring a chair. Rehearse the demo twice before presentation day, batteries fully charged, spare 18650s in your bag.
✅ Gate: two full demo rehearsals pass back-to-back on one charge.

---
### If something fails mid-way
Stop at that gate and report exactly what you see (Serial output, photo, which wheel/sensor). One fault at a time — never rewire three things at once to "try". Every gate above was passed by the previous step's test, so a new fault is always in the step you just did.

*Prepared 21 Nov 2026. Companion files: BUILD-PLAN-v3-MECANUM.md (design + pin map), INVENTORY-2026-11-21.md (what you have / still need).*
