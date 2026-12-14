# Human Following Robot — Inventory from photos, 21 Nov 2026

Checked from 10 photos sent by Ahmad.

## Confirmed in hand ✅

| Component | Qty seen | Notes |
|---|---|---|
| Arduino UNO (SMD clone) | 1 | Blue board, SMD ATmega328P, likely CH340 USB — install CH340 driver on Windows if the laptop does not detect it. Works identically to a DIP UNO for this project. |
| HC-SR04 ultrasonic sensor | 3 | 1 in hand + a bag of 3 visible (likely the same set, not 4). Pins labelled Vcc/Trig/Echo/Gnd. That is exactly the 3 the design needs — no spare, handle carefully. |
| L298N motor driver (ZX-040, red) | 1 | Front (heatsink, screw terminals) and back both photographed — same module, not two. Drives 2 DC motors. Check ENA/ENB jumper caps and 5V-regulator jumper are present before wiring. |
| Breadboard, full size (GL No.12) | 1 | Good for prototyping/power rails. Too loose for a moving final robot — secure or move final wiring off it (vibration shakes jumpers out). |
| Jumper wires (rainbow, M–F set) | 1 set | Visible M–F. You will also need M–M for breadboard work — check the box. |
| BO / TT gear motors (yellow) | At least 1, likely 2 | Visible in the parts box, with matching yellow wheels. |
| Wheels for BO motors (yellow) | At least 1–2 | In the parts box. |
| Battery holder | 1 | Black holder visible in the box — check if it is 2×18650 or 4×AA; that decides the battery purchase. |
| Parts box misc. | — | Acrylic plate / mounts partly visible. |

## The RC car — a separate decision ⚠️

| Item | What it is |
|---|---|
| Black Tesla Cybertruck-style RC car | 2.4 GHz toy, **4× Mecanum wheels**, built-in motors + receiver PCB, battery compartment in the base, ON/OFF switch |
| Blue/black remote | Paired to that car's stock PCB only. **It cannot talk to an Arduino** and gives no manual override for the robot unless the stock PCB is kept — which would block Arduino control. |

### Why NOT to build v1 on the Cybertruck chassis
1. **Motor count mismatch:** Mecanum drive needs 4 independently controlled motors. One L298N drives only 2. Proper mecanum = 2× L298N + 8 control pins, on top of 6 pins for 3 ultrasonics + 2 for ESP32 serial — the UNO pin budget breaks.
2. **Pairing motors left/right on one L298N kills mecanum:** Forward/back/turn sort-of work, but strafing (the whole point of Mecanum) is lost and the rollers scrub/fight.
3. **The proposal says 2-wheeled differential drive.** The BO-motor kit you already have matches the submitted proposal, the decision table, and the code. The Cybertruck does not.
4. **Mounting:** The sloped, closed Cybertruck body has almost no flat surface for 3 ultrasonics + ESP32-CAM + UNO + breadboard, and gutting it is irreversible.
5. Toy motors/gears inside are unknown voltage/current and not the BO motors in the parts list.

### Recommendation
- **Build on the standard 2WD kit (BO motors + acrylic chassis).** It matches the proposal exactly.
- **Keep the Cybertruck intact.** Options later: (a) Phase-2 advanced version with 2× L298N once v1 works, (b) only borrow its shell as a display cover if dimensions happen to fit — do not cut it up in Week 1–2.
- Do not count its remote, motors or battery as robot components in the report.

## Ordered / incoming 📦
- **ESP32-CAM — ordered 21 Nov 2026.** On arrival verify: (1) OV2640 camera ribbon is included and seated, (2) whether it came with the ESP32-CAM-MB USB programmer base — if not, you need an FTDI/USB-TTL programmer to flash it at all, (3) AI Thinker variant (most common; pin map in the build plan assumes it).

## Still missing / not seen in any photo ❌
| Item | Why it matters |
|---|---|
| Li-ion 18650 cells ×2 (or AA pack, per holder type) | Holder was photographed empty. No cells = no power test. |
| 5V buck converter ≥2A (separate ESP32-CAM rail) | Prevents ESP32-CAM brown-out resets when motors start. Not optional for v2. |
| Logic level converter 3.3V↔5V | UNO (5V) ↔ ESP32-CAM (3.3V) serial link. |
| 470–1000 µF capacitor | Across ESP32-CAM 5V/GND, with the buck above. |
| Caster / support wheel | 2WD chassis tips without it. |
| HC-SR04 mounting brackets ×3 | Or hot-glue / 3D-printed mounts — sensors must hold a fixed angle. |
| Power switch, screws/standoffs, double tape | Assembly + the safety switch promised in the proposal. |
| M–M jumper set (if not in box) | Breadboard work. |
| FTDI programmer | Only if the ESP32-CAM arrives without the MB base. |

## First tests — in this order, before full assembly
1. UNO: install CH340 driver if needed → upload Blink → then a Serial "hello" sketch.
2. Each HC-SR04 **one at a time**: Serial Monitor distances at 10 / 20 / 40 cm against a book. Note any sensor that reads 0 or jumps — you have no spare.
3. L298N + **one** BO motor only, wheels lifted, low duty first.
4. Only then: chassis assembly, all 3 sensors sequentially (30–50 ms gaps), full logic.
5. ESP32-CAM alone when it arrives: CameraWebServer example first, before any robot wiring.
