# Human Following Robot — Revised Build Plan (v2 with ESP32-CAM)

**Team:** M Arslan Ashraf (FA26-MSCSW-010), Humayoun Ali Babar (FA26-MSCSW-035), Sana Ullah (FA26-MSCSW-034), Ahmad Sajid (FA26-MSCSW-024)
**Supervisor:** Riaz ul Amin — Department of CS, University of Okara
**Base proposal:** Arduino UNO + 3x HC-SR04, October 2026
**Change in v2:** Add ESP32-CAM for human/object detection, so the robot follows a *person*, not any object.

---

## 1. Verdict on the original proposal

**Strengths**
- Clear, achievable scope for beginners; cheap, locally available parts.
- Sensible decision-table approach and a concrete 6-case testing plan.
- Safety section is present (switch, lifted-wheel test, polarity check).
- Honest limitations section — it admits the robot follows *any* object.

**Problems that must be fixed before building (not just in the report)**

1. **Budget contradiction:** Section 6 totals **Rs 9,050–12,750**, the Conclusion says **Rs 4,250–7,450**. One of them will be caught in viva. Use the Section 6 total.
2. **Following logic contradicts the objective:** Objective says "keep a safe distance of about 40 cm", but Rule 2 says move forward whenever front distance is *< 40 cm* — i.e. it drives *towards* a person already inside 40 cm, until < 5 cm, then reverses. That creates forward/back oscillation (hunting).
   - Fix: use a distance *band* — see §4.
3. **No PWM / speed control in wiring:** Only IN1–IN4 (D8–D11) are listed. ENA/ENB of the L298N are never connected, so speed is fixed full — yet "moderate speed" is a safety claim and PWM is listed as future scope. Connect ENA→D9? No — D9 is used by IN3 in the current map. Remap: use D5/D6 PWM pins for ENA/ENB and move the affected sensor pins (see §3).
4. **Ultrasonic crosstalk not addressed:** Firing 3x HC-SR04 at once / in rapid succession causes false echoes. Trigger them sequentially with 30–50 ms gaps.
5. **No caster wheel / support wheel** is listed for a 2-wheel chassis — it will drag or tip.
6. **L298N drop ignored:** L298N drops ~1.8–2 V, so 7.4 V battery delivers ~5.4–5.6 V to the motors. Acceptable for BO motors, but it explains slow/weak drive under load — note it, don't discover it in Week 5.
7. **No lost-target behaviour:** If the person steps out of the 40 cm window, the robot just stops (Rule 5). No search rotation. Acceptable for v1, must be stated as a limitation.
8. **Core limitation remains the viva risk:** Ultrasonic sensors cannot distinguish a person from a chair, wall or box. This is *exactly* what the ESP32-CAM addition fixes — it moves an item from "Future Scope §10" into the delivered project, which strengthens the proposal.

---

## 2. What the ESP32-CAM actually changes

| Question | Ultrasonic only (v1) | With ESP32-CAM (v2) |
|---|---|---|
| Is the target a person? | No — any object | Yes — person / no-person classification + bounding box |
| Where is the person? | Closest of 3 fixed directions | Continuous position: bounding-box centre (left / centre / right + how far left/right) |
| How far? | Accurate (HC-SR04) | Rough only (bounding-box size) — keep ultrasonic for distance |
| Failure mode | Soft clothes, angled surfaces | Low light, person facing away (if face model used), motion blur |
| Role in system | Everything | **Eyes / identification** |
| Role of ultrasonic in v2 | — | **Safety + distance** — overrides camera for collision |

**Design principle for v2: fusion, not replacement.**
Camera decides *what* and *which direction*. Ultrasonic decides *how far* and *stop / reverse*. Ultrasonic always wins on safety.

---

## 3. Revised architecture

```
        ┌─────────────────┐   UART (1-byte / line commands)   ┌─────────────────┐
        │   ESP32-CAM     │ ─────────────────────────────────▶ │   Arduino UNO   │
        │ (AI Thinker)    │   P=person-centre L=left R=right  │                 │
        │ Person detect   │   N=no person, + confidence       │  Decision logic │
        │ + bounding box  │                                   │  + motor control│
        └─────────────────┘                                   └────────┬────────┘
              ▲ 5V separate regulator                                  │ D8–D11 + PWM
              │                                                        ▼
        Common ground ◀──────────────────────────────────────  L298N → 2x BO motors
                                                                       ▲
                                          3x HC-SR04 ──▶ UNO ── safety override (<10 cm = reverse/stop)
                                          Battery 7.4V ──▶ L298N; separate 5V buck ──▶ ESP32-CAM
```

### Communication (keep it simple)
- ESP32-CAM → UNO over serial, one line per decision, e.g. `P,C,82` = Person, Centre, 82% confidence; `P,L,74`; `N,0,0`.
- UNO parses only the direction letter — robust, easy to debug on Serial Monitor, easy to explain in viva.
- **Level shifting is mandatory:** ESP32 is 3.3 V logic, UNO is 5 V. UNO TX → ESP32 RX needs a voltage divider / logic-level converter. ESP32 TX (3.3 V) → UNO RX is normally read as HIGH by UNO, but use a level converter both ways for reliability.
- Do NOT use UNO hardware Serial (D0/D1) for the ESP32 if you still need USB debugging — use SoftwareSerial on UNO (e.g. D12/D13) at 9600 baud. Keep commands short because SoftwareSerial is fragile at high baud.
- ESP32-CAM side: use UART1 on free GPIOs (e.g. GPIO12/13 or 14/15 — check strapping-pin behaviour on AI Thinker board, avoid GPIO0/2/4/12 at boot if pulled incorrectly; GPIO4 is the onboard flash LED).

### Power — the #1 cause of ESP32-CAM failure in student builds
- ESP32-CAM draws 180–310 mA peaks during Wi-Fi / capture and **brown-out resets** on a weak supply.
- Do NOT power it from the UNO 5V pin or the L298N 5V output while motors run.
- Give it a **separate 5V buck regulator (≥1A, ideally 2A)** from the battery, common ground, plus a 470–1000 µF capacitor across its 5V/GND.
- Motor start/stop noise on a shared rail is the classic reason the camera resets exactly when the robot moves.

### Detection approach — choose one (decision needed)
| Option | How it works | Pros | Cons | Recommendation |
|---|---|---|---|---|
| **A. Onboard person detection (ESP-DL / TFLite person_detect)** | Model runs on ESP32-CAM itself | Fully autonomous, no laptop/Wi-Fi needed for inference, best viva story | Low FPS (~1–3), binary person/no-person in the basic model gives no left/right — needs bounding-box model (e.g. ESP-WHO / Edge Impulse FOMO) for direction | **Recommended for final demo** |
| **B. ESP32-CAM streams to laptop, Python YOLO runs there** | Camera streams MJPEG over Wi-Fi, laptop sends L/C/R back | Highest accuracy, real bounding box, easy to demo/debug | Robot is tethered to laptop + Wi-Fi, not truly autonomous | Best for **development / debugging**, and as fallback |
| **C. Face detection only (ESP-WHO)** | Detects faces + box | Fast, built-in examples | Fails completely when the person turns away / walks away from robot — which is the normal following case | Do NOT use alone |

**Practical path:** Build with B first to prove the pipeline end-to-end (day 1 you can see boxes), then port to A (Edge Impulse FOMO or ESP-DL human detection with box) for the autonomous final demo. Keep B as the viva backup if A underperforms in the hall lighting.

> Note on following geometry: a following robot normally sees the person's *back*. Any model trained mainly on faces/front views will disappoint. Test the chosen model on backs / full bodies at 0.5–2 m on the first day you have the camera — before committing the report wording to it.

---

## 4. Revised control logic (fusion)

Checked in order every cycle. Ultrasonic safety rules run *before* camera rules.

| # | Condition | Action |
|---|---|---|
| 1 | Any front ultrasonic < 10 cm | Reverse slowly |
| 2 | Front ultrasonic 10–20 cm | Stop (safe distance reached) |
| 3 | Camera = No person | Stop (do NOT follow walls/chairs). Optional: slow search rotation for 2–3 s, then stop |
| 4 | Camera = Person, box centre in left third, distance 20–80 cm | Turn / arc left |
| 5 | Camera = Person, box centre in right third, distance 20–80 cm | Turn / arc right |
| 6 | Camera = Person, box centre in middle third, distance > 40 cm | Move forward |
| 7 | Camera = Person, middle, distance 20–40 cm | Stop / creep — target reached |
| 8 | Camera lost but ultrasonic still sees object < 40 cm | Stop — never follow an unidentified object in v2 (this is the v2 improvement to state in the report) |

Distance bands replace the single 40 cm threshold. Tune the exact numbers in Week 5 testing; state the *band idea* in the proposal, not one magic number.

---

## 5. Revised budget

Original Section 6 total: Rs 9,050–12,750. Additions for v2:

| Added component | Qty | Est. Cost (PKR) |
|---|---|---|
| ESP32-CAM (AI Thinker, OV2640) | 1 | 1,800–2,600 |
| USB-to-TTL / FTDI programmer (if no ESP32-CAM-MB base) | 1 | 500–800 |
| 5V buck converter, ≥2A (separate camera rail) | 1 | 300–600 |
| Bi-directional logic level converter (3.3V↔5V) | 1 | 150–300 |
| 470–1000 µF capacitor + misc. | 1 | 100–200 |
| Caster / support wheel (missing in v1) | 1 | 150–300 |
| **Added subtotal** | | **3,000–4,800** |
| **Revised project total** | | **~Rs 12,050–17,550** |

Prices are Lahore market estimates — verify at Hall Road / online before quoting them in the submitted proposal. Prefer an ESP32-CAM + MB (programmer base) bundle if available; it removes FTDI wiring errors.

---

## 6. Revised timeline (7 weeks, or compress Weeks 1–2 to stay at 6)

| Week | Activity |
|---|---|
| 1 | Literature review, collect components **including ESP32-CAM kit**, test ESP32-CAM alone (CameraWebServer example) |
| 2 | Chassis assembly, motors, caster wheel, sensor mounts, camera mount (front, ~person height angle) |
| 3 | Wiring + test each ultrasonic sequentially on Serial Monitor; test ESP32→UNO serial link with dummy `P,L,80` messages |
| 4 | UNO motor + fusion code; ESP32 detection code (Option B pipeline first) |
| 5 | Port to onboard detection (Option A), testing, tune distance bands / speed (PWM), troubleshoot power resets |
| 6 | Full-system testing against expanded test cases, failure testing (chair vs person, person turns away, low light) |
| 7 | Final testing, documentation, demo rehearsal |

**Expanded test cases (add to original 6):**
7. Chair / box at 30 cm in front — robot must NOT follow (v1 would).
8. Person at 30 cm centre, then walks left — robot arcs left without losing them.
9. Person walks away to >1 m — robot follows and stops in the 20–40 cm band, no oscillation.
10. Person in low light / back to camera — record result honestly as a limitation if it fails.

---

## 7. Risks & mitigations

- **ESP32-CAM brown-out on motor start** → separate regulator + capacitor + common ground (see §3).
- **Detection too slow / inaccurate on backs** → test model on Day 1 of camera work; keep Option B (laptop YOLO) as fallback; frame the claim as "person detection" only as far as tests support.
- **Serial garbage between boards** → 9600 baud, short line-based messages, checksum not needed, ignore malformed lines.
- **Lighting in demo hall differs** → test in the actual room if possible; bring the Wi-Fi streaming demo as backup so detection is visible to examiners on a screen — this also helps viva: examiners can *see* the bounding box.
- **Scope creep** → Bluetooth/Wi-Fi remote, load carrying, person *re-identification* (following a *specific* person) stay in Future Scope. v2 claims detection, not identity.

## 8. What to change in the submitted proposal document

1. Title / subtitle: add ESP32-CAM — e.g. "Using Arduino UNO, Three Ultrasonic Sensors and ESP32-CAM".
2. Fix the Conclusion budget to match Section 6 (revised total above).
3. Objectives: add "To distinguish a person from other objects using ESP32-CAM vision".
4. Control logic table: replace with the fusion table (§4) / distance bands.
5. Future Scope: remove the camera item (it's now delivered); keep PWM (or deliver it — wiring is cheap), Bluetooth/Wi-Fi monitoring, specific-person recognition.
6. Limitations: add camera limits (lighting, frame rate, back-view accuracy) alongside the ultrasonic ones.

---

*Prepared 21 Nov 2026. Next step on approval: Week 1 component verification + ESP32-CAM CameraWebServer test, then the UNO↔ESP32 serial link test before any chassis work depends on it.*
