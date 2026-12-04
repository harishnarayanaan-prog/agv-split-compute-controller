# Hardware Engineering Reference — Split-Compute 4WD Green-Line AGV

![Assembled 4WD AGV build on lab bench](images/assembled-hardware.jpg)

This reference documents the physical hardware build, dual-rail power wiring, Arduino pin assignments, and safety thresholds used by the controller software (`pi/green_go.py` and `arduino/robot_slave/robot_slave.ino`).

---

## 1. Two-Tier Compute & Safety Split

| Tier | Hardware | Responsibilities |
| ---- | -------- | ---------------- |
| **Vision & Planning** | Raspberry Pi 4 Model B + Logitech C270 Webcam | Captures `320×240` (or optional `640×480`) video at `30 FPS` (`CAP_PROP_BUFFERSIZE = 1`; `YUYV` local / `MJPG` stream), runs ROI HSV segmentation (`y = 90..240`), computes dual-band centroid error and curvature, serves optional read-only `:8080` diagnostics, and transmits `115200`-baud ASCII commands. |
| **Deterministic Safety & Actuation** | Arduino Uno + L298N Dual H-Bridge + HC-SR04 | Polls forward ultrasonic distance every `60 ms`, enforces a `500 ms` motion pulse watchdog, latches hardware stops on `< 20 cm` obstacles or `-1` sensor faults, and drives left/right motor banks up to `MAX_PWM_ABS = 175`. |

---

## 2. Bill of Materials

| Subsystem | Component | Purpose |
| --------- | --------- | ------- |
| **Frame** | 2-layer laser-cut tan chassis + brass hex standoffs | Isolates lower 4WD drive bay from upper compute and driver deck |
| **Propulsion** | 4× yellow TT geared BO motors + 5-spoke wheels | Skid-steer differential drive (`OUT1/2` left bank, `OUT3/4` right bank) |
| **H-Bridge Driver** | L298N module (finned heatsink) | Converts `5 V` Arduino PWM/direction signals to motor drive voltage |
| **Motor Supply** | 3-cell `18650` Li-ion pack (`~11.1 V` nominal / `12.6 V` full) | Dedicated motor rail connected to L298N `+12V` and `GND` |
| **Logic Supply** | `5 V` USB power bank | Isolated compute rail powering Raspberry Pi 4 (prevents brownouts on turn spikes) |
| **Vision Sensor** | Logitech C270 USB webcam (front riser) | Pitched forward/down so floor tape fills `y = 90..240` |
| **Rangefinder** | HC-SR04 ultrasonic sensor | Front-center mount between chassis decks (`STOP_CM = 20 cm`, `2`-hit latch) |

---

## 3. Dual-Rail Power & Common Grounding

```text
3S 18650 Pack (~11.1–12.6 V)
  ├── (+) ──► L298N +12V Terminal (remove onboard 5V regulator jumper above 12 V)
  └── (-) ─┬► L298N GND Terminal
           └► Arduino Uno GND (mandatory shared signal reference)

5V USB Power Bank ──► Raspberry Pi 4 USB-C ──► USB-A/B Cable ──► Arduino Uno
```

- **Voltage Drop & PWM Cap**: Because the L298N drops `~1.4–2.0 V` across its BJT output stage, `MAX_PWM_ABS = 175` (`~68%` duty) keeps effective RMS motor voltage within safe `6 V` BO motor limits. Always include a 3S BMS or inline fuse on the battery pack.
- **5V Jumper Warning**: A fully charged 3S pack reaches `~12.6 V`, slightly exceeding the L298N's `12 V` limit for its onboard 5 V regulator; keep the L298N 5 V regulator jumper disconnected and power the Uno via USB.

---

## 4. Arduino Uno Pin Mapping (`arduino/robot_slave/robot_slave.ino`)

| Signal | Uno Pin | Target | Notes |
| ------ | ------- | ------ | ----- |
| `ENA` / `ENB` | `D5` / `D6` | L298N PWM enable | Remove L298N `ENA`/`ENB` jumper caps |
| `IN1` / `IN2` | `D7` / `D8` | Left motor pair (`OUT1/2`) | Polarity configurable via `kLeftPolarity` (`safety_controller.h`) |
| `IN3` / `IN4` | `D9` / `D10` | Right motor pair (`OUT3/4`) | Polarity configurable via `kRightPolarity` (`safety_controller.h`) |
| `ECHO` / `TRIG` | `D11` / `D12` | HC-SR04 | `pulseIn(ECHO, HIGH, 25000)` timeout (`-1` on failure) |

---

## 5. Mechanical Photos & Assembly Notes

| Stage | Photo | Notes |
| ----- | ----- | ----- |
| **Top Deck** | ![Chassis top deck](images/chassis-top.jpg) | Central cutouts keep motor leads clear of tires. |
| **Standoff Clearance** | ![Chassis front standoffs](images/chassis-front.jpg) | Brass standoffs separate lower drive bay from top electronics. |
| **Drive Bay** | ![Side BO motors](images/motors-side.jpg) | Parallel left/right motor pairs mounted in acrylic T-brackets. |
| **Underside** | ![Chassis underside](images/chassis-underside.jpg) | Ground clearance and lower deck wiring paths. |

---

## 6. Bench Commissioning Sequence

1. Elevate the chassis and flash `arduino/motor_test/motor_test.ino` (`115200` baud) to confirm all four wheels spin forward in unison.
2. Flash `arduino/robot_slave/robot_slave.ino` (`115200` baud).
3. Lock C270 manual exposure with `./pi/cam_setup.sh`.
4. Launch `python3 pi/green_go.py --camera 0 --dry-run` first to inspect the `:8080` HUD mask before live driving.
