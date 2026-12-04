# System Architecture (`Sense -> Think -> Act`)

This architecture splits high-bandwidth computer vision (**Raspberry Pi 4**) from deterministic real-time motor safety (**Arduino Uno**) over a `115200`-baud USB serial link.

![Split-Compute 4WD Green-Line AGV Sense-Think-Act Architecture](images/architecture.svg)

```mermaid
flowchart LR
  subgraph SENSE["1. SENSE"]
    CAM["Logitech C270 Webcam\n(320x240 MJPG @ 30 FPS)"]
    SONAR["HC-SR04 Ultrasonic\n(60 ms poll, 25 ms timeout)"]
  end

  subgraph THINK["2. THINK (Split Compute)"]
    PI_VIS["Pi 4: VisionTracker\nROI Blur -> HSV -> Morph -> Dual-Band CX"]
    PI_DEC["Pi 4: decide(context)\nP / opt-in PID + Median Sonar + Reason"]
    UNO["Arduino Uno Slave\n500 ms Watchdog + Latched Faults (<20 cm, -1)"]
    PI_VIS --> PI_DEC
    PI_DEC -- "USB Serial 115200\nP / M,L,R,ms / S / D" --> UNO
    UNO -- "D,cm,STATE / ERR,LATCHED" --> PI_DEC
  end

  subgraph ACT["3. ACT"]
    L298N["L298N Dual H-Bridge\n(ENA=D5, ENB=D6, IN1..4=D7..D10)"]
    MOTORS["4x 6V BO Motors\n(Left & Right Parallel Banks, Max 175 PWM)"]
    HUD["Read-Only HUD (:8080)\n127.0.0.1 Default + Token"]
    L298N --> MOTORS
  end

  CAM --> PI_VIS
  SONAR --> UNO
  UNO --> L298N
  PI_DEC --> HUD
```

## Responsibility Split

| Layer | Component | Owns | Cannot Bypass |
| ----- | --------- | ---- | ------------- |
| **Pi 4** | `pi/robot/` | HSV segmentation, centroid error, P/PID steering, explainable `reason`, opt-in `--approach-slowdown` / `--recover-lost`, read-only HUD | Arduino `< 20 cm` / `-1` safety latches or `500 ms` watchdog |
| **Arduino Uno** | `arduino/robot_slave/robot_slave.ino` | `60 ms` HC-SR04 polling, `2`-hit obstacle latch, `3`-hit `-1` sensor latch, `1..500 ms` motion watchdog, `±175` PWM cap | Requires explicit `R` reset + healthy `>= 20 cm` ping to clear latches |
