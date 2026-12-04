# Architecture Comparison & Deployment Scenarios

## 1. Trade-Off Analysis vs. Common Line-Following Approaches

| Engineering Factor | Bottom IR Reflective Array | Buried Inductive Guidewire | LiDAR / Visual SLAM Stack | **Split-Compute AGV (Ours)** |
| ------------------ | -------------------------- | -------------------------- | ------------------------- | ---------------------------- |
| **Colored Tape & Specular Glare** | Poor contrast on green tape; triggers on glossy tiles | Unaffected (sub-floor coil) | Independent of floor tape | **OpenCV HSV (`H: 35..95`) + largest-component filtering** |
| **Ahead-of-Nose Curve Preview** | None (`< 2 cm` sensor bar) | None | Full map (`$400+` sensor) | **Dual-band tracking (`near y=170..240`, `far y=90..170`) + `--curve-slowdown`** |
| **OS Hang / Sensor Disconnect** | No hardware latch | Industrial PLC | Software node watchdog | **Arduino `500 ms` pulse watchdog + `-1` sonar fail-safe + latched `FAULT_*`** |
| **Track Reconfiguration Cost** | Low (`<$5` tape) | High (`$2,000+` concrete work) | Software remapping | **Peel-and-stick green PVC tape (`<$5`)** |

---

## 2. Key Software & Safety Mechanisms

1. **Pre-Allocated ROI Vision (`pi/robot/vision.py`)**: Processes only `y = 90..240` inside reused NumPy buffers, uses `connectedComponentsWithStats` to reject isolated reflections, exports `last_curvature_px` (`far_cx - near_cx`), and emits a `LOW CONFIDENCE` warning on dark or washed-out frames.
2. **Pure Explainable Decision Layer (`pi/robot/decision.py`)**: Evaluates safety barriers before steering (`SERIAL_DISCONNECTED` → Arduino `FAULT_*` latch → stale frame `> 0.5 s` → `-1` sensor fault → `< 20 cm` obstacle) and attaches a human-readable `reason` string to every cycle.
3. **Hardened Local-First Diagnostics (`pi/robot/hud.py`)**: Binds to `127.0.0.1` by default, accepts `GET`/`HEAD` only (`405` otherwise), supports `HUD_TOKEN` verification via `hmac.compare_digest`, caps concurrent connections per IP (`429`), and reuses a shared frame buffer.

---

## 3. Practical Target Environments & Constraints

| Environment | Fit Reason | Known Operational Limit |
| ----------- | ---------- | ----------------------- |
| **Light-Payload Tote Carts** | Quick green-tape aisle layout + `< 20 cm` latched obstacle stop until `R` reset | Single forward HC-SR04 cannot detect low obstacles below beam height |
| **Lab & Pharmacy Corridors** | Optical guidance emits zero RF interference; dual-band tracking handles smooth bends | Glossy wet floors require venue HSV calibration (`tools/calibrate_hsv.py`) |
| **Modular Assembly Cells** | Re-route stations in minutes with tape + remote `:8080` JSON/MJPEG monitoring | Skid-steer `RECENTRE` pivots pause forward travel on sharp `> 30 px` bends |
| **Indoor Greenhouses** | Manual `v4l2-ctl` exposure lock reduces drift under changing indoor lighting | Low green foliage in `y = 90..240` must be kept clear of camera FOV |
| **Campus Delivery Shuttles** | Isolated `5 V` Pi bank + `3S` motor rail prevents brownouts on start/stop spikes | `6 V` BO motors suit light trays (`~1–2 kg`) rather than heavy industrial loads |
