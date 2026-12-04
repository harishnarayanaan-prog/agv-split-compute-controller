# Vision & Control Algorithms (`agv-split-compute-controller`)

This document explains the perception, filtering, and control pipeline implemented across `pi/robot/` and `arduino/robot_slave/robot_slave.ino`.

## 1. BGR to HSV Color Space
- OpenCV captures camera frames in **BGR** (`Blue, Green, Red`), where brightness and color are coupled in every channel.
- Converting to **HSV** (`Hue, Saturation, Value`) isolates color chromaticity (`H`) from illumination intensity (`V`) and color purity (`S`).
- **OpenCV 8-bit HSV Ranges**: `H` spans `0..179` (`hue_deg / 2`), while `S` and `V` span `0..255`.

## 2. Six HSV Threshold Bounds & `cv2.inRange`
- `GREEN_LO = [35, 55, 45]` and `GREEN_HI = [95, 255, 255]` define an axis-aligned box in HSV space:
  - `H ∈ [35, 95]` (`70°..190°`): selects green tape while rejecting red/orange/blue backgrounds.
  - `S >= 55`: rejects low-saturation white glare, concrete, and gray floor reflections.
  - `V >= 45`: rejects dark shadows and unlit floor regions.
- `cv2.inRange(hsv, GREEN_LO, GREEN_HI)` emits a single-channel binary mask (`255` inside bounds, `0` outside).

## 3. Gaussian Blur & Morphological Cleaning
- A `5×5` Gaussian blur (`cv2.GaussianBlur`) precedes HSV conversion to suppress pixel-level camera sensor grain.
- Morphological `OPEN` (`3×3` kernel) removes isolated bright green speckles; `CLOSE` (`3×3` kernel, 2 iterations) bridges small tape scratches or specular pinholes.

## 4. Connected-Component / Image-Moment Centroid
- Within each horizontal band, `cv2.connectedComponentsWithStats` locates contiguous white blobs and picks the **largest component** above `band_min_area = 80 px`, ignoring stray off-track reflections.
- For a binary blob, the horizontal centroid equals the first-order spatial moment ratio `cx = M10 / M00` (computed directly by OpenCV's component centroids).

## 5. Dual-Band Weighted Lateral Error
- **Near band (`y = 170..240`)**: immediate alignment under the front bumper (weight `0.6`).
- **Far band (`y = 90..170`)**: curve lookahead further ahead on the track (weight `0.4`).
- If only one band detects tape, it substitutes for the missing band rather than defaulting to `0` or frame center:
  $$\text{err} = 0.6 \cdot (\text{cx}_{\text{near}} - \frac{W}{2}) + 0.4 \cdot (\text{cx}_{\text{far}} - \frac{W}{2}) - \text{center\_offset}$$
- Positive `err` means the green line lies to the **right** of center (`leftPWM > rightPWM` steers right).

## 6. Proportional (`p`) vs Optional `PID` Control (`--controller`)
- **Default `p`**: `steer = Kp * err`, keeping behavior deterministic and identical to the baseline FSM (`GO` when `|err| <= 30 px`, `RECENTRE` pivot pulses when `|err| > 30 px` until `|err| <= 15 px`).
- **Opt-in `--controller pid`**: adds anti-windup clamped integral (`Ki * ∫ err dt`) and low-pass filtered derivative (`Kd * d(err)/dt`), resetting on line loss or mode transition. *(PID gains are unverified on physical hardware.)*

## 7. Ultrasonic Distance & Safety-First Override Priority
- HC-SR04 echo pulse width `d` (µs) converts to centimeters using the speed of sound (`~343 m/s = 0.0343 cm/µs`) divided by `2` (round-trip):
  $$\text{cm} = \frac{d \times 0.0343}{2}$$
- On the Pi, `UltrasonicFilter` computes a median over the last `N=5` readings with `3 cm` hysteresis for display and optional `--approach-slowdown` (`60 cm -> 20 cm`).
- **Safety Priority**: Serial disconnect, Arduino fault latch (`FAULT_OBSTACLE` / `FAULT_SENSOR` / `FAULT_ESTOP`), stale camera frame (`> 0.5 s`), `-1` echo timeout, and `< 20 cm` obstacle readings **always override** vision steering and command immediate stop (`S`).
