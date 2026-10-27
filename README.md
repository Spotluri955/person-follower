# Autonomous Person-Following Robot

Raspberry Pi 5 robot: YOLOv8 finds the person in the camera frame, an IR
range sensor measures distance, and a 4-state controller drives the motors
so the robot follows and stops about 6 in (15 cm) away. Telemetry is
streamed over Wi-Fi (UDP) to a laptop.

## Hardware
See BOM.md for a ~$160 parts list.

| Part | Notes |
|------|-------|
| Raspberry Pi 5 (4/8 GB) | 5 V 5 A USB-C supply, or a buck converter from the battery |
| Pi Camera Module 3 | CSI ribbon (Pi 5 uses the 22-pin mini connector) |
| Sharp GP2Y0A21YK0F IR ranger | 10-80 cm, analog out, 5 V supply |
| ADS1115 16-bit ADC | I2C addr 0x48 (ADDR->GND). The Pi has no ADC |
| TB6612FNG dual motor driver | VM up to 13.5 V, 1.2 A/ch continuous |
| 2x DC gear motors + chassis | |
| 2S LiPo / 6xAA | motor supply |

**Pi 5 GPIO:** RPi.GPIO does NOT work on the Pi 5 (new RP1 chip).
Use `gpiozero` with the `lgpio` backend.

### Wiring
| Signal | Pi pin (BCM) | Goes to |
|--------|--------------|---------|
| I2C SDA | GPIO2 (pin 3) | ADS1115 SDA |
| I2C SCL | GPIO3 (pin 5) | ADS1115 SCL |
| PWMA | GPIO12 (pin 32) | TB6612 PWMA (hardware PWM0) |
| AIN1 | GPIO5 (pin 29) | TB6612 AIN1 |
| AIN2 | GPIO6 (pin 31) | TB6612 AIN2 |
| PWMB | GPIO13 (pin 33) | TB6612 PWMB (hardware PWM1) |
| BIN1 | GPIO20 (pin 38) | TB6612 BIN1 |
| BIN2 | GPIO21 (pin 40) | TB6612 BIN2 |
| STBY | GPIO16 (pin 36) | TB6612 STBY (high = enabled) |
- GP2Y0A21 Vo -> ADS1115 A0. Put a 10 uF cap across its VCC/GND, it
  pulls current spikes at ~26 Hz (one reading every 38.3 ms +- 9.6 ms).
- ADS1115 gain: set PGA to +-4.096 V (sensor output is up to ~3.1 V).
- TB6612 logic VCC = 3.3 V, VM = motor battery. Common ground with Pi.

## Sensor notes (GP2Y0A21YK0F datasheet)
- Output is non-linear and roughly proportional to 1/distance.
  ~2.3 V at 10 cm, ~0.4 V at 80 cm (from datasheet Fig. 2).
- Below ~7 cm the curve folds back (voltage drops again), so a reading
  of "far" can mean "really close". The controller must handle this.
- Calibrate your own unit: `tools/calibrate_ir.py` records voltage at
  known distances, fit `d = a / (V - b)` (or a lookup table).

## YOLOv8
```
pip install ultralytics picamera2 opencv-python
model = YOLO("yolov8n.pt")         # nano is the only size that runs ok on the Pi
r = model(frame, classes=[0], imgsz=320, verbose=False)   # class 0 = person
box = r[0].boxes.xyxy, r[0].boxes.conf
```
- Export to NCNN for a big speedup on Pi: `yolo export model=yolov8n.pt format=ncnn`
  then `YOLO("yolov8n_ncnn_model")`.
- Measure FPS at imgsz 320 vs 640 and write it down.

## Controller (4 states) -- `robot/controller.py`
`step(ctx, detection, distance_cm)` is a pure function, unit tested and run
unchanged inside the simulator. Checked top to bottom:

| person seen? | IR distance | next state |
|---|---|---|
| no, < LOST_STEPS (0.5 s) in a row | - | stay, motors off (SEARCH keeps turning) |
| no, >= LOST_STEPS | - | SEARCH (spin toward the side the person was last seen) |
| yes | <= STOP_CM (12.5) | STOP |
| yes | out of range **and** box area >= 0.70 | STOP (IR folded back under 10 cm) |
| yes | in STOP and < STOP_CM + 3 | STOP (hysteresis) |
| yes | <= APPROACH_CM (40) | APPROACH (speed ramps down linearly to MIN_DUTY) |
| yes | anything else | TRACK (base speed, steer = 0.35 * cx) |

In STOP the robot still rotates in place if the person drifts more than
`CENTER_DEADBAND` off center.

Loop structure: camera + YOLO in one thread, IR sampled at 100 Hz in another
(median of the last 5), controller at 50 Hz on the latest of each. The stop
decision waits on the IR, not on the ~12 FPS camera.

Target selection (`robot/targeting.py`): stick with the box closest to where
the person was, so someone walking past doesn't take over. Otherwise pick the
biggest box.

## Simulation -- `sim/`
`sim/world.py` runs the real controller and IR conversion code against
modeled hardware:
- motors: TT gear motors, lag, deadband, ±5% left/right mismatch
- camera: Camera Module 3 FOV, 12 FPS, 70 ms latency, 5% missed frames
- IR: datasheet curve with fold-back, ±10% unit-to-unit spread, 38 ms update

```
python3 -m sim.run_trials --trials 50                    # -> sim/RESULTS.md
python3 -m sim.run_trials --trials 50 --ir-spread 0.02 --out RESULTS_calibrated.md
```

250 simulated runs over 5 scenarios (standing, walk-then-stop, curve,
stop-and-go, starting outside the FOV):

| setup | final gap (cm) | within 6 in | contact |
|---|---|---|---|
| STOP_CM 15, uncalibrated IR | 14.7 ± 1.1 (12.7-16.8) | 159/250 | 0 |
| STOP_CM 15, calibrated IR | 14.5 ± 0.3 (13.8-15.2) | 249/250 | 0 |
| **STOP_CM 12.5, uncalibrated** | 12.0 ± 0.9 (10.1-13.9) | 250/250 | 0 |
| STOP_CM 12.5, calibrated | 11.9 ± 0.3 (11.1-12.6) | 250/250 | 0 |

The sim also caught two tuning problems before any hardware:
- **Track speed:** BASE_SPEED 0.45 (~0.25 m/s) couldn't keep up with a slow walk, so it's now 0.75.
- **AREA_CLOSE:** 0.35 would have meant "too close" at about 1 m, so it's now 0.70 (about 0.5 m).

These are **simulated** numbers. Real ones come from the tape-measure test below.

## Tests
```
python3 -m venv .venv && .venv/bin/pip install pytest
.venv/bin/python -m pytest -q       # controller, IR conversion, targeting
```

## Telemetry
UDP JSON packets ~10 Hz to the laptop: state, box center x, box area,
IR distance, left/right PWM, FPS. `tools/telemetry_viewer.py` prints/plots.

## Measurements to take on the real robot
- stop distance over 10+ runs per scenario (tape measure), in the same table format as sim/RESULTS.md
- detection FPS and loop rate (both in the telemetry)
- run `tools/calibrate_ir.py` first, since the sim shows calibration is what tightens the spread
