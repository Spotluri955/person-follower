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
| yes | IR rose > 2 cm above this approach's minimum (minimum < 18 cm), box >= 0.70 | STOP, latched until the box shrinks (fold-back that still reads as a valid distance) |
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
- IR: datasheet curve with fold-back, ±17% unit-to-unit spread (datasheet min/max), 38 ms update

```
python3 -m sim.run_trials --trials 50                    # -> sim/RESULTS.md
python3 -m sim.run_trials --trials 50 --ir-spread 0.02 --out RESULTS_calibrated.md
```

250 simulated runs over 5 scenarios (standing, walk-then-stop, curve,
stop-and-go, starting outside the FOV):

| setup | final gap (cm) | within 6 in | contact |
|---|---|---|---|
| STOP_CM 15, uncalibrated IR (±17%) | 14.8 ± 1.8 (11.4-18.1) | 142/250 | 0 |
| STOP_CM 15, calibrated IR (±3%) | 14.6 ± 0.4 (13.7-15.5) | 243/250 | 0 |
| **STOP_CM 12.5, uncalibrated (±17%)** | 11.9 ± 1.7 (7.2-14.6) | 250/250 | 0 |
| STOP_CM 12.5, calibrated (±3%) | 12.0 ± 0.3 (10.8-12.8) | 250/250 | 0 |

Problems the sim caught before any hardware:
- **Slow track speed:** BASE_SPEED 0.45 (~0.25 m/s) couldn't keep up with a slow walk, so it's now 0.75.
- **AREA_CLOSE too low:** 0.35 would have meant "too close" at about 1 m, so it's now 0.70 (about 0.5 m).
- **Fold-back contacts:** with a unit reading ~17% low (still inside the datasheet spread), the
  closest reading was 12.9 cm, so the robot never hit STOP. It drove past 10 cm, where the
  curve folds back and the reading climbs again. 13/250 runs made contact. Fix: the fold-back
  guard in `controller.py` (distance rising past the approach minimum, near the sensor limit,
  with a big box means STOP, latched). Now 0 contacts.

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

## Sources checked
Numbers in config/sim were checked against these, not just written from memory:
- Sharp GP2Y0A21YK0F datasheet (E4-A00201EN), electro-optical table: 0.4 V typ at 80 cm
  (0.25-0.55), 1.9 V typ differential to 10 cm (1.65-2.15), 30 mA avg, 10 uF decoupling
  ([Pololu product page](https://www.pololu.com/product/136)).
- [SharpIR Arduino library](https://github.com/guillaume-rico/SharpIR): `29.988 * V^-1.173`
  for this sensor. Used as a cross-check of the default curve.
- [Camera Module 3 product brief](https://cdn.sparkfun.com/assets/c/b/3/a/1/Camera_Module_3_Product_Brief.pdf):
  66 deg H x 41 deg V (standard lens), 102 x 67 deg (wide).
- [Ultralytics Raspberry Pi guide](https://docs.ultralytics.com/guides/raspberry-pi/): NCNN on the
  Pi 5 is about 67 ms/image at 640 for their nano model, vs about 300 ms in PyTorch, which is why
  the sim models ~12 FPS at 320 px. Ultralytics now recommends newer nano models (YOLO11/YOLO26),
  and the same code works with them by changing `YOLO_MODEL`.
- [adafruit-circuitpython-ads1x15](https://docs.circuitpython.org/projects/ads1x15/en/latest/api.html)
  3.x: pins are `ads1x15.Pin.A0` (the old `ADS.P0` constants are gone).
