# Autonomous Person-Following Robot

Raspberry Pi 5 robot: YOLOv8 finds the person in the camera frame, an IR
range sensor measures distance, and a 4-state controller drives the motors
so the robot follows and stops about 6 in (15 cm) away. Telemetry is
streamed over Wi-Fi (UDP) to a laptop.

## Hardware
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

## Controller (4 states) -- you design the transitions
```
SEARCH  -> no person: rotate slowly in place
TRACK   -> person seen, far: steer toward box center, drive forward
APPROACH-> close (IR in range): slow down, keep centered
STOP    -> IR distance <= 15 cm: motors off
```
Write the transition table (state x [person?, IR distance] -> next state)
in this README before coding `controller.py`. Add hysteresis so it doesn't
flicker between APPROACH and STOP.

## Telemetry
UDP JSON packets ~10 Hz to the laptop: state, box center x, box area,
IR distance, left/right PWM, FPS. `tools/telemetry_viewer.py` prints/plots.

## Measurements for the resume
- stop distance over N runs (tape measure) -> mean +- spread
- detection FPS, loop rate
