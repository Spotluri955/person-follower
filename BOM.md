# Bill of materials (budget build)

Approximate US prices from memory for common listings (Amazon / AliExpress /
Adafruit / PiShop). **Check current prices before ordering.**

| # | part | why this one | approx $ |
|---|------|--------------|----------|
| 1 | Raspberry Pi 5, 4 GB | YOLOv8n via NCNN runs ~10-15 FPS at 320 px; 4 GB is plenty | 60 |
| 2 | Pi Camera Module 3 (standard, 66 deg) | autofocus, wide enough FOV; the Pi 5 needs the 22-pin "mini" ribbon (often included) | 25 |
| 3 | Sharp GP2Y0A21YK0F + JST cable | 10-80 cm covers the 6 in stop distance; analog, simple | 10 |
| 4 | ADS1115 breakout (clone) | Pi has no ADC; 16-bit, I2C | 5 |
| 5 | TB6612FNG breakout (clone) | MOSFET driver, ~0.5 V drop vs ~2 V for an L298N; 3.3 V logic | 5 |
| 6 | 2WD acrylic chassis kit (2x TT gear motor, wheels, caster) | cheapest workable base | 12-15 |
| 7 | 2x 18650 cells + 2S holder with switch | ~7.4 V for the motors | 15 |
| 8 | 5 V 5 A buck converter (e.g. XL4015-type, or a Pi-specific UPS/buck HAT) | the Pi 5 browns out on weak supplies; 5 A buck from the 2S pack | 8-12 |
| 9 | 10 uF + 100 nF caps, jumper wires, small perfboard, M2.5 standoffs | IR supply decoupling, mounting | 8 |
| 10 | Active cooler for Pi 5 | YOLO pegs the CPU; throttles without it | 5 |
| | **total** | | **~155-165** |

Cheaper swaps:
- Pi 5 -> Pi 4 (4 GB): about half the FPS, still works with imgsz 256-320.
- Camera Module 3 -> Camera Module v1.3 clone (~$8): fixed focus, 54 deg FOV.
  Change `HFOV` in sim/world.py and re-run the sim.
- IR -> VL53L0X ToF (~$5, I2C): 3-200 cm, no fold-back, no ADC needed.
  Needs a new `ir_sensor.py`, controller unchanged.
