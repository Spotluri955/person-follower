# calibrate_ir.py
# Put a flat target at known distances, press enter, record avg voltage.
# Writes ir_cal.csv; fit a curve to it afterwards.
import csv
import time
from robot.ir_sensor import IRSensor

DISTANCES_CM = [10, 12, 15, 20, 25, 30, 40, 50, 60, 70, 80]


def main():
    ir = IRSensor()
    rows = []
    for d in DISTANCES_CM:
        input(f"place target at {d} cm, press enter")
        samples = []
        for _ in range(50):
            samples.append(ir.voltage())
            time.sleep(0.04)
        rows.append((d, sum(samples) / len(samples)))
        print(d, rows[-1][1])
    with open("ir_cal.csv", "w", newline="") as f:
        csv.writer(f).writerows(rows)


if __name__ == "__main__":
    main()
