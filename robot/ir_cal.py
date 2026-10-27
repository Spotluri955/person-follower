# ir_cal.py
# Voltage <-> distance for the Sharp GP2Y0A21YK0F. Pure functions so the
# simulator and tests use the exact same conversion as the robot.
import csv
import os


def load_table(path):
    """Read (distance_cm, voltage) rows, skipping comments. Sorted by distance."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            d, v = line.split(",")
            rows.append((float(d), float(v)))
    rows.sort()
    return rows


def voltage_to_cm(v, table):
    """Piecewise-linear inverse of the curve. None when the reading is outside
    the table (closer than 10 cm or farther than 80 cm). Voltage falls as
    distance rises, so walk the segments and interpolate."""
    near_d, near_v = table[0]
    far_d, far_v = table[-1]
    if v > near_v or v < far_v:
        return None
    for (d0, v0), (d1, v1) in zip(table, table[1:]):
        if v1 <= v <= v0:
            return d0 + (v0 - v) * (d1 - d0) / (v0 - v1)
    return None


def cm_to_voltage(d, table):
    """Forward model (simulator only). Below the first point the real sensor
    folds back, so voltage drops again toward ~1.0 V at 2 cm."""
    near_d, near_v = table[0]
    if d < near_d:
        return 1.0 + (near_v - 1.0) * max(d - 2.0, 0.0) / (near_d - 2.0)
    if d >= table[-1][0]:
        far_d, far_v = table[-1]
        return max(0.3, far_v * far_d / d)
    for (d0, v0), (d1, v1) in zip(table, table[1:]):
        if d0 <= d <= d1:
            return v0 + (d - d0) * (v1 - v0) / (d1 - d0)
    return table[-1][1]


def median(xs):
    s = sorted(xs)
    return s[len(s) // 2]


DEFAULT_TABLE = os.path.join(os.path.dirname(__file__), "ir_cal_default.csv")
