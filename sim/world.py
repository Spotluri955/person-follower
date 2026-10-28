# world.py
# 2D simulation of the robot following a person. The controller and the IR
# voltage->distance conversion are the real robot code (robot/controller.py,
# robot/ir_cal.py); only the hardware is modeled:
#
#   motors  : TT gear motors, first-order lag, deadband, +-5% left/right mismatch
#   camera  : Camera Module 3 FOV (66 x 41 deg), YOLO at CAM_FPS with latency,
#             missed detections, noisy box center / size
#   IR      : GP2Y0A21 datasheet curve (incl. fold-back under 10 cm), narrow beam,
#             new reading every 38.3 +- 9.6 ms, ADC noise
#
# Everything here is a model. Numbers that come out of it are SIMULATED and
# need to be re-measured on the real robot.
import math
import random
from collections import deque

from robot import config
from robot.controller import Ctx, State, step
from robot.ir_cal import DEFAULT_TABLE, cm_to_voltage, load_table, median, voltage_to_cm

DT = 0.002                  # physics step (s)

# robot (2WD TT-motor chassis)
WHEEL_BASE = 0.14           # m
FRONT_OFFSET = 0.10         # center -> front bumper / IR sensor (m)
V_MAX = 0.55                # wheel speed at 100% duty under load (m/s)
MOTOR_TAU = 0.12            # s, duty -> speed lag
BRAKE_TAU = 0.04            # s, short-brake stop

# camera
HFOV = math.radians(66)
VFOV = math.radians(41)
CAM_FPS = 12.0
CAM_LATENCY = 0.07          # capture -> result available (s)
MISS_PROB = 0.05
CX_NOISE = 0.02
PERSON_H, PERSON_W = 1.7, 0.45

# IR
IR_HALF_BEAM = math.radians(6)
IR_PERIOD, IR_JITTER = 0.0383, 0.0096
IR_NOISE_V = 0.015
PERSON_R = 0.10             # leg / torso radius the IR beam hits (m)
IR_UNIT_SPREAD = 0.17       # this unit's curve vs the typical curve. Datasheet E4-A00201EN:
                            # 80->10 cm differential 1.65-2.15 V (typ 1.9) -> ~+-17% near 10 cm


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Person:
    """Follows a list of (duration_s, speed_m_s, turn_rate_rad_s) segments."""

    def __init__(self, x, y, heading, segments):
        self.x, self.y, self.h = x, y, heading
        self.segments = list(segments)
        self.t_seg = 0.0

    @property
    def stopped_for_good(self):
        return not self.segments

    def update(self, dt):
        if not self.segments:
            return
        dur, v, w = self.segments[0]
        self.h += w * dt
        self.x += v * math.cos(self.h) * dt
        self.y += v * math.sin(self.h) * dt
        self.t_seg += dt
        if self.t_seg >= dur:
            self.segments.pop(0)
            self.t_seg = 0.0


class Robot:
    def __init__(self, rng):
        self.x = self.y = self.h = 0.0
        self.vl = self.vr = 0.0
        self.gain_l = 1 + rng.uniform(-0.05, 0.05)
        self.gain_r = 1 + rng.uniform(-0.05, 0.05)
        self.cmd_l = self.cmd_r = 0.0

    def front(self):
        return (self.x + FRONT_OFFSET * math.cos(self.h),
                self.y + FRONT_OFFSET * math.sin(self.h))

    def _wheel(self, v, cmd, gain, dt):
        if abs(cmd) < config.MIN_DUTY:
            target, tau = 0.0, BRAKE_TAU
        else:
            target, tau = cmd * V_MAX * gain, MOTOR_TAU
        return v + (target - v) * min(1.0, dt / tau)

    def update(self, dt):
        self.vl = self._wheel(self.vl, self.cmd_l, self.gain_l, dt)
        self.vr = self._wheel(self.vr, self.cmd_r, self.gain_r, dt)
        v = (self.vl + self.vr) / 2
        w = (self.vr - self.vl) / WHEEL_BASE
        self.h = wrap(self.h + w * dt)
        self.x += v * math.cos(self.h) * dt
        self.y += v * math.sin(self.h) * dt


class World:
    def __init__(self, person, rng):
        self.rng = rng
        self.robot = Robot(rng)
        self.person = person
        self.table = load_table(DEFAULT_TABLE)
        # the robot converts with the datasheet table, but the "real" sensor
        # reads a bit high or low (unit-to-unit spread + clothing reflectivity)
        self.ir_scale = 1 + rng.uniform(-IR_UNIT_SPREAD, IR_UNIT_SPREAD)
        self.t = 0.0
        self.ctx = Ctx()

        self.cam_next = 0.0
        self.cam_pending = deque()        # (ready_time, detection)
        self.detection = None

        self.ir_next = 0.0
        self.ir_volts = cm_to_voltage(100, self.table)
        self.adc = deque(maxlen=config.IR_MEDIAN_N)
        self.adc_next = 0.0

        self.ctrl_next = 0.0
        self.min_gap = float("inf")
        self.log = []

    # ---------- geometry ----------
    def gap_and_bearing(self):
        fx, fy = self.robot.front()
        dx, dy = self.person.x - fx, self.person.y - fy
        dist = math.hypot(dx, dy)
        bearing = wrap(math.atan2(dy, dx) - self.robot.h)   # + = person to the left
        return dist - PERSON_R, dist, bearing

    # ---------- sensors ----------
    def _camera_frame(self):
        gap, dist, bearing = self.gap_and_bearing()
        if abs(bearing) > HFOV / 2 or dist > 8.0 or self.rng.random() < MISS_PROB:
            return None
        d = max(dist, 0.05)
        h = min(1.0, PERSON_H / (2 * d * math.tan(VFOV / 2)))
        w = min(1.0, PERSON_W / (2 * d * math.tan(HFOV / 2)))
        area = min(1.0, h * w * self.rng.uniform(0.9, 1.1))
        cx = max(-1.0, min(1.0, -bearing / (HFOV / 2) + self.rng.gauss(0, CX_NOISE)))
        return (cx, area, self.rng.uniform(0.6, 0.95))

    def _ir_true_volts(self):
        gap, dist, bearing = self.gap_and_bearing()
        # beam hits the person if the person's edge is inside the cone
        half_width = math.atan2(PERSON_R, max(dist, 1e-3))
        if abs(bearing) - half_width > IR_HALF_BEAM:
            return cm_to_voltage(150, self.table)   # nothing in range
        return cm_to_voltage(max(gap, 0.0) * 100, self.table) * self.ir_scale

    def sensors(self):
        if self.t >= self.cam_next:
            self.cam_pending.append((self.t + CAM_LATENCY, self._camera_frame()))
            self.cam_next += 1.0 / CAM_FPS
        while self.cam_pending and self.cam_pending[0][0] <= self.t:
            self.detection = self.cam_pending.popleft()[1]

        if self.t >= self.ir_next:
            self.ir_volts = self._ir_true_volts()
            self.ir_next += IR_PERIOD + self.rng.uniform(-IR_JITTER, IR_JITTER)

        if self.t >= self.adc_next:
            self.adc.append(self.ir_volts + self.rng.gauss(0, IR_NOISE_V))
            self.adc_next += 1.0 / config.IR_SAMPLE_HZ

    # ---------- main step ----------
    def step(self):
        self.sensors()
        if self.t >= self.ctrl_next:
            dist = voltage_to_cm(median(self.adc), self.table) if self.adc else None
            self.ctx, l, r = step(self.ctx, self.detection, dist)
            self.robot.cmd_l, self.robot.cmd_r = l, r
            self.ctrl_next += 1.0 / config.CONTROL_HZ
            self.log.append((self.t, self.ctx.state.name, dist))
        self.person.update(DT)
        self.robot.update(DT)
        gap, _, _ = self.gap_and_bearing()
        self.min_gap = min(self.min_gap, gap)
        self.t += DT

    def run(self, t_max):
        while self.t < t_max:
            self.step()
