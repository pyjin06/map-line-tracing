"""Approximate four-wheel skid steering via an effective differential model."""

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class Config:
    tape_width_mm: float = 24
    size_factor: float = 1
    top_speed_m_s: float = 0.95
    wheel_track_m: float = .105
    motor_rise_ms: float = 55
    motor_fall_ms: float = 40
    coast_ms: float = 72
    yaw_tau_ms: float = 25
    turn_efficiency: float = .78
    skid_loss: float = .2
    motor_bias: float = 0
    pwm_deadband: int = 65
    sensor_fore_mm: float = 48
    sensor_pitch_mm: float = 15
    sensor_radius_mm: float = 2.2
    sensor_coverage: float = .6
    flip_probability: float = 0
    start_offset_mm: float = 0
    start_heading_error_deg: float = 0
    seed: int = 31
    substeps: int = 1
    max_ms: int = 18000
    map_m_per_px: float | None = None

    def m_per_px(self, start):
        nominal = self.map_m_per_px if self.map_m_per_px is not None else self.tape_width_mm / 1000 / start.tape_px
        return nominal * self.size_factor

    def validate(self):
        for key in ("tape_width_mm", "size_factor", "top_speed_m_s", "wheel_track_m", "motor_rise_ms",
                    "motor_fall_ms", "coast_ms", "yaw_tau_ms", "sensor_pitch_mm", "max_ms"):
            if not math.isfinite(getattr(self, key)) or getattr(self, key) <= 0:
                raise ValueError(f"Expected positive finite {key}")
        if self.map_m_per_px is not None and (not math.isfinite(self.map_m_per_px) or self.map_m_per_px <= 0):
            raise ValueError("Expected positive finite map scale")
        for key in ("start_offset_mm", "start_heading_error_deg", "sensor_fore_mm", "sensor_radius_mm"):
            if not math.isfinite(getattr(self, key)):
                raise ValueError(f"Expected finite {key}")
        if self.sensor_radius_mm < 0 or self.sensor_fore_mm < 0:
            raise ValueError("negative sensor geometry")
        if not (0 < self.turn_efficiency <= 1 and 0 <= self.skid_loss <= 1 and
                abs(self.motor_bias) < .5 and 0 <= self.pwm_deadband < 399 and
                0 < self.sensor_coverage <= 1 and 0 <= self.flip_probability <= 1 and
                type(self.substeps) is int and 1 <= self.substeps <= 8 and
                type(self.max_ms) is int):
            raise ValueError("out-of-range simulator setting")


class Vehicle:
    def __init__(self, config, start):
        self.cfg = config
        self.mpp = config.m_per_px(start)
        self.h = start.heading_rad + math.radians(config.start_heading_error_deg)
        fore_px = config.sensor_fore_mm / 1000 / self.mpp
        offset_px = config.start_offset_mm / 1000 / self.mpp
        # The nominal sensor bar, rather than the axle, starts at the stripe.
        self.x = start.x - fore_px * math.cos(start.heading_rad) - offset_px * math.sin(start.heading_rad)
        self.y = start.y - fore_px * math.sin(start.heading_rad) + offset_px * math.cos(start.heading_rad)
        self.vl = self.vr = self.yaw = 0.0
        self.dt = 1 / (1000 * config.substeps)
        self.rise, self.fall, self.coast, self.yaw_gain = [
            -math.expm1(-self.dt * 1000 / tau)
            for tau in (config.motor_rise_ms, config.motor_fall_ms, config.coast_ms, config.yaw_tau_ms)]
        self.fore = fore_px
        self.pitch = config.sensor_pitch_mm / 1000 / self.mpp
        self.radius = config.sensor_radius_mm / 1000 / self.mpp
        self.required_hits = math.ceil(config.sensor_coverage * 5)
        self.random = random.Random(config.seed)
        self.noise_tick = -1
        self.noise = 0

    def infrared(self, sensor_mask, tick):
        co, si = math.cos(self.h), math.sin(self.h)
        sx, sy = self.x + self.fore * co, self.y + self.fore * si
        a, b = -si * self.pitch, co * self.pitch  # positive offset is the robot's right
        points = tuple((sx + i * a, sy + i * b) for i in (-1.5, -.5, .5, 1.5))
        raw = 0
        r = self.radius
        hit = sensor_mask.hit
        for bit, (x, y) in zip((8, 4, 2, 1), points):  # X2, X1, X3, X4
            on = hit(x, y)
            if r:
                votes = on + hit(x + r, y) + hit(x - r, y) + hit(x, y + r) + hit(x, y - r)
                on = votes >= self.required_hits
            raw |= bit if on else 0
        if self.cfg.flip_probability and tick != self.noise_tick:
            self.noise_tick = tick
            self.noise = sum(bit for bit in (1, 2, 4, 8) if self.random.random() < self.cfg.flip_probability)
        return raw ^ self.noise, (sx, sy), points

    def _wheel(self, speed, pwm, motor_gain):
        dead = self.cfg.pwm_deadband
        target = math.copysign(max(0, (abs(pwm) - dead) / (399 - dead)), pwm)
        target *= motor_gain * self.cfg.top_speed_m_s
        if not target:
            gain = self.coast
        elif target * speed >= 0 and abs(target) > abs(speed):
            gain = self.rise
        else:
            gain = self.fall
        return speed + (target - speed) * gain

    def step(self, left_pwm, right_pwm):
        old = (self.vl + self.vr) / 2
        self.vl = self._wheel(self.vl, left_pwm, 1 + self.cfg.motor_bias)
        self.vr = self._wheel(self.vr, right_pwm, 1 - self.cfg.motor_bias)
        forward = (self.vl + self.vr) / 2
        diff = self.vl - self.vr
        slip = self.cfg.skid_loss * min(1, abs(forward) / self.cfg.top_speed_m_s)
        target_yaw = (self.cfg.turn_efficiency * (1 - slip) * diff / self.cfg.wheel_track_m)
        self.yaw += (target_yaw - self.yaw) * self.yaw_gain
        mid = self.h + self.yaw * self.dt / 2
        distance = (old + forward) / 2 * self.dt / self.mpp
        self.x += distance * math.cos(mid)
        self.y += distance * math.sin(mid)
        self.h = (self.h + self.yaw * self.dt + math.pi) % (2 * math.pi) - math.pi
