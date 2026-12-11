"""Speculative wheel encoders driven by the wheel dynamics, before track scoring."""

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class EncoderConfig34:
    counts_per_revolution: int = 360
    wheel_diameter_mm: float = 61
    diameter_factors: tuple = (1., 1.01, .99, 1.02)
    wheel_slip: float = .12
    meter_error: tuple = (.01, -.01, .015, -.015)
    noise_probability: float = .006
    missed_probability: float = .009
    seed: int = 3400
    starts: tuple = (65523, 12, 65531, 5)
    fault: str = "none"
    fault_from_ms: int = 0
    fault_to_ms: int = 0
    calibrate: bool = True


class WheelModel34:
    def __init__(self, cfg):
        self.cfg = cfg
        self.random = random.Random(cfg.seed)
        self.gain = tuple(1000 * cfg.counts_per_revolution / (math.pi * cfg.wheel_diameter_mm * f)
                          for f in cfg.diameter_factors)
        self.meter = tuple(round(gain * (1 + error)) for gain, error in zip(self.gain, cfg.meter_error))
        self.counts = list(cfg.starts)
        self.fraction = [0.] * 4
        self.wraps = self.underflows = 0

    def fault_at(self, tick):
        p = self.cfg
        return p.fault if p.fault_from_ms <= tick < p.fault_to_ms else "none"

    def advance(self, left, right, dt, tick):
        p = self.cfg
        fault = self.fault_at(tick)
        turning = min(1., abs(left - right) / 1.5)
        speeds = (left, right)
        for i in range(4):
            sign = -1 if i & 1 else 1
            rate = speeds[i & 1] * (1 + turning * p.wheel_slip * (1.15 if i < 2 else .85))
            self.fraction[i] += rate * sign * self.gain[i] * dt
            whole = math.trunc(self.fraction[i])
            self.fraction[i] -= whole
            if whole and self.random.random() < p.missed_probability:
                whole -= 1 if whole > 0 else -1
            if self.random.random() < p.noise_probability:
                whole += self.random.choice((-1, 1))
            if fault == "stall_all" or fault == "stall_front" and i == 2:
                whole = 0
            if fault == "reverse_right" and i & 1 or fault == "reverse_all":
                whole = -whole
            if fault == "burst" and i == 2 and tick % 12 == 0:
                whole += 4000
            total = self.counts[i] + whole
            self.wraps += total > 65535
            self.underflows += total < 0
            self.counts[i] = total & 65535
