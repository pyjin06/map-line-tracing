"""Simulator-only ablations. No object in this module is used by the live-input C variants."""

import math

import numpy as np

from map_speed41 import NOMINAL_PHYSICS, Oracle40Controller, wrap


class Oracle42(Oracle40Controller):
    def __init__(self, profile, variant):
        super().__init__(profile, "nominal_best")
        self.variant = variant

    def step(self, car, archived_cap):
        if self.variant == "full":
            return super().step(car, 0)
        if self.variant == "tiered":
            left, right = super().step(car, 0)
            outer = max(0, left, right)
            inner = min(left, right)
            # Replace the continuous differential with the archived U-TURN
            # inner wheel levels, preserving the Oracle's side and outer cap.
            level = min((outer, min(265, outer), -150, -399), key=lambda x: abs(inner - x))
            return (level, outer) if left <= right else (outer, level)
        if car is None:
            return 0, 0
        p = self.profile
        look, look_time, factor, _, yaw_gain, blend, speed_gain, _ = self.params
        scale, top, width, efficiency, slip, dead = NOMINAL_PHYSICS
        forward = (car.vl + car.vr) / 2
        h = car.h
        sx = car.x + .048 / scale * math.cos(h)
        sy = car.y + .048 / scale * math.sin(h)
        anchor = round(self.last_s / p.ds)
        indices = np.arange(anchor - 45, anchor + 66)
        positions = self.path[indices % len(self.path)]
        self.last_s = s = float(indices[np.argmin(np.sum((positions - (sx, sy))**2, axis=1))] * p.ds)
        dx, dy = p.interp(self.path, s + 8) - p.interp(self.path, s - 8)
        tangent = math.atan2(dy, dx)
        x, y = p.interp(self.path, s)
        lateral = (-(sx - x) * math.sin(tangent) + (sy - y) * math.cos(tangent)) * scale
        speed = max(forward, .12)
        reference = min(top * .99, p.interp(self.caps, s) * factor) * max(.45, 1 - abs(lateral) * 12)
        if self.variant == "archived-cap":
            reference = min(reference, top * max(0, archived_cap - dead) / (399 - dead))
        feedback = 10 * wrap(tangent - h) - 30 * lateral
        if self.variant == "no-preview":
            # Local tangent and lateral feedback stay active, without lookahead
            # points, curvature feed-forward, or the sensor-offset heading lead.
            omega = feedback
        else:
            preview = .35 if self.variant == "weak-preview" else 1.
            ahead = s + (look / 1000 + look_time * max(0., forward)) / scale
            tx, ty = p.interp(self.path, ahead) - (car.x, car.y)
            alpha = wrap(math.atan2(ty, tx) - h)
            pursuit = 2 * speed * math.sin(alpha) / max(.025, math.hypot(tx, ty) * scale)
            curvature = p.interp(self.kappa, s) / scale
            heading = curvature * speed + 10 * wrap(tangent - math.atan(.048 * curvature) - h) - 30 * lateral
            omega = feedback + preview * ((1 - blend) * pursuit + blend * heading - feedback)
        omega = max(-22., min(22., omega))
        if self.variant != "no-yaw-feedback":
            omega += yaw_gain * (omega - car.yaw)
        effective = efficiency * (1 - slip * min(1., abs(forward) / top))
        difference = omega * width / (2 * max(.12, effective))
        speed_feedback = 0 if self.variant == "no-speed-feedback" else speed_gain * (reference - forward)
        v = min(max(0., reference + speed_feedback), top, max(0., top - abs(difference)))
        difference = min(top, max(-top, difference))

        def pwm(value):
            return 0 if abs(value) < .005 else round(math.copysign(dead + (399 - dead) * min(1., abs(value) / top), value))

        return pwm(v + difference), pwm(v - difference)
