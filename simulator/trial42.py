"""Keep plant/scoring outside the live-input C interface."""

from contextlib import ExitStack
from dataclasses import dataclass

from controller import Controller
from controller35 import board35
from controller41 import Controller41, map_candidate
from encoder_model34 import WheelModel34
from oracle42 import Oracle42
from track import zone
from trial41 import Mode, Trial41


@dataclass(frozen=True)
class Design:
    name: str
    family: str = "reference"
    oracle: str = ""
    tuning: tuple = ()

    @property
    def candidate(self):
        if self.oracle or self.name == "FORWARD_PD-22":
            return map_candidate(self.name)
        if self.tuning:
            from controller42 import candidate42
            return candidate42(self.name, self.tuning)
        return board35(self.name)


class Trial42(Trial41):
    def __init__(self, design, wheels, case, profile, track, libraries):
        archive_mode = "U-TURN" if design.tuning else design.name
        super().__init__(Mode(archive_mode, oracle="nominal_best" if design.oracle or design.name == "FORWARD_PD-22" else ""),
                         wheels, case, profile, track)
        self.design = design
        self.legacy = None
        self.libraries = libraries
        self.resources = ExitStack()
        self.uses_feedback = bool(design.tuning and design.tuning[-1])
        if design.tuning:
            from controller42 import Controller42
            self.experimental = True
            self.controller_class = Controller42
            if self.uses_feedback:
                self.wheel = WheelModel34(wheels)
        if design.oracle:
            self.oracle_drive = Oracle42(profile, design.oracle)
            self.controller_class = Controller41
        self.stats = [0] * 10
        self.sectors = {}
        self.flags42 = 0
        self.live_progress = 0.
        self.entry42 = None
        self.prior_side = self.prior_request = self.last_ms42 = 0
        self.prior_side_for_ms = None
        self.reversal_sides = {}
        self.sector_losses = 0
        self.in_loss = False
        self.window_ms = 55
        self.last_wheel_tick = None

    def prepare(self, controller):
        if self.design.name == "FORWARD_PD-22":
            self.legacy = self.resources.enter_context(Controller(self.libraries, "FORWARD_PD-22", selection=("22-pd", 0, 0, 0)))
        if self.uses_feedback:
            if self.wheel.cfg.calibrate:
                controller.calibrate(self.wheel.meter)
        elif not self.experimental:
            super().prepare(controller)

    def step(self, controller, tick, raw):
        if self.design.oracle:
            if tick % 4 == 0:
                cap = self.last.stable_cap if self.last is not None else 325
                self.oracle_command = self.oracle_drive.step(self.car, cap)
            controller.oracle(1, *self.oracle_command)
            self.last = controller.input(tick, raw, (0, 0, 0, 0))
        elif self.legacy:
            old = self.legacy.step(tick, raw)
            controller.oracle(1, old.req_left, old.req_right)
            self.last = controller.input(tick, raw, (0, 0, 0, 0))
        elif self.design.tuning:
            self.last = controller.input(tick, raw, self.wheel.counts if self.wheel else (0, 0, 0, 0))
            self.flags42 = controller.steer_flags() if not self.last.finish else 0
            if self.uses_feedback and tick != self.last_wheel_tick:
                self.last_wheel_tick = tick
                fault = self.wheel.fault_at(tick) != "none"
                self.fault_ticks += fault
                if fault and self.first_injected_ms is None:
                    self.first_injected_ms = tick
                if self.first_injected_ms is not None and self.last.reason > 1 and self.known_fault_ms is None:
                    self.known_fault_ms = tick
        else:
            self.last = super().step(controller, tick, raw)
        return self.last

    def observe(self, ms, raw, sample, truth, mpp):
        super().observe(ms, raw, sample, truth, mpp)
        if self.uses_feedback:
            self.healthy += sample.healthy
        self.live_progress = truth.farthest

    def motion_sample(self, ms, car, raw, sample, channels):
        left1, left2, right1, right2 = channels
        delta = (right1 + right2 - left1 - left2) / 2
        requested = sample.req_right - sample.req_left
        side = ((delta > 0) - (delta < 0)) if abs(delta) >= 30 else 0
        sector = zone(self.live_progress, self.track.line.length)
        corner = sector in {"bottom_lefts", "lower_u", "lower_exit", "upper_entry", "upper_u", "top_lefts"}
        elapsed = ms - self.last_ms42
        reversing = min(channels) < 0
        if self.entry42 is None and 450 <= self.live_progress < 900 and delta >= 120:
            self.entry42 = (ms, self.live_progress, (car.vl + car.vr) / 2)
        if elapsed <= 0 or sample.finish:
            self.last_ms42 = ms
            return
        if side:
            if self.prior_side and self.prior_side != side:
                self.stats[4] += 1
                self.stats[5] += ms - self.prior_side_for_ms <= self.window_ms
            self.prior_side = side
            self.prior_side_for_ms = ms
        self.stats[0] += elapsed * (raw == 6 and corner)
        self.stats[1] += elapsed * (raw == 6 and corner and bool(side))
        self.stats[2] += elapsed * reversing
        self.stats[3] += elapsed * (min(sample.req_left, sample.req_right) < 0)
        self.stats[6] += elapsed * (not raw)
        self.stats[7] += elapsed * bool(self.flags42 & 4)
        self.stats[8] += elapsed * bool(self.flags42 & 8)
        self.stats[9] += abs(requested - self.prior_request)
        if not raw and not self.in_loss:
            self.sector_losses += 1
        self.in_loss = not raw
        local = self.sectors.setdefault(sector, [0, 0, 0, 0, 0, 0, 0, 0.])
        local[0] += elapsed
        local[1] += elapsed * (car.vl + car.vr) / 2
        local[2] += elapsed * reversing
        local[3] += elapsed * (raw == 6 and bool(side))
        local[4] += elapsed * (raw == 0)
        local[5] += elapsed * bool(self.flags42 & 4)
        local[7] = max(local[7], (car.vl + car.vr) / 2)
        for index, pwm in enumerate(channels):
            if pwm:
                sign = 1 if pwm > 0 else -1
                old = self.reversal_sides.get(index, sign)
                local[6] += old != sign
                self.reversal_sides[index] = sign
        self.prior_request, self.last_ms42 = requested, ms

    def trace(self, sample):
        row = {**super().trace(sample), "steering42_flags": self.flags42}
        if self.uses_feedback:
            # The encoder feedback overlay does not use the 34 course estimator.
            for name in ("lost", "recoveries", "estimate_mm", "uncertainty_mm"):
                row.pop("enc_" + name, None)
        return row

    def metrics42(self):
        fields = ("corner_center_ms", "corner_center_turn_ms", "negative_applied_ms", "negative_requested_ms",
                  "applied_steer_sign_changes", "applied_sign_flips_within55ms", "ir_zero_ms",
                  "encoder_assist_ms42", "encoder_fallback_ms42", "request_differential_total_variation")
        row = dict(zip(fields, self.stats))
        for name, v in zip(("first_left_ms42", "first_left_px42", "first_left_m_s42"), self.entry42 or (None, None, None)):
            row[name] = v
        return dict(**row, ir_zero_events=self.sector_losses)

    def sector_rows(self, dataset):
        duration = dict(self.zone_times())
        return [dict(dataset=dataset, mode=self.design.name, case=self.case, segment=z,
                     crossing_ms=duration.get(z), observed_ms=a[0], mean_forward_m_s=round(a[1] / a[0], 5),
                     reverse_ms=a[2], centered_steer_ms=a[3], ir_zero_ms=a[4], encoder_assist_ms=a[5],
                     channel_reversals=a[6], max_forward_m_s=round(a[7], 5))
                for z, a in self.sectors.items()]
