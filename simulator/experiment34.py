"""Bridge wheel counters to firmware and score odometry on a separate path."""

from controller import Controller
from controller34 import Controller34, simulate_meter, uses_encoder
from encoder_model34 import WheelModel34
from experiment import COURSE_WINDOWS
from track import zone


class EncoderTrial34:
    def __init__(self, candidate, config, name):
        self.wheel = WheelModel34(config) if uses_encoder(candidate) else None
        self.controller_class = Controller34 if candidate.selection[0] in ("34", "34-tune") else Controller
        self.label, self.case = candidate.label, name
        self.offset = self.healthy = self.eligible = self.inside_band = self.estimate_samples = 0
        self.fault_ticks = self.untrusted_assist = 0
        self.known_fault_ms = self.first_injected_ms = None
        self.sum_raw_error = self.sum_est_error = self.sum_matched_raw_error = 0.
        self.last_error = self.last_raw_error = None
        self.last = self.last_key = None
        self.events = []
        self.counted_assists = [0, 0, 0]
        self.lower_brake_steps = self.upper_brake_steps = 0

    def prepare(self, controller):
        if self.wheel and self.wheel.cfg.calibrate:
            self.offset = simulate_meter(controller, tuple(self.wheel.counts), self.wheel.meter)
            if not controller.sample.calibrated:
                raise RuntimeError(f"Synthetic calibration rejected for {self.case}")

    def step(self, controller, tick, raw):
        if not self.wheel:
            return controller.step(tick, raw)
        control = controller.input(tick+self.offset, raw, self.wheel.counts)
        self.last = control
        injected = self.wheel.fault_at(tick) != "none"
        self.fault_ticks += injected
        if injected and self.first_injected_ms is None:
            self.first_injected_ms = tick
        if control.reason > 1 and self.first_injected_ms is not None and self.known_fault_ms is None:
            self.known_fault_ms = tick
        self.untrusted_assist += bool(control.action and (not control.healthy or control.lost))
        for i, flag in enumerate((1, 2, 4)):
            self.counted_assists[i] += bool(control.action & flag)
        if control.action & 1:
            self.lower_brake_steps += control.phase == 1
            self.upper_brake_steps += control.phase == 5
        return control

    def advance(self, car, tick):
        if self.wheel:
            self.wheel.advance(car.vl, car.vr, car.dt, tick)

    def event_key(self, s):
        return (s.phase, s.u_stage, s.reason, s.lost, s.recoveries) if self.wheel else None

    def observe(self, ms, raw, s, truth, mpp):
        if not self.wheel:
            return
        self.healthy += s.healthy
        true_mm = truth.progress*mpp*1000
        if s.calibrated and s.healthy and truth.on_race:
            self.eligible += 1
            self.last_raw_error = s.distance_mm - true_mm
            self.sum_raw_error += abs(self.last_raw_error)
            if not s.lost:
                self.estimate_samples += 1
                self.sum_matched_raw_error += abs(self.last_raw_error)
                self.last_error = s.estimate_mm - true_mm
                self.sum_est_error += abs(self.last_error)
                self.inside_band += abs(self.last_error) <= s.uncertainty_mm
        key = self.event_key(s)
        if key == self.last_key:
            return
        previous = self.last_key
        self.last_key = key
        phase_change = previous is not None and previous[0] != s.phase and s.phase in COURSE_WINDOWS
        verdict = ""
        if phase_change:
            lo, hi = COURSE_WINDOWS[s.phase]
            verdict = "inside" if lo <= truth.progress <= hi else "outside"
        self.events.append(dict(mode=self.label, case=self.case, ms=ms, ir=raw, phase=s.phase, stage=s.u_stage,
                                reason=s.reason, last_fault=s.last_fault, lost=s.lost, recoveries=s.recoveries,
                                verdict=verdict, progress_px=round(truth.progress, 2), true_mm=round(true_mm, 2),
                                odometry_mm=s.distance_mm, estimate_mm=s.estimate_mm,
                                uncertainty_mm=s.uncertainty_mm, segment=zone(max(0, truth.progress), truth.length)))

    def trace(self, s):
        if self.wheel:
            fields = ("calibrated", "healthy", "reason", "lost", "recoveries", "distance_mm", "left_mm", "right_mm",
                      "turn_mm", "estimate_mm", "uncertainty_mm", "velocity", "yaw", *(f"speed{i}" for i in range(4)))
            return {**{f"enc_{key}": getattr(s, key) for key in fields},
                    **{f"cnt{i+2}": r for i, r in enumerate(self.wheel.counts)}}
        return {}

    def summary(self):
        s = self.last if self.wheel else None
        estimated = self.estimate_samples
        return dict(enc_calibrated=s.calibrated if s else None, enc_trusted_samples=self.healthy if s else None,
                    enc_faults=s.faults if s else None, enc_last_fault=s.last_fault if s else None,
                    enc_recoveries=s.recoveries if s else None, enc_wraps=self.wheel.wraps if s else None,
                    enc_underflows=self.wheel.underflows if s else None,
                    enc_fault_exposed_ticks=self.fault_ticks if s else None,
                    enc_first_injected_ms=self.first_injected_ms, enc_first_detected_ms=self.known_fault_ms,
                    enc_untrusted_assist_ticks=self.untrusted_assist if s else None,
                    enc_brake_steps=self.counted_assists[0] if s else None,
                    enc_lower_brake_steps=self.lower_brake_steps if s else None,
                    enc_upper_brake_steps=self.upper_brake_steps if s else None,
                    enc_exit_steps=self.counted_assists[1] if s else None,
                    enc_recover_steps=self.counted_assists[2] if s else None,
                    enc_raw_error_samples=self.eligible if s else None, enc_est_error_samples=estimated if s else None,
                    enc_raw_mae_mm=round(self.sum_raw_error/self.eligible, 2) if self.eligible else None,
                    enc_raw_matched_mae_mm=round(self.sum_matched_raw_error/estimated, 2) if estimated else None,
                    enc_est_mae_mm=round(self.sum_est_error/estimated, 2) if estimated else None,
                    enc_est_within_band=round(self.inside_band/estimated, 4) if estimated else None,
                    enc_last_raw_error_mm=round(self.last_raw_error, 2) if self.last_raw_error is not None else None,
                    enc_last_est_error_mm=round(self.last_error, 2) if self.last_error is not None else None)
