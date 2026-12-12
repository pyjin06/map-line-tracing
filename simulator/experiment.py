"""Step optics, the unchanged C firmware, vehicle dynamics, then scoring."""

from dataclasses import asdict, replace
import math

from controller import Controller
from evaluate import Evaluation, ReversalAudit
from track import zone
from vehicle import Config, Vehicle

NOMINAL = Config()
# Windows on the ordered centerline, used for scoring only.
COURSE_WINDOWS = {1: (600, 1440), 2: (1380, 1940), 5: (2340, 2760),
                  6: (2700, 3100), 7: (3040, 3800)}


def cases(config):
    variants = {
        "nominal": {}, "tape_narrower": {"tape_width_mm": config.tape_width_mm * .8},
        "tape_wider": {"tape_width_mm": config.tape_width_mm * 1.25},
        "shorter_track": {"size_factor": config.size_factor * .88},
        "longer_track": {"size_factor": config.size_factor * 1.12},
        "slow_motor": {"motor_rise_ms": 94, "motor_fall_ms": 80, "coast_ms": 100},
        "quick_motor": {"motor_rise_ms": 25, "motor_fall_ms": 21, "coast_ms": 42},
        "weak_turn": {"turn_efficiency": .58, "skid_loss": .3, "yaw_tau_ms": 45},
        "tight_sensor": {"sensor_pitch_mm": 11}, "wide_sensor": {"sensor_pitch_mm": 20},
        "strict_optics": {"sensor_coverage": .8}, "loose_optics": {"sensor_coverage": .4},
        "bias_left": {"motor_bias": .10}, "bias_right": {"motor_bias": -.10},
        "start_left": {"start_offset_mm": -5, "start_heading_error_deg": -5},
        "start_right": {"start_offset_mm": 5, "start_heading_error_deg": 5},
        "noisy": {"flip_probability": .006, "seed": 91},
        "low_speed": {"top_speed_m_s": .65}, "high_speed": {"top_speed_m_s": 1.20},
        "fast_sensor": {"substeps": 2},
        "stress": {"motor_rise_ms": 75, "turn_efficiency": .65, "motor_bias": .06,
                   "start_offset_mm": 4, "start_heading_error_deg": -4, "flip_probability": .004, "seed": 77},
    }
    return {name: replace(config, **values) for name, values in variants.items()}


def run_trial(libraries, mode, name, config, track, *, trace_ms=None, candidate=None, encoder=None,
              optics_mask=None, vehicle_factory=Vehicle, observe_pose=None):
    config.validate()
    car = vehicle_factory(config, track.start)
    truth, audit = Evaluation(track), ReversalAudit()
    trace = []
    last_raw = last_tick = -1
    last_event = None
    next_score = 0
    end_reason = "time_limit"
    channels = (0, 0, 0, 0)
    measure_course = candidate is not None and candidate.selection[0] in (
        "30", "32", "33", "33-tune", "34", "34-tune", "35", "35-tune")
    entered, false_entries = set(), set()
    fallback_ms = fallback_s = None
    intervention_samples = u_intervention_samples = 0
    old_phase = -2
    sensor=track.sensor if optics_mask is None else optics_mask
    trace_context=getattr(encoder,"trace_context",None)
    settings = {} if candidate is None else dict(selection=candidate.selection, tuning=candidate.tuning)
    controller_class = encoder.controller_class if encoder else Controller
    with controller_class(libraries, mode, **settings) as controller:
        if encoder:
            encoder.prepare(controller)
        for substep in range(config.max_ms * config.substeps):
            ms = substep / config.substeps
            tick = substep // config.substeps
            raw, point, probes = car.infrared(sensor, tick)
            if tick != last_tick or raw != last_raw:
                control = encoder.step(controller, tick, raw) if encoder else controller.step(tick, raw)
                channels = control.left12, control.left34, control.right12, control.right34
                audit.remember(tick, channels)
                last_tick, last_raw = tick, raw
            left, right = (channels[0] + channels[1]) / 2, (channels[2] + channels[3]) / 2
            finish_edge = bool(control.finish and truth.call_at is None)
            phase_event = measure_course and control.phase != old_phase
            score_now = ms >= next_score or finish_edge
            if score_now:
                truth.observe(ms, point, probes, car.h, (car.vl + car.vr) / 2, finish_edge)
                next_score = ms + 4
                if encoder:
                    encoder.observe(ms, raw, control, truth, car.mpp)
            if observe_pose is not None:
                observe_pose(ms, car, raw, control, channels)
            if measure_course:
                if phase_event:
                    if control.phase in COURSE_WINDOWS:
                        low, high = COURSE_WINDOWS[control.phase]
                        (entered if low <= truth.progress <= high else false_entries).add(control.phase)
                    if control.fault and fallback_ms is None:
                        fallback_ms, fallback_s = ms, round(truth.progress, 2)
                    old_phase = control.phase
                intervention_samples += bool(control.action)
                u_intervention_samples += bool(control.action) and control.phase in (2, 6)
            event = (control.phase, control.u_stage, control.action, truth.lap_at, truth.call_at,
                     truth.first_departure, truth.first_wrong, encoder.event_key(control) if encoder else None)
            ended = False
            if truth.call_at is not None and ms - truth.call_at >= 330:
                end_reason, ended = "controller_stop", True
            elif truth.lap_at is not None and truth.call_at is None and ms - truth.lap_at >= 330:
                end_reason, ended = "lap_without_stop", True
            elif truth.off_at is not None and ms - truth.off_at[0] >= 500:
                end_reason, ended = "sustained_departure", True
            elif truth.wrong_at is not None and ms - truth.wrong_at[0] >= 500:
                end_reason, ended = "adjacent_or_shortcut", True
            elif ms > 2600 and ms - truth.last_improvement >= 2250:
                end_reason, ended = "no_progress", True
            if trace_ms is not None and (ended or substep % (trace_ms * config.substeps) == 0 or
                                         event != last_event or substep + 1 == config.max_ms * config.substeps):
                if not score_now:
                    _, distance = track.line.project(*point)
                else:
                    distance = truth.distance
                trace.append({
                    "ms": ms, "x_px": round(car.x, 3), "y_px": round(car.y, 3),
                    "heading_deg": round(math.degrees(car.h), 2), "v_left_m_s": round(car.vl, 4),
                    "v_right_m_s": round(car.vr, 4), "ir": raw, "req_left": control.req_left,
                    "req_right": control.req_right, "pwm_left": left, "pwm_right": right,
                    "pwm_left12": channels[0], "pwm_left34": channels[1],
                    "pwm_right12": channels[2], "pwm_right34": channels[3],
                    "phase": control.phase, "u_stage": control.u_stage, "action": control.action,
                    "fault": control.fault, "centerline_error_px": round(distance, 2),
                    "centerline_error_m": round(distance * car.mpp, 5),
                    "progress_px": round(truth.progress, 2), "segment": zone(max(0, truth.progress), truth.length),
                    "race_contact": int(truth.on_race), "finish_call": control.finish,
                    "lap_crossed": int(truth.lap_at is not None),
                    **(encoder.trace(control) if encoder else {}),
                    **(trace_context(car,truth,point,probes,sensor) if trace_context else {}),
                    **{f"s{i + 1}_{axis}_px": round(v, 3) for i, probe in enumerate(probes)
                       for axis, v in zip(("x", "y"), probe)},
                })
                last_event = event
            if ended:
                break
            car.step(left, right)
            if encoder:
                encoder.advance(car, tick)
    depart = truth.first_departure or (None,) * 4
    wrong = truth.first_wrong or (None,) * 4
    error_event = min((item for item in (truth.first_departure, truth.first_wrong) if item), default=None)
    if truth.call_class in ("early", "off_stripe") and (not error_event or truth.call_at < error_event[0]):
        failure_segment = truth.call_segment
    else:
        failure_segment = error_event[3] if error_event else zone(max(0, truth.progress), truth.length)
    result = dict(
        m_per_px=config.m_per_px(track.start), mode=mode, case=name, end_reason=end_reason,
        end_ms=ms, farthest_s_px=round(truth.farthest, 2),
        progress_percent=round(100 * min(truth.farthest / truth.length, 1), 2),
        ordered_checkpoints=truth.checkpoints, ordered_lap=int(truth.lap_at is not None),
        valid_lap=int(truth.valid_lap), lap_ms=truth.lap_at,
        timed_success=int(truth.valid_lap and truth.call_class == "on_finish"),
        finish_ms=truth.call_at, finish_class=truth.call_class or "none",
        early_finish=int(truth.call_class == "early"), missed_finish=int(truth.valid_lap and truth.call_at is None),
        first_departure_ms=depart[0], departure_x_px=depart[1], departure_y_px=depart[2],
        departure_segment=depart[3], first_wrong_ms=wrong[0], wrong_x_px=wrong[1], wrong_y_px=wrong[2],
        wrong_segment=wrong[3], failure_segment="" if truth.valid_lap and truth.call_class == "on_finish" else failure_segment,
        lower_u_pass=int(truth.farthest >= 1940), upper_u_pass=int(truth.farthest >= 3100),
        reversal_count=audit.count, reversal_min_off_ticks=audit.minimum, reversal_violations=audit.violations,
    )
    speeds = [dict(mode=mode, case=name, segment=segment, sample_count=n,
                   mean_m_s=round(total / n, 4), max_m_s=round(peak, 4))
              for segment, (n, total, peak) in truth.speeds.items()]
    if candidate is not None:
        expected = {p for p, (_, high) in COURSE_WINDOWS.items() if truth.farthest >= high}
        result.update(course_seen=len(entered) if measure_course else None,
                      course_false=len(false_entries) if measure_course else None,
                      course_missed=len(expected - entered) if measure_course else None,
                      course_fallback_ms=fallback_ms, course_fallback_s_px=fallback_s,
                      map_intervention_ms=intervention_samples / config.substeps if measure_course else None,
                      u_intervention_ms=u_intervention_samples / config.substeps if measure_course else None,
                      wrong_line=int(truth.first_wrong is not None),
                      depart_mean_m_s=next((s["mean_m_s"] for s in speeds if s["segment"] == "depart"), None))
    if encoder:
        result.update(encoder.summary())
    return result, trace, speeds


def config_table(configs):
    return {name: asdict(config) for name, config in configs.items()}
