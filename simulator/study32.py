"""Separated plant conditions and candidate grids for study 32."""

from dataclasses import replace
from itertools import product

from controller32 import legacy, new, old_safe
from experiment import NOMINAL

INNER = (100, 150, 200, 225, 250, 270, 300, 325, 350)
CAP = (300, 325, 350, 370, 385, 399)


def bc(i, cap):
    return new(f"bc-{i}-{cap}", inner=i, cap=cap)


def maps(c, evidence):
    stem = ("gate" if evidence else "strict") + "-" + c.label
    strategy, cap, inner, middle, edge, wait, *_ = c.tuning
    return [new(f"{stem}-{label}", strategy, cap, inner, middle, edge, wait, evidence, mode)
            for label, mode in (("dir", 1), ("upper", 3), ("both", 4), ("combined", 5))]


def configurations():
    # Use separate measured-map and detector variables. The tape images are held fixed.
    initial = replace(NOMINAL, map_m_per_px=NOMINAL.tape_width_mm / 32000, max_ms=32000)
    training = {
        "nominal": {},
        "train_optic_narrow": dict(sensor_coverage=.8, sensor_radius_mm=3.4),
        "train_slow_motor": dict(motor_rise_ms=96, motor_fall_ms=72, coast_ms=102),
        "train_weak_turn": dict(turn_efficiency=.58, yaw_tau_ms=42, wheel_track_m=.117),
        "train_compact_floor": dict(size_factor=.88),
        "train_wide_sensor": dict(sensor_pitch_mm=20),
        "train_bias": dict(motor_bias=.09, start_offset_mm=-2.5, start_heading_error_deg=3),
        "train_high_speed": dict(top_speed_m_s=1.24, motor_fall_ms=29),
    }
    holdout = {
        "hold_fast_narrow": dict(top_speed_m_s=1.13, motor_rise_ms=32, wheel_track_m=.122,
                                 sensor_pitch_mm=16.5, size_factor=1.07, sensor_coverage=.8),
        "hold_mixed_slow": dict(top_speed_m_s=.76, motor_rise_ms=111, coast_ms=112,
                                sensor_pitch_mm=13, turn_efficiency=.69, motor_bias=-.05),
        "hold_small_track": dict(size_factor=.8, wheel_track_m=.092, top_speed_m_s=.89,
                                 sensor_pitch_mm=14, start_heading_error_deg=-4),
        "hold_large_track": dict(size_factor=1.21, top_speed_m_s=1.36, motor_rise_ms=68,
                                 yaw_tau_ms=39, sensor_pitch_mm=17),
        "hold_neg_start": dict(start_offset_mm=-5.5, start_heading_error_deg=-6, motor_bias=.08,
                               sensor_pitch_mm=12, sensor_radius_mm=3),
        "hold_pos_start": dict(start_offset_mm=5, start_heading_error_deg=5, motor_bias=-.07,
                               wheel_track_m=.085, sensor_coverage=.4, sensor_radius_mm=3.1),
        "hold_noise_compound": dict(flip_probability=.006, seed=61, wheel_track_m=.119,
                                    sensor_pitch_mm=16, yaw_tau_ms=38, size_factor=.94),
        "hold_loose_optic": dict(sensor_coverage=.4, sensor_radius_mm=3.6, motor_rise_ms=42,
                                 top_speed_m_s=.82, turn_efficiency=.91, start_offset_mm=1),
        "hold_low_grip": dict(turn_efficiency=.51, skid_loss=.34, yaw_tau_ms=52, wheel_track_m=.132,
                              top_speed_m_s=1.04, sensor_pitch_mm=18.5, motor_bias=.05),
        "hold_rapid_sampling": dict(substeps=2, motor_rise_ms=28, coast_ms=60, sensor_pitch_mm=14,
                                    top_speed_m_s=1.10, seed=83, flip_probability=.002),
    }
    return ({k: replace(initial, **v) for k, v in training.items()},
            {k: replace(initial, **v) for k, v in holdout.items()})


def coarse():
    baseline = [legacy(m) for m in ("05-map", "29-B", "29-BC", "29-BD6", "30-upper-u")]
    bc_grid = [bc(i, c) for i, c in product((100, 200, 270, 325, 350), (300, 350, 399)) if i < c]
    staged = [new(f"{name}-{m}-{c}", strategy, c, 250, m, -399, 12) for m, c in product(
        (100, 0, -100), (370, 399)) for name, strategy in (("tiers", 1), ("trend", 2))]
    safe05 = [old_safe(s, c) for s, c in product((325, 355, 389), (300, 330, 360))]
    return [*baseline, *bc_grid, *staged, *safe05, *maps(bc(270, 399), 0), *maps(bc(270, 399), 1)]


def refine(order):
    result = []
    for family in ("BC", "tiers", "trend", "05-safe"):
        result.extend(c for c in order if c.family == family and sum(x.family == family for x in result) < 3)
    # Keep full one-dimensional coverage and explore only the neighbors of
    # competitive two-dimensional coordinates, instead of retuning on holdout.
    result.extend(bc(i, 399) for i in INNER)
    result.extend(bc(270, c) for c in CAP)
    for c in (x for x in order if x.family == "BC"):
        ix, jx = INNER.index(c.tuning[2]), CAP.index(c.tuning[1])
        for i, j in product(range(max(0, ix-1), min(len(INNER), ix+2)),
                            range(max(0, jx-1), min(len(CAP), jx+2))):
            if INNER[i] < CAP[j]:
                result.append(bc(INNER[i], CAP[j]))
        if sum(x.family == "BC" for x in result) >= 25:
            break
    for strategy, family in ((1, "tiers"), (2, "trend")):
        best = next(c for c in order if c.family == family)
        _, cap, inner, mid, _, wait, *_ = best.tuning
        for i, e in product((225, 275), (-270, -399)):
            result.append(new(f"{family}-fine-{cap}-{i}-{mid}-{e}", strategy, cap, i, mid, e, wait))
        if strategy == 2:
            for wait in (6, 20):
                result.append(new(f"trend-wait-{wait}", strategy, cap, inner, mid, -399, wait))
    result += [legacy(name) for name in ("05-map", "29-B", "29-BC", "29-BD6", "30-upper-u")]
    result += [old_safe(), *maps(bc(270, 399), 0), *maps(bc(270, 399), 1)]
    leading = next(x for x in order if x.family in ("tiers", "trend"))
    result += [m for m in maps(leading, 1) if m.selection[1] in (3, 5)]
    return {c.label: c for c in result}
