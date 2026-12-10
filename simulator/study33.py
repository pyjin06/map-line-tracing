"""Deterministic adaptive search design and fresh compound holdout assumptions."""

from dataclasses import replace
import random

from experiment import NOMINAL

DEFAULT = dict(high=399, low=300, inner=270, stable_ms=55, ramp_step=12, ramp_ms=12,
               penalty=25, hold_ms=50, middle=0, edge=-399, policy=3)


def acceptable(p):
    return (p["inner"] < p["low"] < p["high"] and
            (not p["policy"] & 2 or p["inner"] < p["low"] - p["penalty"]))


def initial33():
    rng = random.Random(3302)
    initial = {f"ablation-{label}": {**DEFAULT, "policy": policy}
               for label, policy in (("A",0),("AB",1),("AC",2),("ABC",3))}
    for i, (high, low) in enumerate((high, low) for high in (350,370,385,399)
                                     for low in (280,300,325,350) if low<high):
        initial[f"speed-{high}-{low}"] = {**DEFAULT, "high":high,"low":low,"inner":min(270,low-35),
                                         "policy": i%4}
    while len(initial)<48:
        p=dict(high=rng.choice((350,370,385,399)), low=rng.choice((280,300,325,350)),
               inner=rng.choice((200,225,250,270,300,325)), stable_ms=rng.choice((10,30,55,95,150)),
               ramp_step=rng.choice((6,12,22)), ramp_ms=rng.choice((6,12,20)),
               penalty=rng.choice((9,20,35)),hold_ms=rng.choice((20,50,90)),
               middle=rng.choice((100,0,-100)),edge=rng.choice((-270,-330,-399)),
               policy=rng.choice((0,1,2,3)))
        if acceptable(p) and p not in initial.values():
            initial[f"coarse-{len(initial):02d}"]=p
    return initial


def refine33(initial, ranked):
    leaders=[]
    for label in ranked:
        if all(initial[prior]["policy"]!=initial[label]["policy"] for prior in leaders):
            leaders.append(label)
    result={label:initial[label] for label in ranked[:10]}
    for label,p in initial.items():
        if label.startswith("ablation"):
            result[label]=p
    for label in leaders:
        base=initial[label]
        result[label]=base
        for key, edits in {
            "inner": (-20,20), "stable_ms": (-15,18), "hold_ms": (-20,15),
            "middle": (-40,40), "ramp_step":(-4,6), "penalty":(-8,8),
        }.items():
            if key in ("stable_ms","ramp_step") and not base["policy"]&1: continue
            if key in ("hold_ms","penalty") and not base["policy"]&2: continue
            for i,delta in enumerate(edits):
                p={**base,key:base[key]+delta}
                if 200<=p["inner"]<=325 and 10<=p["stable_ms"]<=150 and acceptable(p) and p not in result.values():
                    result[f"{label}-{key}-{i}"]=p
    return result


def conditions33():
    nominal=replace(NOMINAL,max_ms=32000,map_m_per_px=.00075)
    train={
        "nominal33":{},
        "train_grip_low33":dict(turn_efficiency=.65,skid_loss=.25,wheel_track_m=.114),
        "train_inertia33":dict(motor_rise_ms=86,motor_fall_ms=63,coast_ms=94,yaw_tau_ms=31),
        "train_close33":dict(sensor_pitch_mm=12.3, sensor_coverage=.65),
        "train_bias33":dict(motor_bias=-.085,start_offset_mm=3.3,start_heading_error_deg=3.7),
        "train_fast33":dict(top_speed_m_s=1.22,wheel_track_m=.10,size_factor=1.08),
    }
    hold={
        "check_01":dict(top_speed_m_s=1.08,wheel_track_m=.116,sensor_pitch_mm=16.8,flip_probability=.005,seed=3301),
        "check_02":dict(turn_efficiency=.57,skid_loss=.27,sensor_pitch_mm=13.2,motor_rise_ms=58,start_heading_error_deg=-4.7),
        "check_03":dict(size_factor=.85,wheel_track_m=.094,sensor_pitch_mm=14.2,motor_bias=-.042,start_offset_mm=-3.6),
        "check_04":dict(size_factor=1.14,top_speed_m_s=1.25,motor_rise_ms=76,yaw_tau_ms=36,sensor_coverage=.8),
        "check_05":dict(top_speed_m_s=.72,motor_rise_ms=114,motor_fall_ms=78,coast_ms=105,sensor_pitch_mm=17.4),
        "check_06":dict(turn_efficiency=.93,motor_rise_ms=31,sensor_radius_mm=3.2,sensor_coverage=.4,start_offset_mm=4.2),
        "check_07":dict(wheel_track_m=.126,sensor_pitch_mm=19.3,motor_bias=.073,yaw_tau_ms=42,flip_probability=.003,seed=3317),
        "check_08":dict(substeps=2,size_factor=.94,motor_rise_ms=28,sensor_pitch_mm=14.7,top_speed_m_s=1.13,seed=3333,
                        flip_probability=.003),
        "check_09":dict(start_offset_mm=-6.1,start_heading_error_deg=5.2,sensor_pitch_mm=11.8,motor_bias=.064),
        "check_10":dict(top_speed_m_s=.83,sensor_fore_mm=52,motor_fall_ms=61,turn_efficiency=.71,sensor_coverage=.75),
    }
    return ({key:replace(nominal,**p) for key,p in train.items()},
            {key:replace(nominal,**p) for key,p in hold.items()})
