"""Training and previously unused compound validation conditions for 34."""

from dataclasses import replace
import random

from controller34 import MODES34
from encoder_model34 import EncoderConfig34
from experiment import NOMINAL

DEFAULT34 = dict(base=1, features=1, brake_cap=310, lead_ms=185, entry_mm=13, exit_mm=185, window_percent=100)


def conditions34():
    plant = replace(NOMINAL, max_ms=32000, map_m_per_px=.00075)
    wheel = EncoderConfig34()
    coach = {
        "train_center": (dict(top_speed_m_s=1.02), dict(seed=3402)),
        "train_slow": (dict(top_speed_m_s=.79, turn_efficiency=.72, sensor_pitch_mm=13.8),
                       dict(counts_per_revolution=256, wheel_diameter_mm=64)),
        "train_eager": (dict(top_speed_m_s=1.14, wheel_track_m=.115, motor_rise_ms=37, start_heading_error_deg=-2.6),
                        dict(counts_per_revolution=560, wheel_slip=.19)),
        "train_scale": (dict(size_factor=.89, sensor_coverage=.74, yaw_tau_ms=29),
                        dict(meter_error=(.04,.015,-.015,-.025), diameter_factors=(1.03,1.01,.97,.96))),
        "train_one_stops": (dict(motor_bias=.035, sensor_pitch_mm=16.3),
                            dict(fault="stall_front",fault_from_ms=1650,fault_to_ms=1900, seed=3423)),
        "train_dropped": (dict(size_factor=1.11,skid_loss=.28,turn_efficiency=.64),
                          dict(missed_probability=.045,noise_probability=.016,seed=3437)),
    }
    hold = {
        "fresh_01": (dict(top_speed_m_s=1.06, motor_rise_ms=46,wheel_track_m=.098,start_offset_mm=2.2),
                     dict(counts_per_revolution=410,wheel_diameter_mm=63,seed=3451)),
        "fresh_02": (dict(top_speed_m_s=1.18, size_factor=.91,skid_loss=.26,sensor_pitch_mm=16.1),
                     dict(counts_per_revolution=280,wheel_slip=.25,meter_error=(.06,.035,.02,.015))),
        "fresh_03": (dict(top_speed_m_s=.76, size_factor=1.08, sensor_fore_mm=54, motor_fall_ms=67),
                     dict(counts_per_revolution=520,wheel_diameter_mm=66,noise_probability=.021)),
        "fresh_04": (dict(turn_efficiency=.61,wheel_track_m=.12,flip_probability=.004,seed=3444),
                     dict(diameter_factors=(.935,1.06,1.025,.99),missed_probability=.06,seed=3473)),
        "fresh_05": (dict(wheel_track_m=.106,motor_bias=-.068,start_offset_mm=-4.1,sensor_pitch_mm=12.8),
                     dict(fault="stall_all",fault_from_ms=460,fault_to_ms=1520,seed=3455)),
        "fresh_06": (dict(top_speed_m_s=.89,yaw_tau_ms=32,motor_rise_ms=33,start_heading_error_deg=3.9),
                     dict(fault="reverse_right",fault_from_ms=520,fault_to_ms=10500,seed=3456)),
        "fresh_07": (dict(motor_fall_ms=51,sensor_coverage=.67,sensor_radius_mm=2.75,motor_bias=.021),
                     dict(fault="burst",fault_from_ms=3820,fault_to_ms=4260,seed=3457)),
        "fresh_08": (dict(size_factor=1.13,wheel_track_m=.112,top_speed_m_s=1.07,substeps=2),
                     dict(calibrate=False,starts=(65535,0,65526,8),seed=3458)),
        "fresh_09": (dict(size_factor=.95,wheel_track_m=.116,turn_efficiency=.83,motor_rise_ms=65,start_offset_mm=-2.4),
                     dict(meter_error=(-.065,-.058,-.05,-.067),counts_per_revolution=166,wheel_diameter_mm=58)),
        "fresh_10": (dict(wheel_track_m=.092,top_speed_m_s=1.03,sensor_pitch_mm=18.1,skid_loss=.17),
                     dict(fault="stall_front",fault_from_ms=2980,fault_to_ms=3190,wheel_slip=.18,seed=3460)),
        "fresh_11": (dict(top_speed_m_s=.98,size_factor=1.045,motor_rise_ms=47,sensor_pitch_mm=15.45),
                     dict(fault="reverse_all",fault_from_ms=2100,fault_to_ms=7500,seed=3461)),
        "fresh_12": (dict(top_speed_m_s=1.12,motor_bias=.016,sensor_pitch_mm=14.55,turn_efficiency=.9),
                     dict(counts_per_revolution=700,starts=(6,65529,8,65530),wheel_slip=.205, seed=3462)),
    }
    def convert(data):
        return {name:(replace(plant, **v),replace(wheel, **e)) for name,(v,e) in data.items()}
    return convert(coach), convert(hold)


def initial34():
    rnd = random.Random(3405)
    candidates = {}
    for name in ("BC300", "BC399", "AC", "ABC"):
        for features in (0, 1, 2, 4, 3, 7):
            candidates[f"{name}-features-{features}"] = {**DEFAULT34, "base":MODES34.index(name), "features":features}
    while len(candidates)<42:
        p=dict(base=rnd.choice((0,1,5,6)), features=rnd.choice((1,2,3,4,5,6,7)),
               brake_cap=rnd.choice((285,303,319,335,349)), lead_ms=rnd.choice((95,150,210,265)),
               entry_mm=rnd.choice((10,17,25,32)), exit_mm=rnd.choice((145,185,220,260)),
               window_percent=rnd.choice((88,95,104,112)))
        if p not in candidates.values():
            candidates[f"grid-{len(candidates):02d}"]=p
    return candidates


def refine34(candidates, leaders):
    enabled = [name for name in leaders if candidates[name]["features"]]
    result = {name:candidates[name] for name in enabled[:8]}
    result.update({name:p for name,p in candidates.items() if name.endswith("-features-0")})
    for name in enabled[:3]:
        base=candidates[name]
        edits = (("brake_cap",-13),("brake_cap",15),("window_percent",-5),
                 ("entry_mm",5),("exit_mm",24),("lead_ms",35))
        for key,value in edits:
            p={**base,key:base[key]+value}
            if 282<=p["brake_cap"]<=364 and 85<=p["window_percent"]<=115 and p not in result.values():
                result[f"{name}-{key}-{value}"]=p
    return result
