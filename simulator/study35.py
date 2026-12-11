"""Deterministic search space and fresh vehicle/optics conditions for 35."""

from dataclasses import replace
import random

from encoder_model34 import EncoderConfig34
from experiment import NOMINAL
from study34 import conditions34

DEFAULT35 = dict(high=399,low=300,inner=240,stable_ms=75,ramp_step=12,ramp_ms=12,penalty=25,
                 hold_ms=50,middle=-85,edge=-399,policy=3,features=3,confirm_ms=5,hold_ms_h=120,
                 entry_ms=10,turn_ms=18,exit_ms=43,recovery_ms=25,speed_mm_s=440,release_mm=145)


def study35():
    vehicle=replace(NOMINAL,max_ms=32000,map_m_per_px=.00075)
    wheel=EncoderConfig34(seed=3500)
    old,_=conditions34()
    _,prior_hold=conditions34()
    train={f"develop_{k}":(*prior_hold[k],False) for k in ("fresh_02","fresh_04")}
    train.update({f"develop_{name}":(*old[name],False) for name in ("train_center","train_slow")})
    train.update({
        "develop_tight":(replace(vehicle,sensor_pitch_mm=12.9,top_speed_m_s=.9,turn_efficiency=.68),wheel,True),
        "develop_inertia":(replace(vehicle,top_speed_m_s=1.1,motor_rise_ms=86,motor_fall_ms=70,skid_loss=.22),wheel,True),
        "develop_wheel":(replace(vehicle,top_speed_m_s=1.15,sensor_fore_mm=56,wheel_track_m=.118),
                         replace(wheel,wheel_slip=.24,counts_per_revolution=280),True),
        "develop_loss":(replace(vehicle,size_factor=.95,flip_probability=.0045,seed=3512),
                        replace(wheel,fault="stall_front",fault_from_ms=2880,fault_to_ms=3580),True),
    })
    conditions={
        "final_01":(dict(top_speed_m_s=1.09, motor_rise_ms=45,wheel_track_m=.096, start_heading_error_deg=2.1),dict()),
        "final_02":(dict(top_speed_m_s=1.27, size_factor=.895,tape_width_mm=25.9,sensor_pitch_mm=17.6, sensor_fore_mm=54,
                         skid_loss=.24),dict(counts_per_revolution=510,wheel_slip=.21)),
        "final_03":(dict(top_speed_m_s=.72, size_factor=1.04,tape_width_mm=21.8,motor_rise_ms=92,motor_fall_ms=74,
                         motor_bias=-.056),dict(counts_per_revolution=176)),
        "final_04":(dict(turn_efficiency=.56,wheel_track_m=.124,flip_probability=.0053,seed=3504,sensor_radius_mm=2.9),
                    dict(diameter_factors=(.94,1.04,1.02,.98),missed_probability=.052)),
        "final_05":(dict(wheel_track_m=.109,motor_bias=-.071,start_offset_mm=-3.85,sensor_pitch_mm=13.55),
                    dict(fault="stall_all",fault_from_ms=912,fault_to_ms=2470,seed=3555)),
        "final_06":(dict(top_speed_m_s=.83,yaw_tau_ms=33,motor_rise_ms=42,start_heading_error_deg=4.5,tape_width_mm=27),
                    dict(fault="reverse_right",fault_from_ms=3720,fault_to_ms=12300,seed=3556)),
        "final_07":(dict(size_factor=.965,motor_fall_ms=52,sensor_coverage=.71,sensor_radius_mm=2.6,motor_bias=.028),
                    dict(fault="burst",fault_from_ms=4260,fault_to_ms=4690,seed=3557)),
        "final_08":(dict(size_factor=1.16,wheel_track_m=.108,top_speed_m_s=1.05,substeps=2),
                    dict(calibrate=False,starts=(65522,3,65520,7),seed=3558)),
        "final_09":(dict(size_factor=.97,wheel_track_m=.115,turn_efficiency=.855,motor_rise_ms=67,start_offset_mm=-2.3),
                    dict(meter_error=(-.062,-.063,-.055,-.07),counts_per_revolution=188,wheel_diameter_mm=56)),
        "final_10":(dict(wheel_track_m=.094,top_speed_m_s=1.04,sensor_pitch_mm=18.7,skid_loss=.165, sensor_fore_mm=60,
                         tape_width_mm=29.5),dict(fault="stall_front",fault_from_ms=2985,fault_to_ms=3240,wheel_slip=.2,seed=3560)),
        "final_11":(dict(top_speed_m_s=.96,size_factor=1.073,motor_rise_ms=49,sensor_pitch_mm=14.866,start_heading_error_deg=-3.),
                    dict(fault="reverse_all",fault_from_ms=2800,fault_to_ms=6800,seed=3561)),
        "final_12":(dict(top_speed_m_s=1.16,motor_bias=.027,sensor_pitch_mm=14.05,turn_efficiency=.88,tape_width_mm=23.1),
                    dict(counts_per_revolution=670,starts=(4,65528,7,65526),wheel_slip=.215,seed=3562)),
        "final_13":(dict(top_speed_m_s=.68, motor_rise_ms=119, coast_ms=116, size_factor=1.13,sensor_fore_mm=46,
                         tape_width_mm=24.9, wheel_track_m=.102),dict(counts_per_revolution=280, noise_probability=.026)),
        "final_14":(dict(top_speed_m_s=1.02, turn_efficiency=.67, sensor_pitch_mm=20.3, sensor_fore_mm=58,
                         tape_width_mm=28.2, start_offset_mm=3.8,motor_bias=.044),dict(wheel_slip=.28,missed_probability=.065)),
    }
    hold={n:(replace(vehicle,**p),replace(wheel,**w),True) for n,(p,w) in conditions.items()}
    return train,hold


def confirmation35():
    vehicle=replace(NOMINAL,max_ms=32000,map_m_per_px=.00075)
    wheel=EncoderConfig34(seed=3581)
    return {
        "confirm_01":(replace(vehicle,top_speed_m_s=1.11,tape_width_mm=26.6,wheel_track_m=.111,start_offset_mm=-1.9),wheel,True),
        "confirm_02":(replace(vehicle,top_speed_m_s=.77,motor_rise_ms=99,turn_efficiency=.71,motor_bias=.069),
                      replace(wheel,counts_per_revolution=218,noise_probability=.0125),True),
        "confirm_03":(replace(vehicle,sensor_pitch_mm=18.3,sensor_fore_mm=51.9,tape_width_mm=29.2,top_speed_m_s=1.04),
                      replace(wheel,fault="stall_front",fault_from_ms=3150,fault_to_ms=3950,seed=3583),True),
        "confirm_04":(replace(vehicle,size_factor=1.092,sensor_pitch_mm=12.35,sensor_radius_mm=2.3,tape_width_mm=23.35),
                      replace(wheel,calibrate=False,seed=3584),True),
        "confirm_05":(replace(vehicle,turn_efficiency=.585,skid_loss=.327,wheel_track_m=.118,top_speed_m_s=.84),
                      replace(wheel,wheel_slip=.245,counts_per_revolution=298,seed=3585),True),
        "confirm_06":(replace(vehicle,top_speed_m_s=1.19,coast_ms=83,start_heading_error_deg=-4.8,size_factor=1.035),
                      replace(wheel,fault="reverse_all",fault_from_ms=4700,fault_to_ms=8000,seed=3586),True),
    }


def acceptable35(p):
    return 180<=p["inner"]<=300 and p["inner"]<p["low"]-p["penalty"] and p["low"]<=p["high"] and (
        p["middle"] < p["low"]-p["penalty"] and p["edge"] <=0)


def coarse35():
    candidates={}
    for features in (0,1,2,3):
        for tier,(mid,edge,confirm) in {"zero":(0,0,8),"weak":(-70,-235,5),"strong":(-150,-399,0)}.items():
            candidates[f"tier-{features}-{tier}"]={**DEFAULT35,"features":features,"middle":mid,"edge":edge,"confirm_ms":confirm}
    for mode in ("lowdelay", "balanced", "quick"):
        values={"lowdelay":(385,280,225,0),"balanced":(399,300,255,5),"quick":(399,325,280,0)}[mode]
        for features in (0,1,3):
            high,low,inner,confirm=values
            candidates[f"{mode}-{features}"]={**DEFAULT35,"high":high,"low":low,"inner":inner,"confirm_ms":confirm,
                                               "features":features,"middle":-140}
    randomizer=random.Random(3508)
    while len(candidates)<49:
        params={**DEFAULT35,"high":randomizer.choice((350,370,385,399)),"low":randomizer.choice((260,280,300,325)),
                "inner":randomizer.choice((180,204,225,245,265,285,300)),"middle":randomizer.choice((-150,-90,0,80,150)),
                "edge":randomizer.choice((-200,-260,-320,-399)),"stable_ms":randomizer.choice((20,45,80,125,180)),
                "features":randomizer.choice((0,1,2,3)),"hold_ms_h":randomizer.choice((70,110,150,205)),
                "penalty":randomizer.choice((10,24,36)),"ramp_step":randomizer.choice((6,12,20)),
                "ramp_ms":randomizer.choice((8,12,18)),"confirm_ms":randomizer.choice((0,4,8,12)),
                "entry_ms":randomizer.choice((6,12,20)),"exit_ms":randomizer.choice((25,38,62,82)),
                "recovery_ms":randomizer.choice((16,26,36))}
        if acceptable35(params) and params not in candidates.values():
            candidates[f"sample-{len(candidates):02d}"]=params
    assert all(acceptable35(p) for p in candidates.values())
    return candidates


def refine35(initial,rank):
    highest={}
    for name in rank:
        highest.setdefault(initial[name]["features"],name)
    selected=list(dict.fromkeys((*rank[:9],*highest.values())))
    pool={name:initial[name] for name in selected}
    for name in tuple(highest.values()):
        for key,change in (("confirm_ms",-3),("middle",-35),("edge",-40),("hold_ms_h",45),
                           ("entry_ms",5),("exit_ms",15),("stable_ms",25)):
            base=initial[name]
            if key=="hold_ms_h" and not base["features"]&1 or key in ("entry_ms","exit_ms") and not base["features"]&2:
                continue
            p={**base,key:base[key]+change}
            if (-150<=p["middle"]<=150 and -399<=p["edge"]<=0 and 0<=p["confirm_ms"]<=12 and
                20<=p["stable_ms"]<=180 and acceptable35(p) and p not in pool.values()):
                pool[f"{name}-{key}-{change}"]=p
    return pool
