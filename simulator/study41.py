"""Predefined closed-loop experiments and a fresh synthetic holdout."""

from dataclasses import replace

from encoder_model34 import EncoderConfig34
from experiment import NOMINAL
from map_speed41 import Error, SpeedPlan
from study35 import study35
from study38 import conditions as study38
from trial41 import Mode


BASELINES=tuple(Mode(x) for x in ("U-TURN","ENC-L","BC300","ADAPTIVE","ABC","ENC"))
ORACLES=(Mode("Oracle40-fast",oracle="nominal_best"),Mode("Oracle40-robust",oracle="robust_best"))
DEADLINE=32000


def development_modes():
    return [
        Mode("hook-disabled",SpeedPlan()),
        Mode("39-nominal",SpeedPlan("nominal")),
        Mode("39-common",SpeedPlan("common")),
        Mode("A-39-mild",SpeedPlan("nominal",1.23)),
        Mode("A-39-light",SpeedPlan("nominal",1.38)),
        Mode("A-40-envelope",SpeedPlan("oracle40",1.26)),
        Mode("A-40-light",SpeedPlan("oracle40",1.43)),
        Mode("B-boost",SpeedPlan(boost=399,safe_extra_px=35)),
        Mode("B-boost385",SpeedPlan(boost=385,safe_extra_px=55)),
        Mode("B-39-paired",SpeedPlan("nominal",1.23,399,35)),
        Mode("B-40-paired",SpeedPlan("oracle40",1.38,399,35)),
    ]


def corner_modes(base, zone):
    s=zone
    return [replace(base,name=f"C-{name}",plan=replace(base.plan,zone=s,**params))
            for name,params in (
                ("cap310",dict(zone_cap=310)),
                ("lead56",dict(zone_cap=310,advance_px=56)),
                ("cap290",dict(zone_cap=290)),
                ("middle190",dict(middle=-190)),
                ("middle110",dict(middle=-110)),
            )]


def uncertainty_cases():
    return [Error("exact"), *(Error(f"{side}{n}",bias=sign*n)
             for n in (10,25,50,75,100) for side,sign in (("minus",-1),("plus",1))),
            Error("drift-plus",drift=80),Error("drift-minus",drift=-80),
            Error("oscillating",oscillation=42),Error("delayed",delay_ms=100),
            Error("unavailable",missing_windows=True),Error("wrong-sector",wrong_sector=True),
            Error("compound",bias=22,drift=65,oscillation=18,delay_ms=84,missing_windows=True)]


def field_estimators(base):
    return [replace(base,name=f"E-{name}",plan=replace(base.plan,position="odometry",
                    uncertainty_px=window,local_landmarks=anchor))
            for name,window,anchor in (("raw",0,False),("range",24,False),("IR-anchor",0,True),
                                        ("IR-range",24,True))]


def datasets():
    train35,test35=study35()
    train38,test38=study38()
    earlier={}
    for batch,rows,available in (
        ("35-dev",train35,("develop_fresh_02","develop_inertia")),
        ("35-independent",test35,("final_02","final_05","final_13")),
        ("38-dev",train38,("nominal","fast_coast","narrow_upper","unmetered")),
        ("38-independent",test38,("reserve_fast","reserve_near","reserve_slow_near")),
    ):
        for key in available:
            v,e,shape=rows[key]
            shape=("tape" if shape else "original") if isinstance(shape,bool) else shape
            earlier[f"{batch}--{key}"]=(v,e,shape)
    base=replace(NOMINAL,map_m_per_px=.00075,max_ms=DEADLINE)
    wheel=EncoderConfig34(seed=4101)
    cases=(
        ("h01_coast",dict(top_speed_m_s=1.15,motor_rise_ms=54,motor_fall_ms=93,coast_ms=105,skid_loss=.265),{},"original"),
        ("h02_low_battery",dict(top_speed_m_s=.745,motor_rise_ms=113,pwm_deadband=76,start_offset_mm=2.6),
         dict(counts_per_revolution=275),"tape"),
        ("h03_close_yaw",dict(turn_efficiency=.67,yaw_tau_ms=46,sensor_fore_mm=53,top_speed_m_s=.97),
         dict(wheel_slip=.231),"upper25"),
        ("h04_offset_biased",dict(start_heading_error_deg=-3.6,start_offset_mm=-4.3,motor_bias=.067,sensor_pitch_mm=16.3),
         {},"original"),
        ("h05_small_fast",dict(size_factor=.925,top_speed_m_s=1.09,sensor_fore_mm=56,motor_fall_ms=68),
         dict(meter_error=(.046,.011,.033,.017)),"tape"),
        ("h06_stall",dict(top_speed_m_s=.89,wheel_track_m=.107,motor_bias=-.037),
         dict(fault="stall_front",fault_from_ms=235,fault_to_ms=620),"upper25"),
        ("h07_long_wide",dict(size_factor=1.095,sensor_pitch_mm=17.9,tape_width_mm=28.8,yaw_tau_ms=34),
         dict(counts_per_revolution=480,wheel_diameter_mm=57),"tape"),
        ("h08_soft_turn",dict(turn_efficiency=.61,wheel_track_m=.122,skid_loss=.314,motor_fall_ms=83),
         dict(wheel_slip=.26),"original"),
        ("h09_unmetered",dict(top_speed_m_s=1.05,sensor_pitch_mm=13.1,flip_probability=.0042,seed=4109),
         dict(calibrate=False),"upper25"),
        ("h10_encoder_polarity",dict(top_speed_m_s=.98,size_factor=.96,start_heading_error_deg=4.2,motor_bias=.033),
         dict(fault="reverse_right",fault_from_ms=740,fault_to_ms=1735),"tape"),
        ("h11_fast_yaw",dict(turn_efficiency=.88,yaw_tau_ms=17,skid_loss=.14,sensor_radius_mm=2.75),
         dict(starts=(6,65525,9,65522),missed_probability=.02),"original"),
        ("h12_close_low",dict(top_speed_m_s=.83,motor_rise_ms=91,motor_fall_ms=75,sensor_fore_mm=45,sensor_pitch_mm=16.8),
         dict(counts_per_revolution=217),"upper25"),
    )
    independent={name:(replace(base,**cfg),replace(wheel,**enc,seed=4115+i),shape)
                 for i,(name,cfg,enc,shape) in enumerate(cases)}
    assert {c[0] for c in earlier.values()}.isdisjoint(c[0] for c in independent.values())
    return earlier,independent


def archive_cases(book):
    fields=("map_m_per_px","top_speed_m_s","wheel_track_m","motor_rise_ms","motor_fall_ms",
            "coast_ms","yaw_tau_ms","turn_efficiency","skid_loss","motor_bias","sensor_fore_mm",
            "sensor_pitch_mm","start_offset_mm","start_heading_error_deg","pwm_deadband")
    source=dict(nominal=book["dev_cases"]["nominal"],**book["holdout_cases"])
    return {key:(replace(NOMINAL,max_ms=DEADLINE,**dict(zip(fields,values))),EncoderConfig34(),"original")
            for key,values in source.items()}
