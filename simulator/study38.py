"""Development and independent conditions for first-corner experiments."""

from dataclasses import replace

from controller38 import BASE_PROFILE, experiment
from encoder_model34 import EncoderConfig34
from experiment import NOMINAL


def designs():
    specifications = [
        ("launch-only", "A", {"first": 1}),
        *[(f"time-{ms}", "A", dict(first=2, start_limit=ms, start_cap=280)) for ms in (430, 590, 730)],
        *[(f"odometry-{mm}", "A", dict(first=3, start_limit=mm, start_cap=280)) for mm in (350, 415)],
        *[(name, "B", {"trend": bits}) for name,bits in
          (("trend-brake",1), ("trend-turn",2), ("trend-confirm",4), ("trend-settle",8))],
        *[(f"straight-{cap}", "C", {"high": cap}) for cap in (370, 385, 399)],
        *[(f"curve-{cap}", "C", {"low": cap}) for cap in (300, 310)],
        *[(f"middle-{abs(pwm)}", "C", {"middle": pwm}) for pwm in (-80, -220)],
        *[(f"confirm-{ms}", "C", {"confirm_ms": ms}) for ms in (0, 6)],
        *[(f"recovery-{abs(pwm)}", "C", {"recovery_pwm": pwm}) for pwm in (-80, -280)],
    ]
    return [experiment(name, family, BASE_PROFILE | updates) for name,family,updates in specifications]


def conditions():
    nominal = replace(NOMINAL, max_ms=32000, map_m_per_px=.00075)
    encoder = EncoderConfig34(seed=3807)

    def cases(rows):
        return {name: (replace(nominal, **car), replace(encoder, **wheel), shape)
                for name, car, wheel, shape in rows}

    development = cases((
        ("nominal", {}, {}, "original"),
        ("fast_coast", dict(top_speed_m_s=1.12,motor_fall_ms=77,coast_ms=110), {}, "original"),
        ("low_battery", dict(top_speed_m_s=.76,motor_rise_ms=103,size_factor=1.03), {}, "tape"),
        ("turned_start", dict(start_heading_error_deg=3.2,start_offset_mm=3.1,motor_bias=.032), {}, "original"),
        ("weak_yaw", dict(turn_efficiency=.63,wheel_track_m=.116,sensor_fore_mm=53), {}, "tape"),
        ("narrow_upper", dict(sensor_pitch_mm=16.8,skid_loss=.255), {}, "upper25"),
        ("stall_departure", dict(top_speed_m_s=.98, motor_rise_ms=66),
         dict(fault="stall_all",fault_from_ms=228,fault_to_ms=540,seed=3805), "original"),
        ("unmetered", dict(flip_probability=.003,seed=3809,sensor_radius_mm=2.65),
         dict(calibrate=False), "upper25"),
    ))
    independent = cases((
        ("reserve_fast", dict(top_speed_m_s=1.18, motor_rise_ms=47,motor_fall_ms=82,coast_ms=102,skid_loss=.295), {}, "original"),
        ("reserve_battery", dict(top_speed_m_s=.73,motor_rise_ms=108,motor_fall_ms=72,wheel_track_m=.111),
         dict(counts_per_revolution=271), "tape"),
        ("reserve_offset", dict(start_offset_mm=-3.51,start_heading_error_deg=-3.8,sensor_pitch_mm=15.3,motor_bias=-.051), {}, "original"),
        ("reserve_near", dict(top_speed_m_s=1.08,turn_efficiency=.715,sensor_fore_mm=53,sensor_pitch_mm=16.9),
         dict(meter_error=(.035,-.021,.023,-.018)), "upper25"),
        ("reserve_soft_turn", dict(wheel_track_m=.121,turn_efficiency=.62,yaw_tau_ms=41,tape_width_mm=23.6),
         dict(wheel_slip=.20), "tape"),
        ("reserve_stall", dict(top_speed_m_s=.88,motor_bias=.054,start_heading_error_deg=4.1, sensor_fore_mm=49),
         dict(fault="stall_front",fault_from_ms=163,fault_to_ms=734,seed=3886), "original"),
        ("reserve_near_fast", dict(top_speed_m_s=1.12,sensor_pitch_mm=13.3,sensor_fore_mm=56,flip_probability=.0045,seed=3887),
         dict(calibrate=False), "upper25"),
        ("reserve_long", dict(size_factor=1.09,tape_width_mm=25.8, motor_rise_ms=75,coast_ms=99),
         dict(wheel_diameter_mm=58,counts_per_revolution=412), "tape"),
        ("reserve_extra_yaw", dict(turn_efficiency=.863,skid_loss=.161,motor_bias=-.027,sensor_radius_mm=2.4),
         dict(starts=(2,65519,8,65521),seed=3889), "original"),
        ("reserve_polarity", dict(sensor_pitch_mm=14.4, size_factor=.95,top_speed_m_s=1.01,start_offset_mm=2.6),
         dict(fault="reverse_right",fault_from_ms=234,fault_to_ms=1264,seed=3890), "upper25"),
        ("reserve_noise", dict(skid_loss=.284,sensor_coverage=.73,tape_width_mm=25.3,flip_probability=.0041,seed=3891),
         dict(missed_probability=.045,wheel_slip=.25), "tape"),
        ("reserve_slow_near", dict(top_speed_m_s=.82,motor_rise_ms=92,motor_fall_ms=90, sensor_pitch_mm=16.1),
         dict(calibrate=False,seed=3892), "upper25"),
    ))
    assert not {v for v,_,_ in development.values()} & {v for v,_,_ in independent.values()}
    return development, independent
