"""Matched one-factor, interaction and independent compound conditions."""

from dataclasses import asdict, dataclass, replace

import numpy as np

from encoder_model34 import EncoderConfig34
from vehicle import Config


NOMINAL=Config(max_ms=32000,map_m_per_px=.00075)
WHEELS=EncoderConfig34()
SEEDS={"compound":436223,"independent":436997,"field_train":437113,"field_check":437857}


@dataclass(frozen=True)
class Extra:
    reverse_tau_ms: float=0
    pwm_exponent: float=1
    longitudinal_turn_loss: float=0
    ir_delay_ms: int=0
    ir_skew_ms: int=0
    jitter_ms: int=0
    encoder_delay_ms: int=0


@dataclass(frozen=True)
class Case:
    name: str="nominal"
    car: Config=NOMINAL
    wheels: EncoderConfig34=WHEELS
    extra: Extra=Extra()
    geometry: str="original"
    axis: str="anchor"
    level: str="nominal"
    value: float=0

    @property
    def stratum(self):
        return "unmetered" if not self.wheels.calibrate else "fault" if self.wheels.fault!="none" else "regular"


# Values are supported hypotheses, not measurements. Optical width changes
# leave the reference masks used for scoring unchanged.
AXES={
    "top_speed_m_s":(.72,1.17),"pwm_deadband":(50,91),"pwm_exponent":(.74,1.46),
    "motor_rise_ms":(30,106),"motor_fall_ms":(23,119),"coast_ms":(37,143),"reverse_tau_ms":(37,156),
    "motor_bias":(-.092,.092),"wheel_track_m":(.091,.124),"turn_efficiency":(.61,.93),"yaw_tau_ms":(12,58),
    "skid_loss":(.06,.35),"longitudinal_turn_loss":(.0,.23),"sensor_fore_mm":(38,61),"sensor_pitch_mm":(11.8,19),
    "sensor_radius_mm":(1.35,3.35),"sensor_coverage":(.38,.79),"ir_delay_ms":(2,14),"ir_skew_ms":(0,7),
    "flip_probability":(.001,.009),"jitter_ms":(0,5),"tape_width_mm":(20,30),"size_factor":(.88,1.14),
    "upper_gap_px":(25,36),"encoder_scale_error":(.01,.105),"encoder_delay_ms":(0,24),"encoder_front_error":(.01,.105),
}


def tune(case,key,value):
    if key in Extra.__dataclass_fields__:
        return replace(case,extra=replace(case.extra,**{key:value}))
    if key=="upper_gap_px":
        return replace(case,geometry="upper25" if value<30 else "original")
    if key=="encoder_scale_error":
        return replace(case,wheels=replace(case.wheels,meter_error=(value,)*4))
    if key=="encoder_front_error":
        return replace(case,wheels=replace(case.wheels,meter_error=(0.,0.,value,value)))
    return replace(case,car=replace(case.car,**{key:value}),geometry="tape" if key=="tape_width_mm" else case.geometry)


def ofat():
    cases=[Case()]
    for key,values in AXES.items():
        for level,val in zip(("low","high"),values):
            cases.append(replace(tune(Case(),key,val),name=f"{key}-{level}",axis=key,level=level,value=val))
    return cases


def interactions():
    for key1,values1,key2,values2 in (("reverse_tau_ms",(37,86,156),"sensor_fore_mm",(38,48,61)),
                                      ("yaw_tau_ms",(12,25,58),"upper_gap_px",(25,36))):
        for a in values1:
            for b in values2:
                c=tune(tune(Case(),key1,a),key2,b)
                yield replace(c,name=f"{key1}{a}--{key2}{b}",axis=f"{key1}+{key2}",level=f"{a}/{b}",value=a)


def compound(split,n=None,anchor=None,spread=None):
    n=n or (12 if split=="compound" else 30)
    rng=np.random.default_rng(SEEDS[split])
    ranges={k:AXES[k] for k in ("top_speed_m_s","motor_rise_ms","motor_fall_ms","coast_ms","yaw_tau_ms","wheel_track_m",
                                "turn_efficiency","motor_bias","sensor_fore_mm","sensor_pitch_mm","skid_loss","size_factor",
                                "sensor_radius_mm","sensor_coverage","pwm_deadband")}
    ranges["start_heading_error_deg"]=(-5.5,5.5)
    ranges["start_offset_mm"]=(-4.6,4.6)
    ranges["flip_probability"]=(0,.0042)
    grid={k:(rng.permutation(n)+rng.random(n))/n for k in ranges}
    cases=[]
    for i in range(n):
        details={k:round(lo+grid[k][i]*(hi-lo),6) for k,(lo,hi) in ranges.items()}
        if anchor:
            for k,(lo,hi) in ranges.items():
                middle=getattr(anchor,k)
                radius=(spread or {}).get(k)
                if radius is None: radius=(hi-lo)*.18
                details[k]=round(max(lo,min(hi,middle+(2*grid[k][i]-1)*radius)),6)
            for k in ("map_m_per_px","tape_width_mm"):
                details[k]=getattr(anchor,k)
        details["pwm_deadband"]=int(round(details["pwm_deadband"]))
        details["seed"]=int(rng.integers(20001,800000))
        unmetered=i%10==8
        fault=("stall_front","reverse_right","burst","stall_all")[i%4] if i%7 in (3,5) and not unmetered else "none"
        start=int(rng.integers(430,1900))
        wheels=replace(WHEELS,seed=int(rng.integers(40001,980000)),calibrate=not unmetered,fault=fault,
           fault_from_ms=start,fault_to_ms=start+int(rng.integers(390,980)),wheel_diameter_mm=float(rng.uniform(58,65)),
           counts_per_revolution=int(rng.integers(256,505)),wheel_slip=float(rng.uniform(.08,.28)),
           missed_probability=float(rng.uniform(.001,.035)),noise_probability=float(rng.uniform(.001,.017)),
           meter_error=tuple(float(rng.uniform(-.045,.06)) for _ in range(4)))
        # Some compound cases stay on the original plant. Heavy slip and both
        # large detector delays are not routinely stacked onto the same vehicle.
        ext=Extra() if i%4==0 else Extra(
             reverse_tau_ms=(0,68,126)[i%3],pwm_exponent=(.9,1.,1.22)[i%3],longitudinal_turn_loss=(0,.04,.13)[i%3],
             ir_delay_ms=(0,3,8)[i%3],ir_skew_ms=(0,3,0)[i%3],jitter_ms=(0,0,3)[i%3],encoder_delay_ms=(4,16,8)[i%3])
        shape=("original","tape","upper25")[i%3]
        if shape=="tape" and not anchor: details["tape_width_mm"]=float(rng.uniform(21.5,28.5))
        cases.append(Case(f"{split}-{i:02d}",replace(anchor or NOMINAL,**details),wheels,ext,shape,"compound",split))
    return cases


def describe(c):
    return asdict(c)|{"stratum":c.stratum}


def restore(obj):
    r={k:v for k,v in obj.items() if k!="stratum"}
    r["car"]=Config(**r["car"])
    wheel=r["wheels"].copy()
    for key in ("diameter_factors","meter_error","starts"): wheel[key]=tuple(wheel[key])
    r["wheels"]=EncoderConfig34(**wheel)
    r["extra"]=Extra(**r["extra"])
    return Case(**r)
