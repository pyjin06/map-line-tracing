"""Disjoint compound vehicle conditions, plus diagnostic prior perturbations."""

from dataclasses import asdict, dataclass, replace

import numpy as np

from encoder_model34 import EncoderConfig34
from vehicle import Config


CAR=Config(map_m_per_px=.00075,max_ms=32000)
WHEELS=EncoderConfig34()
SEEDS={"development":432137,"independent":432941}


@dataclass(frozen=True)
class Case:
    name: str
    car: Config
    wheels: EncoderConfig34
    geometry: str="original"
    read_lag_ms: int=0

    @property
    def stratum(self):
        return "uncalibrated" if not self.wheels.calibrate else "fault" if self.wheels.fault!="none" else "regular"


def split(label):
    if label not in SEEDS:
        raise ValueError(label)
    n=9 if label=="development" else 30
    rng=np.random.default_rng(SEEDS[label])
    ranges=dict(size_factor=(.895,1.125),motor_rise_ms=(35,113),motor_fall_ms=(28,103),coast_ms=(48,123),
                yaw_tau_ms=(16,51),wheel_track_m=(.094,.123),turn_efficiency=(.60,.91),skid_loss=(.11,.34),
                motor_bias=(-.091,.091),sensor_fore_mm=(41.,58.5),sensor_pitch_mm=(12.4,18.9),
                sensor_radius_mm=(1.65,2.9),sensor_coverage=(.48,.73),tape_width_mm=(20.8,28.4),
                start_offset_mm=(-4.8,4.8),start_heading_error_deg=(-5.7,5.7),flip_probability=(0,.0039))
    selections={name:(rng.permutation(n)+rng.random(n))/n for name in ranges}
    result=[]
    for i in range(n):
        parameters={key:round(lo+(hi-lo)*selections[key][i],6) for key,(lo,hi) in ranges.items()}
        parameters.update(top_speed_m_s=round(float(rng.uniform(.82,1.01)*rng.uniform(.87,1.18)),5),
                          pwm_deadband=int(rng.integers(57,80)),seed=int(rng.integers(12000,200000)))
        if i%10==8:
            fail="none"
            calibrated=False
        else:
            fail=("stall_front","burst","reverse_right","stall_all")[i%4] if i%8 in (2,5) else "none"
            calibrated=True
        from_ms=int(rng.integers(660,2720))
        wheel=replace(WHEELS,calibrate=calibrated,fault=fail,fault_from_ms=from_ms,
            fault_to_ms=from_ms+int(rng.integers(450,1120)),seed=int(rng.integers(10001,140000)),
            counts_per_revolution=int(rng.integers(244,535)),wheel_diameter_mm=round(float(rng.uniform(56.4,65.2)),5),
            wheel_slip=round(float(rng.uniform(.06,.31)),5),noise_probability=round(float(rng.uniform(.0005,.018)),5),
            missed_probability=round(float(rng.uniform(.004,.039)),5),
            meter_error=tuple(round(float(rng.uniform(-.045,.062)),5) for _ in range(4)))
        result.append(Case(f"{label}-{i:02}",replace(CAR,**parameters),wheel,
                           ("original","tape","upper25")[i%3],(0,0,2,0,4,0)[i%6]))
    if label=="development":
        result[0]=Case("development-00",CAR,WHEELS)
    return result


def condition_payload(cases):
    return [dict(**asdict(c),stratum=c.stratum) for c in cases]
