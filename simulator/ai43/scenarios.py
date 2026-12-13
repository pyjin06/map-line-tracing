"""Seeded scenario split. These are ranges of assumptions, not a fitted vehicle distribution."""

from dataclasses import asdict, dataclass, replace

import numpy as np

from encoder_model34 import EncoderConfig34
from experiment import NOMINAL


DATA_SEEDS = {"teacher_train":434301,"teacher_dev":434511,"dagger":434677,"rl":434833,"holdout":435179}
MODEL_SEEDS = (191,491,877)
CASE_COUNTS = {"teacher_train":30,"teacher_dev":9,"dagger":14,"rl":9,"holdout":18}
NOMINAL_MAX_MS = 32000
BASE = replace(NOMINAL,map_m_per_px=.00075,max_ms=NOMINAL_MAX_MS)
BASE_ENC = EncoderConfig34()
VEHICLE_RANGES = {
    "motor_rise_ms":(40,111),"motor_fall_ms":(29,96),"coast_ms":(51,115),
    "yaw_tau_ms":(17,47),"wheel_track_m":(.098,.121),"turn_efficiency":(.62,.88),
    "skid_loss":(.14,.31),"motor_bias":(-.073,.073),"sensor_fore_mm":(42.5,57.5),
    "sensor_pitch_mm":(12.5,17.8),"sensor_radius_mm":(1.8,2.8),"sensor_coverage":(.5,.75),
    "start_offset_mm":(-4.8,4.8),"start_heading_error_deg":(-5.0,5.0),
    "flip_probability":(0.,.0035),"size_factor":(.92,1.10),"tape_width_mm":(21,28),
}


@dataclass(frozen=True)
class Case:
    name: str
    vehicle: object
    wheels: EncoderConfig34
    shape: str = "original"
    ir_delay: int = 0
    enc_delay: int = 0
    jitter: int = 0
    battery_scale: float = 1.

    @property
    def fault(self):
        return self.wheels.fault!="none" or not self.wheels.calibrate


def generate(split):
    rng=np.random.default_rng(DATA_SEEDS[split])
    n=CASE_COUNTS[split]
    # Stratify each dimension independently. Holdout uses its own seed and
    # couples low battery and slow response on a few runs for a harder test.
    uniforms={k:(rng.permutation(n)+rng.random(n))/n for k in VEHICLE_RANGES}
    cases=[]
    for i in range(n):
        params={k:round(a+(b-a)*uniforms[k][i],7) for k,(a,b) in VEHICLE_RANGES.items()}
        battery=round(float(rng.uniform(.80,1.02)),4)
        top=round(float(rng.uniform(.91,1.15))*battery,5)
        degraded=(i%4==2 and split=="holdout")
        if degraded:
            params["motor_fall_ms"]+=8.
            params["skid_loss"]+=.04
        params.update(top_speed_m_s=top,pwm_deadband=int(rng.integers(55,79)),seed=int(rng.integers(1000,999999)))
        # Training faults occur late enough to also collect healthy observations.
        fault_idx=i%6==4 or i%9==7
        fault=("stall_front","reverse_right","burst","stall_all")[i%4] if fault_idx else "none"
        calibrated=(i%13!=10)
        start=int(rng.integers(580,2500))
        enc=replace(BASE_ENC,counts_per_revolution=int(rng.integers(245,490)),wheel_diameter_mm=round(float(rng.uniform(57,65)),3),
                    diameter_factors=tuple(round(float(rng.uniform(.978,1.027)),5) for _ in range(4)),
                    meter_error=tuple(round(float(rng.uniform(-.04,.055)),5) for _ in range(4)),
                    wheel_slip=round(float(rng.uniform(.06,.31)),4),noise_probability=round(float(rng.uniform(0,.014)),5),
                    missed_probability=round(float(rng.uniform(0,.040)),5),seed=int(rng.integers(1000,999999)),
                    fault=fault,fault_from_ms=start,fault_to_ms=start+int(rng.integers(380,950)),calibrate=calibrated)
        shape=("original","tape","upper25")[i%3]
        ir_delay=int(rng.integers(0,5)) if i%3 else 0
        enc_delay=int(rng.integers(1,9)) if i%2 else 0
        jitter=int(rng.integers(1,3)) if i%3 else 0
        cases.append(Case(f"{split}-{i:02d}",replace(BASE,**params),enc,shape,ir_delay,enc_delay,jitter,battery))
    if split=="teacher_train":
        cases[0]=Case(f"{split}-nominal",BASE,replace(BASE_ENC,seed=int(rng.integers(1000,999999))))
    return cases


def split_manifest():
    values={name:generate(name) for name in DATA_SEEDS}
    all_cases=[c for cases in values.values() for c in cases]
    assert len({c.vehicle for c in all_cases})==len(all_cases)
    return {k:[asdict(c) for c in cases] for k,cases in values.items()}
