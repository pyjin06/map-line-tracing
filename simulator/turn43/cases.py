"""Explicit, offset-controlled corners and disjoint synthetic vehicle splits."""

from dataclasses import dataclass, replace

import numpy as np

from encoder_model34 import EncoderConfig34
from experiment import NOMINAL


PLANT=replace(NOMINAL,max_ms=32000,map_m_per_px=.00075)
WHEELS=EncoderConfig34()
SEEDS={"corner":431201,"refine":431397,"development":431513,"independent":431829}


@dataclass(frozen=True)
class Case:
    name: str
    vehicle: object
    wheels: EncoderConfig34
    geometry: str

    @property
    def fault(self):
        return not self.wheels.calibrate or self.wheels.fault!="none"


@dataclass(frozen=True)
class Corner:
    name: str
    entry: int
    exit: int
    side: int


# Entry/exit from tangent changes in the original centerline. These are
# evaluation fixtures, never inputs to the C steering controller.
CORNERS=(Corner("first_left",640,890,-1),Corner("lower_lefts",1040,1510,-1),
         Corner("lower_u",1530,1910,1),Corner("after_mid",2360,2625,-1),
         Corner("upper_u",2700,3080,1),Corner("top_lefts",3095,3805,-1))


def randomized(label,n):
    rng=np.random.default_rng(SEEDS[label])
    intervals={"motor_rise_ms":(38,114),"motor_fall_ms":(28,103),"coast_ms":(51,116),"yaw_tau_ms":(17,50),
               "skid_loss":(.13,.34),"wheel_track_m":(.098,.122),"turn_efficiency":(.60,.90),
               "motor_bias":(-.075,.075),"sensor_pitch_mm":(12.8,18.2),"sensor_fore_mm":(42,57),
               "sensor_radius_mm":(1.95,2.8),"sensor_coverage":(.51,.72),"tape_width_mm":(21.5,28.5),
               "start_heading_error_deg":(-5.1,5.1),"start_offset_mm":(-4.5,4.5),"size_factor":(.92,1.10),
               "flip_probability":(.0001,.0041)}
    grid={k:(rng.permutation(n)+rng.random(n))/n for k in intervals}
    cases=[]
    for i in range(n):
        settings={k:round(lo+(hi-lo)*grid[k][i],7) for k,(lo,hi) in intervals.items()}
        battery=float(rng.uniform(.79,1.02))
        speed=float(rng.uniform(.91,1.14))*battery
        settings.update(top_speed_m_s=round(speed,5),pwm_deadband=int(rng.integers(57,81)),seed=int(rng.integers(1200,3**13)))
        missing=i%12==10
        injected=i%5==3 or i%11==6
        fault=("stall_front","burst","reverse_right","stall_all")[i%4] if injected else "none"
        start=int(rng.integers(460,2200))
        wheel=replace(WHEELS,seed=int(rng.integers(2000,3**13)),counts_per_revolution=int(rng.integers(235,510)),
            wheel_diameter_mm=round(float(rng.uniform(56.8,65.4)),4),
            wheel_slip=round(float(rng.uniform(.08,.30)),4),noise_probability=round(float(rng.uniform(.002,.018)),5),
            missed_probability=round(float(rng.uniform(.004,.040)),5),
            meter_error=tuple(round(float(rng.uniform(-.04,.055)),5) for _ in range(4)),
            fault=fault,fault_from_ms=start,fault_to_ms=start+int(rng.integers(420,1000)),calibrate=not missing)
        shape=("original","tape","upper25")[i%3]
        cases.append(Case(f"{label}-{i:02d}",replace(PLANT,**settings),wheel,shape))
    return cases


def lap_cases(split):
    return randomized(split,14 if split=="development" else 32)


@dataclass(frozen=True)
class CornerTest:
    window: Corner
    case: Case
    speed: float
    pace: str

    @property
    def name(self):
        return f"{self.window.name}-{self.pace}"


def corner_cases(refined=False):
    key="refine" if refined else "corner"
    physical=randomized(key,6*4)
    # Three controlled approach speeds share each corner's nominal vehicle.
    # Mixed compound conditions are a separate development slice.
    basic=[CornerTest(c,Case(f"nominal-{c.name}-{label}",PLANT,replace(WHEELS,seed=4312+i),"original"),speed,label)
           for i,c in enumerate(CORNERS) for label,speed in (("slow",.43),("mid",.62),("fast",.79))]
    if not refined:
        return basic+[CornerTest(CORNERS[4],replace(physical[7],geometry="upper25"),.70,"narrow")]
    use=[]
    for i,c in enumerate(CORNERS):
        for k,(pace,speed) in enumerate((("lag",.63),("offset",.70),("narrow",.72),("fault",.55))):
            car=physical[i*4+k]
            enc=replace(car.wheels,fault="stall_front" if k==3 else "none",fault_from_ms=255,fault_to_ms=580)
            car=replace(car,wheels=enc,geometry="upper25" if c==CORNERS[4] or pace=="narrow" else car.geometry)
            use.append(CornerTest(c,car,min(speed,car.vehicle.top_speed_m_s*.86),pace))
    return use
