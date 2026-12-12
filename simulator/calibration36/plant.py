"""Candidate plant assumptions in map units, with metric scale treated as a gauge."""

from dataclasses import dataclass, replace
import math
import random

from experiment import NOMINAL
from vehicle import Vehicle


REFERENCE_MPP = .00075
REFERENCE_SPEED = NOMINAL.top_speed_m_s / REFERENCE_MPP
REFERENCE_YAW = NOMINAL.turn_efficiency*REFERENCE_MPP/NOMINAL.wheel_track_m


@dataclass(frozen=True)
class Assumptions:
    name: str
    geometry: str = "nominal"
    map_top_px_s: float = REFERENCE_SPEED
    yaw_per_map_px: float = REFERENCE_YAW
    xy_ratio: float = 1.
    curved_drag: float = 0.
    rise_ms: float = 55.
    fall_ms: float = 40.
    coast_ms: float = 72.
    yaw_ms: float = 25.
    skid: float = .20
    deadband: int = 65
    pitch_px: float = 20.
    fore_px: float = 64.
    radius_px: float = 2.933333333333333
    metric_gauge: float = 1.
    turn_efficiency_gauge: float = .78
    unchanged_plant: bool = False

    def config(self):
        mpp=REFERENCE_MPP*self.metric_gauge
        wheel_track=self.turn_efficiency_gauge*mpp/self.yaw_per_map_px
        return replace(NOMINAL,map_m_per_px=mpp,top_speed_m_s=self.map_top_px_s*mpp,
                       turn_efficiency=self.turn_efficiency_gauge,wheel_track_m=wheel_track,
                       motor_rise_ms=self.rise_ms,motor_fall_ms=self.fall_ms,coast_ms=self.coast_ms,
                       yaw_tau_ms=self.yaw_ms,skid_loss=self.skid,pwm_deadband=self.deadband,
                       sensor_pitch_mm=self.pitch_px*mpp*1000,sensor_fore_mm=self.fore_px*mpp*1000,
                       sensor_radius_mm=self.radius_px*mpp*1000)


class Plant(Vehicle):
    def __init__(self,config,start,assumptions):
        super().__init__(config,start)
        self.assume=assumptions
        ratio=math.sqrt(assumptions.xy_ratio)
        self.mx,self.my=self.mpp*ratio,self.mpp/ratio
        self.phy_h=math.atan2(math.sin(start.heading_rad)*self.my,math.cos(start.heading_rad)*self.mx)
        fore=config.sensor_fore_mm/1000
        self.x=start.x-fore*math.cos(self.phy_h)/self.mx
        self.y=start.y-fore*math.sin(self.phy_h)/self.my

    def infrared(self,sensor_mask,tick):
        # The original optical vote and GPIO mapping, evaluated in physical
        # sensor coordinates before projecting through the two map scales.
        co,si=math.cos(self.phy_h),math.sin(self.phy_h)
        sx=self.x+self.cfg.sensor_fore_mm/1000*co/self.mx
        sy=self.y+self.cfg.sensor_fore_mm/1000*si/self.my
        a,b=-si*self.cfg.sensor_pitch_mm/1000/self.mx,co*self.cfg.sensor_pitch_mm/1000/self.my
        points=tuple((sx+i*a,sy+i*b) for i in (-1.5,-.5,.5,1.5))
        rx,ry=self.cfg.sensor_radius_mm/1000/self.mx,self.cfg.sensor_radius_mm/1000/self.my
        hit=sensor_mask.hit
        raw=0
        for bit,(x,y) in zip((8,4,2,1),points):
            on=hit(x,y)
            if rx:
                votes=on+hit(x-rx,y)+hit(x+rx,y)+hit(x,y-ry)+hit(x,y+ry)
                on=votes>=self.required_hits
            raw |= bit if on else 0
        return raw,(sx,sy),points

    def step(self,left_pwm,right_pwm):
        old=(self.vl+self.vr)/2
        self.vl=self._wheel(self.vl,left_pwm,1+self.cfg.motor_bias)
        self.vr=self._wheel(self.vr,right_pwm,1-self.cfg.motor_bias)
        v=(self.vl+self.vr)/2
        diff=self.vl-self.vr
        slip=self.cfg.skid_loss*min(1,abs(v)/self.cfg.top_speed_m_s)
        target=self.cfg.turn_efficiency*(1-slip)*diff/self.cfg.wheel_track_m
        self.yaw+=(target-self.yaw)*self.yaw_gain
        heading=self.phy_h+self.yaw*self.dt/2
        corner=1-self.assume.curved_drag*min(1.,abs(diff)/(.85*self.cfg.top_speed_m_s))
        travel=(old+v)/2*self.dt*corner
        self.x+=travel*math.cos(heading)/self.mx
        self.y+=travel*math.sin(heading)/self.my
        self.phy_h=(self.phy_h+self.yaw*self.dt+math.pi)%(2*math.pi)-math.pi
        self.h=math.atan2(math.sin(self.phy_h)/self.my,math.cos(self.phy_h)/self.mx)


def baseline(name,geometry):
    return Assumptions(name,geometry=geometry,unchanged_plant=True)


def search_design(geometries):
    """Main effects plus a seeded space-filling set in observable combinations."""
    candidates=[]
    for geometry in geometries:
        suffix="" if geometry=="nominal" else "_"+geometry
        for name,changes in (
            ("x_compressed",dict(xy_ratio=.86)), ("x_stretched",dict(xy_ratio=1.16)),
            ("pace_only",dict(map_top_px_s=985)), ("curved_drag",dict(curved_drag=.43)),
            ("weaker_yaw",dict(yaw_per_map_px=REFERENCE_YAW*.78)),
            ("slow_response",dict(rise_ms=95,fall_ms=75,coast_ms=110,yaw_ms=47)),
        ):
            candidates.append(Assumptions(name+suffix,geometry=geometry,**changes))
    rng=random.Random(3607)
    dimensions={
        "map_top_px_s":(875,1490),"yaw_per_map_px":(.0038,.0081),"xy_ratio":(.87,1.16),
        "curved_drag":(.08,.68),"rise_ms":(42,116),"fall_ms":(31,82),"coast_ms":(55,132),
        "yaw_ms":(20,62),"skid":(.12,.38),"pitch_px":(15,24),"fore_px":(46,79),
    }
    n=30
    steps={k:rng.sample(range(n),n) for k in dimensions}
    for i in range(n):
        args={k:round(a+(b-a)*(steps[k][i]+.5)/n,6) for k,(a,b) in dimensions.items()}
        candidates.append(Assumptions(f"range_{i+1:02d}",geometry=geometries[i%len(geometries)],
                                     deadband=(48,65,84)[i%3],**args))
    return candidates


def refine(roots):
    variants=[]
    for win in roots:
        for index,edit in enumerate((dict(curved_drag=min(.72,win.curved_drag+.12)),
                     dict(curved_drag=max(0.,win.curved_drag-.12)),dict(map_top_px_s=win.map_top_px_s*.92),
                     dict(map_top_px_s=win.map_top_px_s*1.08),dict(yaw_per_map_px=win.yaw_per_map_px*.89),
                     dict(yaw_per_map_px=win.yaw_per_map_px*1.11))):
            variants.append(replace(win,name=f"{win.name}_r{index+1}",**edit))
    return variants
