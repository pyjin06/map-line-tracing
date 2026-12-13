"""Feed a position estimate or an oracle into the 41 host-only driver."""

from collections import deque
from dataclasses import dataclass
from statistics import median
import math

from compare38 import Trial38
from controller35 import board35
from controller41 import Controller41, map_candidate
from encoder_model34 import WheelModel34
from map_speed41 import Error, Oracle40Controller, SpeedPlan
from track import ZONES


@dataclass(frozen=True)
class Mode:
    name: str
    plan: SpeedPlan | None = None
    oracle: str = ""
    error: Error = Error()

    @property
    def candidate(self):
        return map_candidate(self.name) if self.plan is not None or self.oracle else board35(self.name)


class Trial41(Trial38):
    def __init__(self,mode,wheels,case,profile,track):
        super().__init__(mode.candidate,wheels,case)
        self.mode=mode
        self.profile=profile
        self.track=track
        self.using_odom=bool(mode.plan and mode.plan.position=="odometry")
        if self.experimental or mode.plan is not None or mode.oracle:
            self.experimental=True
            self.controller_class=Controller41
        if self.using_odom:
            self.wheel=WheelModel34(wheels)
        self.oracle_drive=Oracle40Controller(profile,mode.oracle) if mode.oracle else None
        self.location=0.
        self.history=deque(maxlen=90)
        self.errors=[]
        self.first_at={0:0.}
        self.max_out={"lower_u":0.,"upper_u":0.}
        self.seen=set()
        self.snapshot=(-1,0,-1000)
        self.position=None
        self.uncertainty=0
        self.finish_observation={}
        self.activity=[0,0,0]
        self.map_flags=0
        self.last_observe=None
        self.landmark_at=None
        self.landmark_used=set()
        self.offset_px=0.
        self.oracle_command=(0,0)

    def prepare(self, controller):
        if self.using_odom:
            if self.wheel.cfg.calibrate:
                controller.calibrate(self.wheel.meter)
        elif not self.experimental:
            super().prepare(controller)

    def project(self):
        if self.car is None:
            return 0.
        car=self.car
        x=car.x+car.fore*math.cos(car.h)
        y=car.y+car.fore*math.sin(car.h)
        s,error=self.track.line.project(x,y)
        length=self.track.line.length
        delta=(s-self.location+length/2)%length-length/2
        if error>32 or abs(delta)>45:
            return None
        self.location+=delta
        return self.location

    def odometry_position(self,ctl,tick,raw):
        mm,ok=ctl.odometry()
        if not ok or mm<0:
            self.landmark_at=None
            return None,0
        s=mm/.75+self.offset_px
        if self.mode.plan.local_landmarks:
            # Candidate physical landmarks are gated by both measured travel
            # and persistent IR turn direction. No evaluator signal is used.
            markers=((705,(8,12)),(1515,(1,3)),(2840,(1,3)),(3260,(8,12)))
            eligible=next((a for a,bits in markers if a not in self.landmark_used
                           and abs(s-a)<42 and raw in bits),None)
            if eligible is None:
                self.landmark_at=None
            elif self.landmark_at is None or self.landmark_at[0]!=eligible:
                self.landmark_at=(eligible,tick)
            elif tick-self.landmark_at[1]>=20:
                adjustment=.35*(eligible-s)
                self.offset_px+=adjustment
                s+=adjustment
                self.landmark_used.add(eligible)
                self.landmark_at=None
        margin=self.mode.plan.uncertainty_px+.012*max(0.,s) if self.mode.plan.uncertainty_px else 0.
        return s,margin

    def lookup_position(self,tick,s):
        error=self.mode.error
        self.history.append((tick,s))
        if not error.visible(tick):
            return None
        if error.delay_ms:
            old=next((p for t,p in reversed(self.history) if t<=tick-error.delay_ms),None)
        else:
            old=s
        return error.shift(old,tick,self.track.line.length) if old is not None else None

    def step(self,controller,tick,raw):
        if not self.experimental:
            return super().step(controller,tick,raw)
        if self.mode.oracle:
            if tick%4==0:
                d=self.mode.error.shift(self.oracle_drive.last_s,tick,self.track.line.length)-self.oracle_drive.last_s
                self.oracle_command=self.oracle_drive.step(self.car,d)
            controller.oracle(1,*self.oracle_command)
        else:
            if tick%4==0:
                if self.using_odom:
                    s,radius=self.odometry_position(controller,tick,raw)
                else:
                    s=self.lookup_position(tick,self.project())
                    radius=self.mode.plan.uncertainty_px
                self.position=s
                self.uncertainty=radius
                self.snapshot=self.profile.lookup(self.mode.plan,s,radius)
            controller.limit(*self.snapshot)
        values=self.wheel.counts if self.wheel else (0,0,0,0)
        self.last=controller.input(tick,raw,values)
        self.map_flags=controller.action() if not self.last.finish else 0
        return self.last

    def observe(self,ms,raw,s,truth,mpp):
        super().observe(ms,raw,s,truth,mpp)
        elapsed=0. if self.last_observe is None else ms-self.last_observe
        self.last_observe=ms
        for i in (0,1):
            if self.map_flags & (1<<i):
                self.activity[i]+=elapsed
        if self.mode.plan and self.position is None:
            self.activity[2]+=elapsed
        if self.position is not None and truth.on_race:
            self.errors.append(abs(self.position-truth.progress))
        for a,_ in ZONES[1:]:
            if truth.farthest>=a and a not in self.first_at:
                self.first_at[a]=ms
        if truth.lap_at is not None:
            self.first_at[self.track.line.length]=truth.lap_at
        for section,lo,hi in (("lower_u",1440,1940),("upper_u",2760,3100)):
            if lo<=truth.farthest<hi and lo-40<=truth.projected<=hi+40:
                line=self.track.line
                i=int((line.s.searchsorted(truth.projected,side="right"))-1)
                f=(truth.projected-line.s[i])/line.ds[i]
                x=truth.anchor[0]-(line.x[i]+f*line.dx[i])
                y=truth.anchor[1]-(line.y[i]+f*line.dy[i])
                signed=(-line.dy[i]*x+line.dx[i]*y)/math.sqrt(line.d2[i])
                self.max_out[section]=max(self.max_out[section],-signed)
                self.seen.add(section)
        if truth.call_at==ms and not self.finish_observation:
            self.finish_observation=dict(center_on_stripe=int(truth.in_finish),progress_px=truth.progress,
                                         x=truth.anchor[0],y=truth.anchor[1])

    def trace(self,sample):
        return dict(**super().trace(sample),map_estimate_px=self.position,
                    map_uncertainty_px=self.uncertainty,map_cap=self.snapshot[0],
                    map_boost=self.snapshot[1],map_overlay=self.map_flags)

    def metrics(self,end):
        values=super().metrics(end)
        return dict(**values,**{f"{k}_outside_px":v if k in self.seen else None for k,v in self.max_out.items()},
                    brake_ms41=self.activity[0],boost_ms41=self.activity[1],fallback_ms41=self.activity[2],
                    position_error_median_px=median(self.errors) if self.errors else None,
                    position_error_max_px=max(self.errors,default=None),landmarks_used=len(self.landmark_used),
                    finish_center_on_stripe=self.finish_observation.get("center_on_stripe"),
                    finish_progress_px=self.finish_observation.get("progress_px"),
                    finish_sensor_x=self.finish_observation.get("x"),finish_sensor_y=self.finish_observation.get("y"))

    def zone_times(self):
        boundaries=[*ZONES,(self.track.line.length,"finish")]
        for (a,name),(b,_) in zip(boundaries,boundaries[1:]):
            if a in self.first_at and b in self.first_at:
                yield name,self.first_at[b]-self.first_at[a]
