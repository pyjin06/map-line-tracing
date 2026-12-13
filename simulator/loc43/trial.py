"""Evaluate the archived C control loop. Truth is held on the evaluation side."""

from collections import deque
from dataclasses import replace
import hashlib
import math
from struct import Struct

import numpy as np

from calibration36.geometry import Optics, read
from controller import ROOT
from encoder_model34 import WheelModel34
from experiment import run_trial
from experiment35 import optics35
from map_speed41 import Profile41, wrap
from track import Track, zone
from vehicle import Vehicle

from .bridge import (FRAME_TYPE, ControllerLoc, Estimator, PackedMap, candidate)
from .steering import MapControl


ORIGINAL=ROOT/"track_model"
UPPER=ROOT/"results/sim36/geometry/upper_only.png"
OUTSIDE=Struct("<IB6hB")
CORNERS=((640,"first_left"),(1040,"lower_lefts"),(1440,"lower_u"),
         (2398,"after_mid"),(2760,"upper_u"),(3100,"top_lefts"))


def initialize(host,lib):
    global HOST, LIB, TRACK, MAP, PROFILE, NARROW
    HOST,LIB=host,lib
    TRACK=Track(ORIGINAL)
    MAP=PackedMap(TRACK)
    PROFILE=Profile41(TRACK)
    NARROW=Optics(read(UPPER,TRACK.size))


class DelayedVehicle(Vehicle):
    def __init__(self,config,start,lag_ms):
        super().__init__(config,start)
        self.delay=deque(maxlen=lag_ms+1)
        self.last_ir_tick=-1

    def infrared(self,mask,tick):
        raw,point,probes=super().infrared(mask,tick)
        if tick!=self.last_ir_tick:
            self.delay.append(raw)
            self.last_ir_tick=tick
        return self.delay[0],point,probes


def optics(case):
    if case.geometry=="upper25": return NARROW
    if case.geometry=="tape": return optics35(TRACK,case.car)
    return TRACK.sensor


def projection(x,y,h,ordered_sensor_s,fore):
    """Ordered axle reference for scoring, even when the nearest other tape is closer."""
    line=TRACK.line
    expected=(ordered_sensor_s-fore)%line.length
    i=int(np.searchsorted(line.s,expected))
    local=(i+np.arange(-74,75))%len(line.s)
    s,d2=line._candidate(x,y,local)
    s=ordered_sensor_s-fore+(s-(ordered_sensor_s-fore)+line.length/2)%line.length-line.length/2
    points=[np.interp(np.mod([s-7,s+7],line.length),line.s,axis) for axis in (line.x,line.y)]
    tangent=math.atan2(points[1][1]-points[1][0],points[0][1]-points[0][0])
    xm,ym=(float(np.interp(s%line.length,line.s,axis)) for axis in (line.x,line.y))
    e=-math.sin(tangent)*(x-xm)+math.cos(tangent)*(y-ym)
    return s,e,wrap(h-tangent),math.sqrt(d2)


def raw_trace(t, point, sensor, row, car, truth, legacy):
    ms=int(t)
    return (ms,car.x,car.y,car.h,car.yaw,(car.vl+car.vr)/2,car.vl-car.vr,*point,
            truth.progress,int(truth.on_race),sensor,legacy[0],legacy[1],legacy[2],legacy[3],legacy[4])


TRUTH_TYPE=np.dtype([(n,"f8" if n in {"x","y","h","yaw","v","diff","s","e","error_h","distance","sensor_s"} else "i4")
                     for n in ("ms","x","y","h","yaw","v","diff","s","e","error_h","distance","sensor_s",
                               "on_race","ir","raw_mm","legacy_mm","legacy_uncertainty_mm","legacy_status","legacy_phase")])


class Trial:
    controller_class=ControllerLoc

    def __init__(self,policy,case,capture):
        self.policy,self.case=policy,case
        self.wheel=WheelModel34(case.wheels)
        self.frames=np.empty(case.car.max_ms+1,dtype=FRAME_TYPE) if capture else None
        self.truth_rows=[]
        self.previous=(0,0,0,0)
        self.control=MapControl(PROFILE) if policy.kind!="reference" else None
        self.estimator=Estimator(LIB,MAP,policy.model,self.meter) if policy.model else None
        self.valid_start=False
        self.last_time=-1
        self.tick=0
        self.car=None
        self.truth=None
        self.last=None
        self.changes=[0]*4
        self.available=self.issued=self.fallback=self.updated=0
        self.command=(0,0,0,-1,0,0)
        self.digest=hashlib.sha256()
        self.delay=case.read_lag_ms

    @property
    def meter(self):
        return self.wheel.meter if self.wheel.cfg.calibrate else None

    def factory(self,cfg,start):
        self.car=DelayedVehicle(cfg,start,self.delay)
        return self.car

    def prepare(self,ctl):
        ctl.configure(self.policy.trend)
        if self.meter:
            ctl.calibrate(self.meter)

    def step(self,ctl,tick,raw):
        counts=self.wheel.counts
        self.tick=tick
        if self.frames is not None:
            self.frames[tick]=(tick,counts,*self.previous,raw,(0,0,0))
        if self.estimator:
            self.updated+=self.estimator.step(tick,raw,counts,self.previous)
        if self.control:
            p=self.policy
            if p.oracle_diagnostic:
                if tick%4==0:
                    model_fix=self.estimator.fix if self.estimator else None
                    if model_fix is None or model_fix.ms>0:
                        l,r=self.control.diagnostic(p,self.car,model_fix)
                        self.command=(1,l,r,-1,0,0)
                    else:
                        l,r=self.control.oracle(self.control.truth(self.car))
                        self.command=(1,l,r,-1,0,0)
            else:
                fix=self.estimator.fix
                self.available+=self.control.ready(p,fix,raw,tick)
                # Gate on every raw IR tick. Reuse the map decision between
                # estimator updates while allowing raw adverse evidence to cancel it.
                if self.control.ready(p,fix,raw,tick):
                    if self.last_time!=fix.ms or self.last_raw!=raw:
                        self.command=self.control.assist(p,fix,raw,tick)
                else:
                    self.fallback+=1
                    self.command=(0,0,0,-1,0,0)
                self.last_time,self.last_raw=fix.ms,raw
            self.issued+=bool(self.command[0] or self.command[3]>=0 or self.command[4] or self.command[5])
            ctl.override(*self.command)
        a=ctl.input(tick,raw,counts)
        self.last=a
        self.previous=(a.req_left,a.req_right,a.left12,a.right12)
        outputs=(a.left12,a.left34,a.right12,a.right34)
        self.digest.update(OUTSIDE.pack(tick,raw,a.req_left,a.req_right,*outputs,a.finish))
        for i in range(4): self.changes[i]+=bool(a.changed&(1<<i))
        return a

    def advance(self,car,tick):
        self.wheel.advance(car.vl,car.vr,car.dt,tick)

    def observe(self,ms,raw,a,truth,mpp):
        self.truth=truth
        if self.frames is not None and not a.finish:
            car=self.car
            pose=projection(car.x,car.y,car.h,truth.progress,car.fore)
            legacy=(a.raw_mm,a.old_s_mm,a.uncertainty_mm,a.old_lost,a.old_phase)
            self.truth_rows.append(raw_trace(ms,pose,raw,a,car,truth,legacy))

    def event_key(self,a):
        return (a.changed,a.old_lost,a.finish,a.local_state)

    def trace(self,a):
        fix=self.estimator.fix if self.estimator else None
        return dict(est_s=fix.s if fix else None,est_x=fix.x if fix else None,est_y=fix.y if fix else None,
                    est_heading_deg=math.degrees(fix.h) if fix else None,est_yaw_deg_s=math.degrees(fix.yaw) if fix else None,
                    true_yaw_deg_s=math.degrees(self.car.yaw),sigma_s=fix.sigma_s if fix else None,
                    est_flags=fix.flags if fix else 0,old_s_mm=a.old_s_mm,old_uncertainty_mm=a.uncertainty_mm,
                    encoder_trusted=a.trusted,loc_action=a.changed,local_stage=a.local_state,
                    **{f"cnt{i+2}":x for i,x in enumerate(self.wheel.counts)})

    def summary(self):
        return dict(oracle_intervention_ms=self.changes[0],brake_intervention_ms=self.changes[1],
                    lead_intervention_ms=self.changes[2],corner_intervention_ms=self.changes[3],
                    available_ms=self.available,eligible_command_ms=self.issued,fallback_ms=self.fallback,
                    estimator_updates=self.updated,pwm_sha256=self.digest.hexdigest())


def simulate(job):
    policy,case,detail,capture=job
    t=Trial(policy,case,capture)
    row,trace,speeds=run_trial(HOST,policy.name,case.name,case.car,TRACK,trace_ms=20 if detail else None,
                              candidate=candidate(policy.name,policy.board),encoder=t,optics_mask=optics(case),
                              vehicle_factory=t.factory)
    if row["reversal_violations"]:
        raise AssertionError((policy,case,row["reversal_violations"]))
    row=dict(kind=policy.kind,geometry=case.geometry,stratum=case.stratum,read_lag_ms=case.read_lag_ms,**row)
    data=(t.frames[:t.tick+1],np.array(t.truth_rows,TRUTH_TYPE),t.meter) if capture else None
    return row,trace,speeds,data
