"""Matched corner initial states and complete laps with original scoring."""

from collections import deque
from contextlib import ExitStack
import ctypes as ct
from dataclasses import dataclass
import hashlib
import math
from struct import Struct

import numpy as np

from calibration36.geometry import Optics, read
from controller import Controller, ROOT
from encoder_model34 import WheelModel34
from evaluate import OFF_MS, WRONG_MS, ReversalAudit
from experiment import run_trial
from experiment35 import optics35
from map_speed41 import wrap
from track import Track, zone

from .controller import ControllerRevival
from .plant import RevivalVehicle


TRACK_PATH=ROOT/"track_model"
UPPER_MASK=ROOT/"results/sim36/geometry/upper_only.png"
SAMPLE=Struct("<IB6hB")
LIMIT_CORNER=2800
IO_FIELDS=("req_left","req_right","left12","left34","right12","right34","finish")


@dataclass(frozen=True)
class Corner:
    name: str
    entry: int
    exit: int
    side: int


CORNERS=(Corner("first_left",640,890,-1),Corner("bottom_lefts",1040,1480,-1),Corner("lower_u",1530,1910,1),
         Corner("upper_entry",2360,2625,-1),Corner("upper_u",2700,3080,1),Corner("top_lefts",3095,3805,-1))


def initialize(libs):
    global LIBS, TRACK, NARROW
    LIBS=libs
    TRACK=Track(TRACK_PATH)
    NARROW=Optics(read(UPPER_MASK,TRACK.size))


def mask(case):
    if case.geometry=="upper25": return NARROW
    if case.geometry=="tape": return optics35(TRACK,case.car)
    return TRACK.sensor


def actual(s):
    return s.left12,s.left34,s.right12,s.right34


def chassis_forward(car):
    return (car.vl+car.vr)/2


def tangent(s):
    ar=[max(0,s-9),min(TRACK.line.length,s+9)]
    dx=np.diff(np.interp(ar,TRACK.line.s,TRACK.line.x))[0]
    dy=np.diff(np.interp(ar,TRACK.line.s,TRACK.line.y))[0]
    return math.atan2(dy,dx)


class Observe:
    def __init__(self,policy,case):
        self.policy,self.case=policy,case
        self.wheels=WheelModel34(case.wheels)
        self.count_pipe=deque(maxlen=case.extra.encoder_delay_ms+1)
        self.meter=self.wheels.meter if case.wheels.calibrate else None
        self.resources=ExitStack()
        self.controller_class=Controller if policy.original else ControllerRevival
        self.stock=None
        self.old_counts=None
        self.car=None
        self.last=None
        self.triggered=0
        self.held=0
        self.guard_off=self.reverse_ms=self.neg_requests=self.zero=self.steer_switches=0
        self.dir=0
        self.strong_delta_ms=0
        self.derivative_range=0
        self.max_blanks=0
        self.blanks=0
        self.last_loss=None
        self.reacquisition=[]
        self.incident=0
        self.windows={s.name:{} for s in CORNERS}
        self.digest=hashlib.sha256()

    def car_factory(self,config,start):
        self.car=RevivalVehicle(config,start,self.case.extra)
        return self.car

    def start(self,ctl):
        if not self.policy.original:
            ctl.configure(self.policy)
            if self.meter: ctl.calibrate(self.meter)
        if self.policy.legacy and not self.policy.original:
            self.stock=self.resources.enter_context(Controller(LIBS,self.policy.name,selection=self.policy.legacy_selection))
        active=self.stock or ctl
        if self.policy.legacy=="13-default":
            self.old_counts=active.library.sim_old_counts
            self.old_counts.argtypes=(ct.POINTER(ct.c_uint16),)
            self.old_counts.restype=None

    def step(self,ctl,t,raw):
        self.count_pipe.append(tuple(self.wheels.counts))
        if self.old_counts:
            self.old_counts((ct.c_uint16*4)(*self.count_pipe[0]))
        if self.policy.original:
            out=ctl.step(t,raw)
        elif self.last is not None and raw!=15 and self.case.extra.jitter_ms and t%(41+self.case.extra.jitter_ms*3)<self.case.extra.jitter_ms:
            self.held+=1
            out=self.last
        else:
            if self.stock and raw!=15:
                old=self.stock.step(t,raw)
                ctl.external(1,old.req_left,old.req_right)
            elif self.stock:
                # The common firmware owns the raw stripe. Legacy non-stripe
                # steering is called verbatim, with no legacy stop latched.
                ctl.external(0,0,0)
            out=ctl.input(t,raw,self.count_pipe[0])
        self.last=out
        self.digest.update(SAMPLE.pack(t,raw,out.req_left,out.req_right,*actual(out),out.finish))
        return out

    def advance(self,car,tick):
        self.wheels.advance(car.vl,car.vr,car.dt,tick)

    def motion(self,t,car,raw,s,ch):
        if s.finish: return
        guard=int(bool(s.req_left and not ch[0]))+int(bool(s.req_right and not ch[2]))
        self.guard_off+=guard
        self.blanks=self.blanks+1 if guard else 0
        self.max_blanks=max(self.blanks,self.max_blanks)
        self.reverse_ms+=min(ch)<0
        self.neg_requests+=min(s.req_left,s.req_right)<0
        self.zero+=raw==0
        self.triggered+=bool(getattr(s,"intervention",0))
        self.derivative_range=max(self.derivative_range,abs(getattr(s,"derivative",0)))
        delta=ch[0]-ch[2]
        if abs(delta)>=30:
            direction=1 if delta>0 else -1
            self.steer_switches+=bool(self.dir and self.dir!=direction)
            self.dir=direction
        self.strong_delta_ms+=raw==6 and abs(delta)>=30
        if not raw:
            if self.last_loss is None: self.last_loss=t
        elif self.last_loss is not None:
            if t-self.last_loss>=12: self.reacquisition.append(t-self.last_loss)
            self.last_loss=None

    def observe(self,t,raw,s,truth,mpp):
        car=self.car
        if s.finish: return
        for corner in CORNERS:
            v=self.windows[corner.name]
            if "enter_ms" not in v and truth.farthest>=corner.entry:
                v.update(enter_ms=t,entry_m_s=chassis_forward(car),peak_cross_px=0.)
            if "enter_ms" in v and "exit_ms" not in v:
                v["peak_cross_px"]=max(v["peak_cross_px"],truth.distance)
                v["bad"]=bool(v.get("bad")) or bool(truth.wrong_at and t-truth.wrong_at[0]>=WRONG_MS) or bool(truth.off_at and t-truth.off_at[0]>=OFF_MS)
                if truth.farthest>=corner.exit:
                    v.update(exit_ms=t,exit_m_s=chassis_forward(car))

    def trace(self,s):
        return dict(request_derivative=getattr(s,"derivative",0),intervention=getattr(s,"intervention",0),
                    enc_diff_mm_s=getattr(s,"differential",None),enc_trusted=getattr(s,"encoder_trusted",0),
                    estimate_mm=getattr(s,"estimated_mm",None),model_yaw_deg_s=math.degrees(self.car.yaw),
                    **{f"cnt{i+2}":x for i,x in enumerate(self.count_pipe[0])})

    def event_key(self,s):
        return (getattr(s,"intervention",0),getattr(s,"encoder_trusted",0),getattr(s,"local_state",0))

    def summary(self):
        return dict(guard_side_ms=self.guard_off,guard_longest_ms=self.max_blanks,reverse_ms=self.reverse_ms,
                    reverse_req_ms=self.neg_requests,zero_ir_ms=self.zero,steering_sign_flips=self.steer_switches,
                    center_diff_ms=self.strong_delta_ms,applied_intervention_ms=self.triggered,jitter_hold_ms=self.held,
                    peak_derivative=self.derivative_range,loss_recovered=len(self.reacquisition),
                    recovery_median_ms=float(np.median(self.reacquisition)) if self.reacquisition else None,
                    pwm_sha256=self.digest.hexdigest())

    def corner_rows(self):
        rows=[]
        for i,corner in enumerate(CORNERS):
            v=self.windows[corner.name]
            start,end=v.get("enter_ms"),v.get("exit_ms")
            nxt=self.windows[CORNERS[i+1].name] if i+1<len(CORNERS) else {}
            rows.append(dict(mode=self.policy.name,case=self.case.name,corner=corner.name,
                 reached=int(start is not None),passed=int(end is not None and not v.get("bad")),
                 entry_ms=start,exit_ms=end,corner_ms=end-start if end is not None else None,
                 entry_m_s=v.get("entry_m_s"),exit_m_s=v.get("exit_m_s"),peak_cross_px=v.get("peak_cross_px"),
                 next_corner_passed=(int("exit_ms" in nxt and not nxt.get("bad")) if end is not None and i+1<len(CORNERS) else None)))
        return rows


def lap(task):
    policy,case,detail=task
    trial=Observe(policy,case)
    trial.prepare=trial.start
    try:
        main,trace,speeds=run_trial(LIBS,policy.name,case.name,case.car,TRACK,trace_ms=16 if detail else None,
                      candidate=policy.candidate,encoder=trial,optics_mask=mask(case),vehicle_factory=trial.car_factory,
                      observe_pose=trial.motion)
    finally:
        trial.resources.close()
    if main["reversal_violations"] and not policy.original:
        raise AssertionError((policy,case,main["reversal_violations"]))
    row=dict(family=policy.family,original=int(policy.original),axis=case.axis,level=case.level,axis_value=case.value,
             geometry=case.geometry,stratum=case.stratum,**main)
    return row,trace,speeds,trial.corner_rows()


@dataclass(frozen=True)
class Fixture:
    case: object
    corner: Corner
    speed: float

    @property
    def name(self): return f"{self.case.name}--{self.corner.name}"


def isolated(task):
    p,fixture,detail=task
    case,corner=fixture.case,fixture.corner
    trial=Observe(p,case)
    vehicle=trial.car_factory(case.car,TRACK.start)
    start=corner.entry-75
    heading=tangent(start)
    xx,yy=(float(np.interp(start,TRACK.line.s,v)) for v in (TRACK.line.x,TRACK.line.y))
    vehicle.h=heading+math.radians(case.car.start_heading_error_deg)
    offset=case.car.start_offset_mm/1000/vehicle.mpp
    vehicle.x=xx-math.sin(heading)*offset-vehicle.fore*math.cos(vehicle.h)
    vehicle.y=yy+math.cos(heading)*offset-vehicle.fore*math.sin(vehicle.h)
    vehicle.vl=vehicle.vr=fixture.speed
    optics=mask(case)
    signed=(vehicle.x,vehicle.y,vehicle.h,vehicle.vl,vehicle.vr)
    audit=ReversalAudit()
    progress=farthest=start
    window=np.flatnonzero((TRACK.line.s>=start-100)&(TRACK.line.s<=corner.exit+130))
    off_at=wrong_at=entry_ms=exit_ms=None
    first_off=first_wrong=None
    peak=0.; deficit=0.; overshoot=0.; exit_speed=0.
    recovered=None
    current_lost=None
    trace=[]
    prior_key=None
    try:
        with ControllerRevival(LIBS,p.name,selection=p.candidate.selection) as c:
            trial.start(c)
            for t in range(184):
                out=trial.step(c,t,6)
                trial.advance(vehicle,t)
            for step in range(LIMIT_CORNER):
                t=184+step
                ir,point,probes=vehicle.infrared(optics,t)
                s=trial.step(c,t,ir)
                outputs=actual(s)
                audit.remember(t,outputs)
                trial.motion(step,vehicle,ir,s,outputs)
                if not ir and current_lost is None: current_lost=step
                elif ir and current_lost is not None:
                    if (step-current_lost>=12 and recovered is None and ir in (2,4,6,8,12,1,3)):
                        recovered=step-current_lost
                    current_lost=None
                if step%4==0:
                    ordered,ds=TRACK.line._candidate(*point,window)
                    closest,d=TRACK.line.project(*point)
                    nearby=TRACK.race.hit(*point) or any(TRACK.race.hit(*f) for f in probes)
                    wrong=nearby and d<=TRACK.start.tape_px and abs(closest-progress)>110
                    if wrong:
                        if wrong_at is None: wrong_at=step
                        if first_wrong is None and step-wrong_at>=WRONG_MS: first_wrong=wrong_at
                    else: wrong_at=None
                    if nearby:
                        off_at=None
                        if abs(ordered-progress)<=36:
                            progress=ordered
                            farthest=max(farthest,ordered)
                    else:
                        if off_at is None: off_at=step
                        if first_off is None and step-off_at>=OFF_MS: first_off=off_at
                    if entry_ms is None and farthest>=corner.entry: entry_ms=step
                    if entry_ms is not None:
                        peak=max(peak,math.sqrt(ds))
                        error=corner.side*math.degrees(wrap(tangent(progress-vehicle.fore)-vehicle.h))
                        deficit=max(deficit,error); overshoot=max(overshoot,-error)
                    if farthest>=corner.exit and nearby:
                        exit_ms=step; exit_speed=chassis_forward(vehicle)
                ended=bool(s.finish or exit_ms is not None or step==LIMIT_CORNER-1 or
                           (off_at is not None and step-off_at>=440) or (wrong_at is not None and step-wrong_at>=440))
                key=(ir,*outputs,s.intervention)
                if detail and (ended or key!=prior_key or step%10==0):
                    prior_key=key
                    trace.append(dict(ms=step,x_px=vehicle.x,y_px=vehicle.y,heading_deg=math.degrees(vehicle.h),
                         yaw_deg_s=math.degrees(vehicle.yaw),v_left_m_s=vehicle.vl,v_right_m_s=vehicle.vr,ir=ir,
                         req_left=s.req_left,req_right=s.req_right,pwm_left=outputs[0],pwm_right=outputs[2],
                         derivative=s.derivative,intervention=s.intervention,enc_diff_mm_s=s.differential,progress_px=progress))
                if ended: break
                vehicle.step(outputs[0],outputs[2]); trial.advance(vehicle,t)
    finally:
        trial.resources.close()
    passed=exit_ms is not None and not s.finish and first_off is None and first_wrong is None
    assert not audit.violations
    return dict(mode=p.name,family=p.family,case=fixture.name,corner=corner.name,geometry=case.geometry,stratum=case.stratum,
         fixture=str(signed),approach_m_s=fixture.speed,passed=int(passed),corner_ms=exit_ms-entry_ms if passed else None,
         progress_px=farthest,end_ms=step,max_cross_px=peak,under_deg=deficit,over_deg=overshoot,exit_m_s=exit_speed if passed else None,
         recovery_ms=recovered,adjacent=int(first_wrong is not None),departure=int(first_off is not None),false_finish=int(s.finish>0),
         reversals=audit.count,violations=audit.violations,guard_side_ms=trial.guard_off,reverse_ms=trial.reverse_ms,
         steering_sign_flips=trial.steer_switches,peak_derivative=trial.derivative_range),trace
