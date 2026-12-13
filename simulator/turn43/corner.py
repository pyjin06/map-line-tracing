"""Isolated corner comparisons with common pose, wheel speed and C warmup."""

import math

import numpy as np

from encoder_model34 import WheelModel34
from evaluate import OFF_MS, WRONG_MS, ReversalAudit
from map_speed41 import wrap
from vehicle import Vehicle

from . import lap
from .bridge import ControllerTurn


WARM_MS=184
LIMIT_MS=2600


class CornerEvaluation:
    def __init__(self,window,start):
        track=lap.TRACK
        self.track=track
        self.window=window
        self.start=self.progress=self.farthest=start
        self.prior_point=None
        self.travel=0.
        self.near=False
        self.contact=False
        self.offset=0.
        self.signed_angle_error=0.
        self.entered_at=None
        self.ended_at=None
        self.exit_speed=None
        self.max_cross=0.
        self.max_under=0.
        self.max_over=0.
        self.wrong_at=self.off_at=None
        self.wrong_events=0
        self.first_wrong=self.first_off=None
        self.firm_at=None
        self.center_at=None
        self.reacquired=None
        self.latest_mismatch=None
        self.projection=start
        self.near_ids=np.flatnonzero((self.track.line.s>=start-100)&(self.track.line.s<=window.exit+125))

    def observe(self,ms,raw,car,point,probes):
        k=self.track
        if self.prior_point is not None:
            self.travel+=math.dist(point,self.prior_point)
        self.prior_point=point
        s,dist=k.line.project(*point)
        self.projection=s
        self.contact=k.race.hit(*point) or any(k.race.hit(*p) for p in probes)
        self.near=self.contact and dist<=k.start.tape_px
        delta=s-self.progress
        bounded=abs(delta)<=min(50,4+2.7*self.travel)
        if self.near and bounded:
            self.travel=0.
            self.progress=s
            self.farthest=max(s,self.farthest)
        _,d2=k.line._candidate(*point,self.near_ids)
        self.offset=math.sqrt(d2)
        self.update_ground_truth(ms,self.near and abs(delta)>110)
        if self.entered_at is None and self.farthest>=self.window.entry:
            self.entered_at=ms
        ahead_axis=lap.tangent(k,self.progress-car.fore)
        self.signed_angle_error=self.window.side*math.degrees(wrap(ahead_axis-car.h))
        if self.entered_at is not None:
            self.max_cross=max(self.max_cross,self.offset)
            self.max_under=max(self.max_under,self.signed_angle_error)
            self.max_over=max(self.max_over,-self.signed_angle_error)
        self.line_evidence(ms,raw)
        if self.farthest>=self.window.exit and self.near and bounded and abs(self.signed_angle_error)<=48:
            self.ended_at=ms
            self.exit_speed=(car.vl+car.vr)/2

    def update_ground_truth(self,ms,wrong):
        if not self.contact:
            if self.off_at is None:
                self.off_at=ms
            if self.first_off is None and ms-self.off_at>=OFF_MS:
                self.first_off=self.off_at
        else:
            self.off_at=None
        if wrong:
            if self.wrong_at is None:
                self.wrong_at=ms
            if ms-self.wrong_at>=WRONG_MS and self.latest_mismatch!=self.wrong_at:
                self.latest_mismatch=self.wrong_at
                self.wrong_events+=1
                if self.first_wrong is None:
                    self.first_wrong=self.wrong_at
        else:
            self.wrong_at=None

    def line_evidence(self,ms,raw):
        if self.firm_at is None and self.farthest>=self.window.entry-45 and raw in lap.FIRM:
            self.firm_at=ms
        if self.firm_at is None:
            return
        if raw==6 and self.near and abs(self.signed_angle_error)<27 and self.offset<=22:
            if self.center_at is None:
                self.center_at=ms
            if self.reacquired is None and ms-self.center_at>=12:
                self.reacquired=ms
        else:
            self.center_at=None

    def expired(self,ms):
        return (self.off_at is not None and ms-self.off_at>=500) or (self.wrong_at is not None and ms-self.wrong_at>=500)


def columns(t,car,raw,ctrl,probes,truth):
    return dict(ms=t,x_px=round(car.x,3),y_px=round(car.y,3),heading_deg=round(math.degrees(car.h),3),
                yaw_deg_s=round(math.degrees(car.yaw),3),v_left_m_s=round(car.vl,5),v_right_m_s=round(car.vr,5),ir=raw,
                req_left=ctrl.req_left,req_right=ctrl.req_right,pwm_left=ctrl.left12,pwm_right=ctrl.right12,
                centerline_error_px=round(truth.offset,4),progress_px=round(truth.progress,4),projected_px=round(truth.projection,4),
                signed_heading_error_deg=round(truth.signed_angle_error,3),race_contact=int(truth.contact),
                corner=truth.window.name,**lap.turn_trace(ctrl),
                **{f"s{i+1}_{axis}_px":round(v,3) for i,probe in enumerate(probes) for axis,v in zip(("x","y"),probe)})


def one_corner(job):
    policy,fixture,detail=job
    case=fixture.case
    cfg=case.vehicle
    w=fixture.window
    tr=lap.TRACK
    car=Vehicle(cfg,tr.start)
    mask=lap.optics(case)
    wheels=WheelModel34(case.wheels)
    audit=ReversalAudit()
    start=w.entry-64
    axis=lap.tangent(tr,start)
    x,y=(float(np.interp(start,tr.line.s,data)) for data in (tr.line.x,tr.line.y))
    offset=cfg.start_offset_mm/1000/car.mpp
    car.h=axis+math.radians(cfg.start_heading_error_deg)
    car.x=x-math.sin(axis)*offset-car.fore*math.cos(car.h)
    car.y=y+math.cos(axis)*offset-car.fore*math.sin(car.h)
    car.vl=car.vr=fixture.speed
    scored=CornerEvaluation(w,start)
    pose_code=f"{car.x:.6f}/{car.y:.6f}/{car.h:.6f}/{fixture.speed:.6f}"
    dense=[]
    guards=active=fallback=coasting=0
    prior_trace=None
    fault_ticks=0
    with ControllerTurn(lap.LIBS,policy.name,selection=policy.candidate.selection) as ctl:
        ctl.configure(policy)
        if case.wheels.calibrate:
            ctl.calibrate(wheels.meter)
        # Matched measured approach speed; the controller's preamble is the
        # same synthetic centered straight in every replay. No preset corner
        # stage, heading or map progress is given to C.
        for t in range(WARM_MS):
            sample=ctl.input(t,6,wheels.counts)
            wheels.advance(fixture.speed,fixture.speed,car.dt,t)
        warm=(sample.req_left,sample.req_right,sample.left12,sample.right12,sample.healthy,*wheels.counts)
        initial=pose_code+":"+",".join(map(str,warm))
        for t in range(LIMIT_MS):
            tick=t+WARM_MS
            raw,point,probes=car.infrared(mask,tick)
            ctrl=ctl.input(tick,raw,wheels.counts)
            audit.remember(tick,lap.actual_channels(ctrl))
            guards+=lap.protected(ctrl)
            active+=bool(ctrl.turn_flags&1)
            fallback+=bool(ctrl.turn_flags&2)
            coasting+=not ctrl.left12 and not ctrl.right12
            fault_ticks+=wheels.fault_at(tick)!="none"
            if t%4==0 or ctrl.finish:
                scored.observe(t,raw,car,point,probes)
            ended=bool(ctrl.finish or scored.ended_at is not None or scored.expired(t) or t==LIMIT_MS-1)
            key=(raw,ctrl.turn_state,ctrl.turn_flags,ctrl.healthy,ctrl.left12,ctrl.right12)
            if detail and (ended or key!=prior_trace or t%8==0):
                dense.append(columns(t,car,raw,ctrl,probes,scored))
                prior_trace=key
            if ended:
                break
            car.step(ctrl.left12,ctrl.right12)
            wheels.advance(car.vl,car.vr,car.dt,tick)
    passed=scored.ended_at is not None and scored.first_wrong is None and scored.first_off is None and not ctrl.finish
    if audit.violations:
        raise AssertionError((policy.name,fixture.name,audit.violations))
    return dict(mode=policy.name,family=policy.family,window=w.name,case=fixture.name,pace=fixture.pace,
                approach_m_s=fixture.speed,geometry=case.geometry,condition_fault=int(case.fault),matched_initial=initial,
                passed=int(passed),end_ms=t,entry_ms=scored.entered_at,
                corner_ms=scored.ended_at-scored.entered_at if passed else None,exit_m_s=scored.exit_speed if passed else None,
                progress_px=round(scored.farthest,3),progress_fraction=round((min(scored.farthest,w.exit)-start)/(w.exit-start),4),
                max_cross_px=round(scored.max_cross,3) if scored.entered_at is not None else None,
                max_under_deg=round(scored.max_under,3) if scored.entered_at is not None else None,
                max_over_deg=round(scored.max_over,3) if scored.entered_at is not None else None,
                exit_heading_error_deg=round(scored.signed_angle_error,3) if passed else None,
                reacquire_ms=scored.reacquired-scored.firm_at if scored.reacquired is not None else None,
                first_wrong_ms=scored.first_wrong,first_departure_ms=scored.first_off,adjacent_events=scored.wrong_events,
                finish_called=int(bool(ctrl.finish)),reversal_count=audit.count,minimum_off_ms=audit.minimum,
                reversal_violations=audit.violations,guard_off_side_ms=guards,both_off_ms=coasting,
                overlay_ms=active,fallback_ms=fallback,fault_injected_ms=fault_ticks,encoder_healthy=int(ctrl.healthy)),dense
