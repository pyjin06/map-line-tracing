"""Authoritative lap evaluation and dense observations from the mock C loop."""

import hashlib
import math
from struct import Struct

import numpy as np

from calibration36.geometry import Optics, read
from controller import ROOT
from controller35 import build35
from controller41 import BASE41
from encoder_model34 import WheelModel34
from experiment import run_trial
from experiment35 import optics35
from map_speed41 import Profile41, wrap
from track import Track
from trial42 import Trial42, Design

from .bridge import ControllerTurn, build

WORK=ROOT/"tests/out/turn43"
OUT=ROOT/"results/turn43"
BASE="c859833327046270965f92d7eddd61b7e9df1abc"
PWM=("left12","left34","right12","right34")
COMMAND_ROW=Struct("<IB6hB")
IR_SIDE=(0,1,1,1,-1,0,0,1,-1,0,0,0,-1,0,-1,0)
FIRM={1,3,8,12}


def initialize(libs):
    global LIBS, TRACK, OPTICS, PROFILE
    LIBS=libs
    TRACK=Track(ROOT/"track_model")
    PROFILE=Profile41(TRACK)
    OPTICS=Optics(read(ROOT/"results/sim36/geometry/upper_only.png",TRACK.size))


def optics(case):
    if case.geometry=="original": return TRACK.sensor
    if case.geometry=="upper25": return OPTICS
    return optics35(TRACK,case.vehicle)


def tangent(track,s):
    s=min(track.line.length-8,max(8.,s))
    ends=[s-8,s+8]
    dx=np.diff(np.interp(ends,track.line.s,track.line.x))[0]
    dy=np.diff(np.interp(ends,track.line.s,track.line.y))[0]
    return math.atan2(dy,dx)


def actual_channels(sample):
    return tuple(getattr(sample,name) for name in PWM)


def protected(sample):
    return int(bool(sample.req_left and not sample.left12))+int(bool(sample.req_right and not sample.right12))


def turn_trace(sample):
    return dict(archive_finish_latched=sample.finish,
                enc_diff_mm_s=sample.yaw,enc_diff_mm=sample.turn_mm,enc_forward_mm_s=sample.velocity,
                enc_trusted=sample.healthy,enc_reason=sample.reason,local_stage35=sample.local_state,
                enc_est_phase=sample.est_phase,enc_est_phase_trusted=sample.est_phase_trusted,
                turn_state=sample.turn_state,turn_side=sample.turn_side,turn_flags=sample.turn_flags,
                actual_turn_ms=sample.true_applied_ms,commit_diff_mm=sample.commit_diff_mm,commit_target_mm=sample.commit_target_mm,
                req_base_left=sample.baseline_req_left,req_base_right=sample.baseline_req_right,
                prior_steering42_flags=sample.prior_flags,enc_local35_intervention=int(bool(sample.local_action&8)),
                protected_sides=protected(sample))


class TrialTurn(Trial42):
    def __init__(self,policy,case,dense):
        super().__init__(Design("U-TURN"),case.wheels,case.name,PROFILE,TRACK,LIBS)
        self.policy,self.case_model=policy,case
        self.controller_class=ControllerTurn
        self.wheel=WheelModel34(case.wheels)
        self.experimental=True
        self.dense=[] if dense else None
        self.blanked=0
        self.flags_turn=[0]*8
        self.trusted_phases=0
        self.enc_local_ticks=0
        self.latest_truth=None
        self.command_digest=hashlib.sha256()

    def prepare(self,controller):
        controller.configure(self.policy)
        if self.wheel.cfg.calibrate:
            controller.calibrate(self.wheel.meter)

    def step(self,controller,tick,raw):
        self.last=controller.input(tick,raw,self.wheel.counts)
        self.flags42=self.last.prior_flags
        injected=self.wheel.fault_at(tick)!="none"
        self.fault_ticks+=injected
        if injected and self.first_injected_ms is None:
            self.first_injected_ms=tick
        if self.first_injected_ms is not None and self.known_fault_ms is None and self.last.reason>1:
            self.known_fault_ms=tick
        return self.last

    def observe(self,ms,raw,sample,truth,mpp):
        super().observe(ms,raw,sample,truth,mpp)
        self.latest_truth=truth
        self.healthy+=sample.healthy and not sample.finish

    def motion_sample(self,ms,car,raw,sample,channels):
        super().motion_sample(ms,car,raw,sample,channels)
        self.command_digest.update(COMMAND_ROW.pack(int(ms),raw,sample.req_left,sample.req_right,*channels,sample.finish))
        self.blanked+=protected(sample)
        self.trusted_phases+=sample.est_phase_trusted
        self.enc_local_ticks+=bool(sample.local_action&8) and not sample.finish
        for i in range(8): self.flags_turn[i]+=bool(sample.turn_flags&(1<<i))
        if self.dense is not None:
            t=self.latest_truth
            self.dense.append(dict(ms=int(ms),ir=raw,req_left=sample.req_left,req_right=sample.req_right,
                         pwm_left=channels[0],pwm_right=channels[2],body_heading_deg=round(math.degrees(car.h),4),
                         yaw_deg_s=round(math.degrees(car.yaw),4),forward_m_s=round((car.vl+car.vr)/2,5),
                         body_x_px=round(car.x,4),body_y_px=round(car.y,4),progress_px=round(t.progress,4),
                         segment=t.call_segment if sample.finish else self.section(t.progress),
                         centerline_error_px=round(t.distance,3),race_contact=int(t.on_race),
                         adjacent_projected=int(t.wrong_at is not None),**turn_trace(sample)))

    def section(self,s):
        from track import zone
        return zone(max(0.,s),TRACK.line.length)

    def trace(self,sample):
        return super().trace(sample)|turn_trace(sample)

    def extra(self):
        return dict(guard_off_side_ms=self.blanked,phase_known_ms=self.trusted_phases,
                    enc_local35_intervention_ms=self.enc_local_ticks,pwm_sequence_sha256=self.command_digest.hexdigest(),
                    **dict(zip(("turn_overlay_ms","turn_encoder_fallback_ms","turn_opposite_release_count","turn_timeout_count",
                                   "turn_course_ms","turn_exit_blend_ms","turn_previous_block_ms","turn_reacquired_count"),self.flags_turn)))


def one_lap(job):
    policy,case,label,detail,dense=job
    trial=TrialTurn(policy,case,dense)
    row,trace,speeds=run_trial(LIBS,policy.name,case.name,case.vehicle,TRACK,trace_ms=16 if detail else None,
                              candidate=policy.candidate,encoder=trial,optics_mask=optics(case),observe_pose=trial.motion_sample)
    if row["reversal_violations"]: raise AssertionError((policy,case,row["reversal_violations"]))
    row=dict(dataset=label,family=policy.family,geometry=case.geometry,condition_fault=int(case.fault),
             encoder_calibrated=int(case.wheels.calibrate),encoder_injection=case.wheels.fault,
             **row,**trial.metrics(row["end_ms"]),**trial.metrics42(),**trial.extra())
    sectors=trial.sector_rows(label)
    for s in sectors: s["mode"]=policy.name
    return row,trace,speeds,sectors,trial.dense


def libraries(work=WORK):
    return {**build35(work/"archive",BASE41),**build(work/"turn")}
