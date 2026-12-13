"""Run teachers and students against the unchanged plant, finish and evaluator."""

from collections import deque
from dataclasses import dataclass
from functools import partial
import math
from pathlib import Path
import random

import numpy as np

from calibration36.geometry import Optics, read
from controller import ROOT
from controller35 import build35
from controller41 import BASE41
from controller42 import build42, params42
from encoder_model34 import WheelModel34
from experiment import run_trial
from experiment35 import optics35
from map_speed41 import Oracle40Controller, Profile41, wrap
from oracle42 import Oracle42
from track import Track, ZONES, zone
from trial42 import Design, Trial42
from vehicle import Vehicle

from .bridge import ControllerAI, MODES, build, candidate

TEACHERS = ("Oracle40-fast","Oracle40-robust","Oracle40-no-speed-feedback")
REFERENCES = ("BC300","U-TURN","ENC-L","ADAPTIVE","D-rate-trend")
WORK = ROOT / "tests/out/ai43"
OUT = ROOT / "results/ai43"
ZONES_NAMES = [name for _,name in ZONES]
STRAIGHTS = {"depart","middle_straight","home_straight"}
SAMPLE_MS = 8
LIMIT = 145


@dataclass(frozen=True)
class Policy:
    name: str
    checkpoint: str = ""
    encoding: str = "pair"
    teacher: str = ""
    quant: int = 0
    seed: int = 0
    use_fault_shield: bool = True
    residual_limit: int = LIMIT

    def __post_init__(self):
        if not self.use_fault_shield:
            raise ValueError("Student trials require the encoder fault shield")


@dataclass(frozen=True)
class Job:
    policy: Policy
    case: object
    dataset: str
    detail: bool = False
    collect: bool = False
    label_teacher: str = "Oracle40-no-speed-feedback"
    teacher_mix: float = 0.
    save_path: str = ""
    ppo_sigma: float = 0.


class DelayedVehicle(Vehicle):
    def __init__(self,config,start,delay):
        super().__init__(config,start)
        self.delay=delay
        self.recent=deque(maxlen=delay+1)

    def infrared(self,sensor,tick):
        value,point,probes=super().infrared(sensor,tick)
        self.recent.append(value)
        return self.recent[0],point,probes


class DelayedWheels(WheelModel34):
    def __init__(self,config,delay):
        self.advancing=True
        super().__init__(config)
        # Keep WheelModel34's real counter internally. Expose the delayed
        # copy only at the sensor interface, not back into wheel integration.
        self.recent=deque((tuple(self.counts),),maxlen=delay+1)
        self.advancing=False

    @property
    def counts(self):
        return self.undelayed if self.advancing else self.recent[0]

    @counts.setter
    def counts(self,value):
        self.undelayed=value

    def advance(self,left,right,dt,tick):
        self.advancing=True
        super().advance(left,right,dt,tick)
        self.recent.append(tuple(self.counts))
        self.advancing=False


def open_teacher(profile,teacher):
    if teacher==TEACHERS[0]:
        return Oracle40Controller(profile,"nominal_best")
    if teacher==TEACHERS[1]:
        return Oracle40Controller(profile,"robust_best")
    if teacher==TEACHERS[2]:
        return Oracle42(profile,"no-speed-feedback")
    raise ValueError(f"Unknown oracle {teacher}")


class TrialAI(Trial42):
    def __init__(self,job,profile,track,libraries):
        p,case=job.policy,job.case
        board=Design("U-TURN") if p.teacher or p.checkpoint else Design(p.name)
        if p.name=="D-rate-trend" and not p.checkpoint:
            board=Design(p.name,"reference",tuning=params42(encoder=2))
        super().__init__(board,case.wheels,case.name,profile,track,libraries)
        self.job=job
        self.case_model=case
        self.policy=p
        self.is_ai=bool(p.teacher or p.checkpoint)
        self.learner=None
        if self.is_ai:
            self.controller_class=ControllerAI
            self.experimental=True
            self.wheel=DelayedWheels(case.wheels,case.enc_delay)
            if p.checkpoint:
                from .models import load_runtime
                self.learner=load_runtime(p.checkpoint,p.quant)
        elif self.wheel and case.enc_delay:
            self.wheel=DelayedWheels(case.wheels,case.enc_delay)
        self.teacher=open_teacher(profile,p.teacher or job.label_teacher) if p.teacher or job.collect else None
        self.teacher_command=(0,0)
        self.teacher_ok=False
        self.teacher_projection=None
        self.rng=random.Random(case.vehicle.seed+p.seed+7311)
        self.next_action=0
        self.next_teacher=0
        self.mix=False
        self.mix_next=0
        self.cache_truth=None
        self.prev_time=0
        self.ai_flags=0
        self.flag_ms=[0]*5
        self.counts_fault_ms=0
        self.feature_rows=[]
        self.episode_rows=[]
        self.last_snapshot=None
        self.teacher_on_policy_ticks=0
        self.rl_row=None
        self.rl_rows=[]
        self.rl_reward=0.
        self.rl_progress=0.
        self.rl_differential=0

    def prepare(self,controller):
        if not self.is_ai:
            super().prepare(controller)
            return
        quant_mode=2 if self.policy.quant else 1
        ctrl_kind=3 if self.policy.teacher else quant_mode
        needs_encoder=bool(self.learner and self.learner.layout.requires_encoder and self.policy.use_fault_shield)
        controller.select(ctrl_kind,MODES[self.policy.encoding],self.policy.residual_limit,int(needs_encoder))
        if self.case_model.wheels.calibrate and not controller.calibrate(self.wheel.meter):
            raise RuntimeError(f"Calibration outside Encoder34 bounds for {self.case_model.name}")
        if self.policy.quant:
            controller.configure_model(self.learner.network.pointer)

    def teacher_confidence(self,truth,tick,raw):
        if tick<160 or self.car is None or truth is None or truth.call_at is not None:
            return 0.,"skip"
        if raw==15 or truth.wrong_at is not None or truth.first_wrong is not None or truth.first_departure is not None:
            return 0.,"wrong_or_finished"
        length=self.track.line.length
        ordered_gap=abs((self.teacher.last_s-truth.progress+length/2)%length-length/2)
        if ordered_gap>72 or truth.distance>55 or (truth.off_at and tick-truth.off_at[0]>65):
            return 0.,"off_or_projection"
        if (self.car.vl+self.car.vr)<-.30:
            return 0.,"backward"
        dx,dy=self.profile.interp(self.teacher.path,self.teacher.last_s+8)-self.profile.interp(self.teacher.path,self.teacher.last_s-8)
        heading_delta=abs(wrap(math.atan2(dy,dx)-self.car.h))
        if heading_delta>1.80 or any(not -399<=v<=399 for v in self.teacher_command):
            return 0.,"heading_or_action"
        return (1.,"ordered") if truth.distance<25 and raw else (.48,"recovery")

    def step(self,controller,tick,raw):
        if not self.is_ai:
            return super().step(controller,tick,raw)
        if self.teacher and tick>=self.next_teacher:
            self.next_teacher=tick+4
            self.teacher_command=self.teacher.step(self.car,0)
        if self.policy.teacher:
            controller.set_command(self.teacher_command,teacher=True)
        due=tick>=self.next_action
        if due:
            width=self.case_model.jitter
            self.next_action=tick+SAMPLE_MS+(self.rng.randint(-width,width) if width else 0)
        if self.job.collect or self.learner:
            snapshot=controller.record(tick,raw,due,due and (self.job.collect or not self.policy.quant))
        if self.learner and self.job.teacher_mix and tick>=self.mix_next:
            self.mix_next=tick+96
            self.mix=self.rng.random()<self.job.teacher_mix
        if due and (self.job.collect or self.learner):
            if self.job.collect:
                self.last_snapshot=snapshot.copy()
            if self.learner and not self.policy.quant:
                if self.job.ppo_sigma:
                    if self.rl_row is not None:
                        self.rl_rows.append((*self.rl_row,self.rl_reward))
                    self.rl_reward=0.
                    latent,mean=self.learner.dense_state(snapshot)
                    action=mean+np.array([self.rng.gauss(0,self.job.ppo_sigma) for _ in range(2)],dtype=np.float32)
                    proposal=np.rint(np.clip(action,-5,5)*399).astype(np.int32)
                    self.rl_row=(latent,action,mean,0)
                else:
                    proposal=self.learner.command(snapshot)
                trust,_=self.teacher_confidence(self.cache_truth,tick,raw) if self.mix else (0.,"")
                if self.mix and trust>0.:
                    self.teacher_on_policy_ticks+=1
                    controller.set_command(self.teacher_command,teacher=True)
                else:
                    controller.set_command(proposal)
        last=controller.input(tick,raw,self.wheel.recent[0])
        self.last=last
        self.ai_flags,feedback=controller.result()
        if last.finish:
            self.ai_flags=0
        if due and self.rl_row is not None:
            self.rl_row=(*self.rl_row[:3],int(bool(self.ai_flags&1)))
        if self.wheel.fault_at(tick)!="none":
            self.counts_fault_ms+=1
        if due and self.job.collect and not last.finish:
            # Ground truth is used only to tag or bound the training label;
            # the window has already been read from the C telemetry interface.
            truth=self.cache_truth
            trust,reason=self.teacher_confidence(truth,tick,raw)
            sector=ZONES_NAMES.index(zone(max(0.,truth.progress),truth.length)) if truth else 0
            self.feature_rows.append(self.last_snapshot)
            self.episode_rows.append((tick,raw,*self.teacher_command,*feedback[:2],trust,sector,reason,feedback[2],
                                      last.left12,last.right12,int(self.mix)))
        return last

    def observe(self,ms,raw,sample,truth,mpp):
        super().observe(ms,raw,sample,truth,mpp)
        self.cache_truth=truth

    def motion_sample(self,ms,car,raw,sample,channels):
        super().motion_sample(ms,car,raw,sample,channels)
        elapsed=ms-self.prev_time
        self.prev_time=ms
        if not sample.finish and elapsed>0:
            for i in range(len(self.flag_ms)):
                self.flag_ms[i]+=elapsed*bool(self.ai_flags&(1<<i))
        if self.job.ppo_sigma and elapsed>0 and self.cache_truth and not sample.finish:
            truth=self.cache_truth
            advance=max(0.,truth.farthest-self.rl_progress)
            self.rl_progress=truth.farthest
            if truth.on_race and not (truth.wrong_at or truth.first_wrong or truth.first_departure):
                self.rl_reward+=3.*advance/truth.length
            diff=sample.req_left-sample.req_right
            self.rl_reward-=elapsed*(.00005+.00023*bool(truth.wrong_at or truth.off_at)+.00008*(raw==0))
            self.rl_reward-=.0008*(abs(diff-self.rl_differential)/798)
            self.rl_reward-=elapsed*.00015*bool((car.vl+car.vr)/2<-.10)
            self.rl_differential=diff

    def trace(self,sample):
        return {**super().trace(sample),"ai43_flags":self.ai_flags}

    def save(self,row):
        x=np.stack(self.feature_rows) if self.feature_rows else np.empty((0,32,29),dtype=np.int8)
        items=list(zip(*self.episode_rows)) if self.episode_rows else [[] for _ in range(13)]
        t,raw,l,r,bl,br,trust,sector,reason,fault,al,ar,mix=items
        path=Path(self.job.save_path)
        path.parent.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(path,x=x,tick=np.array(t,dtype=np.uint16),ir=np.array(raw,dtype=np.uint8),
                            teacher=np.column_stack((l,r)).astype(np.int16),base=np.column_stack((bl,br)).astype(np.int16),
                            applied=np.column_stack((al,ar)).astype(np.int16),confidence=np.array(trust,dtype=np.float32),
                            sector=np.array(sector,dtype=np.int8),reason=np.array(reason,dtype="U22"),
                            encoder_reason=np.array(fault,dtype=np.uint8),mixed=np.array(mix,dtype=np.uint8))
        reliable=np.array(trust)>0
        row.update(samples=len(t),eligible=int(np.sum(reliable)),recovery=int(np.sum(np.asarray(reason)=="recovery")),
                   confidence_rejections=int(len(t)-np.sum(reliable)),
                   teacher_label=self.policy.teacher or self.job.label_teacher,teacher_mix=self.job.teacher_mix,
                   teacher_override_intervals=self.teacher_on_policy_ticks,
                   dataset_file=path.name)

    def save_ppo(self,row):
        from .rl import terminal_reward
        terminal=terminal_reward(row)
        self.rl_rows.append((*self.rl_row,self.rl_reward+terminal))
        latent,action,mean,active,reward=zip(*self.rl_rows)
        path=Path(self.job.save_path)
        path.parent.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(path,latent=latent,action=action,mean=mean,active=active,reward=reward)
        row.update(ppo_rows=len(reward),policy_active=int(sum(active)),episode_reward=float(sum(reward)),terminal_reward=terminal,
                   dataset_file=path.name)


def build_all(work=WORK):
    return {**build35(work/"archived",BASE41),**build42(work/"reference42"),**build(work/"ai")}


def initialize(libraries):
    global LIBS, TRACK, PROFILE, NARROW
    LIBS=libraries
    TRACK=Track(ROOT/"track_model")
    PROFILE=Profile41(TRACK)
    NARROW=Optics(read(ROOT/"results/sim36/geometry/upper_only.png",TRACK.size))


def run(job):
    p=job.policy
    trial=TrialAI(job,PROFILE,TRACK,LIBS)
    c=job.case
    sensor={"original":TRACK.sensor,"upper25":NARROW}.get(c.shape)
    if sensor is None:
        sensor=optics35(TRACK,c.vehicle)
    selected=candidate(p.name) if trial.is_ai else trial.design.candidate
    result,trace,speeds=run_trial(LIBS,p.name,c.name,c.vehicle,TRACK,candidate=selected,encoder=trial,
                                 trace_ms=16 if job.detail else None,optics_mask=sensor,observe_pose=trial.motion_sample,
                                 vehicle_factory=partial(DelayedVehicle,delay=c.ir_delay) if c.ir_delay else Vehicle)
    metrics=dict(dataset=job.dataset,geometry=c.shape,case_has_fault=int(c.fault),encoding=p.encoding,quant=p.quant,seed=p.seed,
                 **result,**trial.metrics(result["end_ms"]),**trial.metrics42())
    metrics.update(zip(("model_on_ms","lost_fallback_ms","encoder_fallback_ms","mixed_fallback_ms","invalid_fallback_ms"),trial.flag_ms))
    metrics["injected_fault_ms"]=trial.counts_fault_ms
    if metrics["reversal_violations"]:
        raise RuntimeError(f"10ms protection check failed in {metrics['mode']} {metrics['case']}")
    sections=trial.sector_rows(job.dataset)
    for row in sections:
        row["mode"]=p.name
    if job.collect:
        trial.save(metrics)
    if job.ppo_sigma:
        trial.save_ppo(metrics)
    return metrics,trace,speeds,sections
