"""Host control evaluated with either a causal fix or explicitly ideal inputs."""

from dataclasses import dataclass, replace
import math

import numpy as np

from map_speed41 import NOMINAL_PHYSICS, wrap

from .bridge import MARKS, OK, Model


@dataclass(frozen=True)
class Policy:
    name: str
    kind: str="reference"
    model: Model | None=None
    base: str="D-rate-trend"
    sigma_limit: float=54.
    trim: int=38
    cap: int=300

    @property
    def board(self):
        mode=self.name if self.kind=="reference" else self.base
        return "U-TURN" if mode=="D-rate-trend" else mode

    @property
    def trend(self):
        return (self.name if self.kind=="reference" else self.base)=="D-rate-trend"

    @property
    def oracle_diagnostic(self):
        return self.kind in {"oracle","plant","heading","yaw","s","pose"}


BASELINES=tuple(Policy(n) for n in ("BC300","U-TURN","ENC-L","ADAPTIVE","D-rate-trend","ENC"))
SHADOW=tuple(p for p in BASELINES if p.name in {"BC300","U-TURN","ENC-L","D-rate-trend"})
DIAGNOSTICS=(Policy("Oracle40-fast","oracle",base="U-TURN"),
             Policy("Oracle-plant-known","plant",base="U-TURN"))


@dataclass(frozen=True)
class Pose:
    s: float
    x: float
    y: float
    h: float
    yaw: float
    v: float
    sx: float
    sy: float


class MapControl:
    def __init__(self,profile):
        self.profile=profile
        self.params,self.path,self.kappa,self.caps=profile.oracle_profile("nominal_best")
        self.last_s=0.

    def sensor_progress(self,x,y,anchor,back=45,ahead=66):
        ds=self.profile.ds
        index=round(anchor/ds)
        ids=np.arange(index-back,index+ahead)
        coords=self.path[ids%len(self.path)]
        return float(ids[np.argmin(np.sum((coords-(x,y))**2,axis=1))]*ds)

    def pose(self,fix,front=.048,mpp=.00075):
        fore=front/mpp
        sx=fix.x+fore*math.cos(fix.h)
        sy=fix.y+fore*math.sin(fix.h)
        s=self.sensor_progress(sx,sy,fix.s+fore,8,11)
        return Pose(s,fix.x,fix.y,fix.h,fix.yaw,fix.v,sx,sy)

    def truth(self,car):
        # Only the explicit oracle diagnostic calls this method.
        fore=.048/NOMINAL_PHYSICS[0]
        sx=car.x+fore*math.cos(car.h)
        sy=car.y+fore*math.sin(car.h)
        self.last_s=self.sensor_progress(sx,sy,self.last_s)
        return Pose(self.last_s,car.x,car.y,car.h,car.yaw,(car.vl+car.vr)/2,sx,sy)

    def oracle(self,state,physics=NOMINAL_PHYSICS):
        # The original 40 law, factored at the pose boundary for matched-state substitutions.
        p=self.profile
        look,lt,fac,_,yaw_gain,blend,speed_gain,_=self.params
        mpp,top,width,eff,slip,dead=physics
        forward,h,s=state.v,state.h,state.s
        ahead=s+(look/1000+lt*max(0.,forward))/mpp
        tx,ty=p.interp(self.path,ahead)-(state.x,state.y)
        ld=max(.025,math.hypot(tx,ty)*mpp)
        alpha=wrap(math.atan2(ty,tx)-h)
        k=p.interp(self.kappa,s)/mpp
        dx,dy=p.interp(self.path,s+8)-p.interp(self.path,s-8)
        tangent=math.atan2(dy,dx)
        x,y=p.interp(self.path,s)
        lateral=(-(state.sx-x)*math.sin(tangent)+(state.sy-y)*math.cos(tangent))*mpp
        desired=tangent-math.atan(.048*k)
        reference=min(top*.99,p.interp(self.caps,s)*fac)*max(.45,1-abs(lateral)*12)
        pursuit=2*max(forward,.12)*math.sin(alpha)/ld
        heading=k*max(forward,.12)+10*wrap(desired-h)-30*lateral
        w=min(22.,max(-22.,(1-blend)*pursuit+blend*heading))
        effective=eff*(1-slip*min(1.,abs(forward)/top))
        diff=(w+yaw_gain*(w-state.yaw))*width/(2*max(.12,effective))
        v=min(max(0.,reference+speed_gain*(reference-forward)),top,max(0.,top-abs(diff)))
        diff=min(top,max(-top,diff))

        def pwm(value):
            return 0 if abs(value)<.005 else round(math.copysign(dead+(399-dead)*min(1.,abs(value)/top),value))

        return pwm(v+diff),pwm(v-diff)

    def diagnostic(self,policy,car,fix):
        true=self.truth(car)
        kind=policy.kind
        if kind=="oracle":
            return self.oracle(true)
        if kind=="plant":
            c=car.cfg
            return self.oracle(true,(car.mpp,c.top_speed_m_s,c.wheel_track_m,c.turn_efficiency,c.skid_loss,c.pwm_deadband))
        estimated=self.pose(fix,policy.model.front,policy.model.mpp)
        channels={"s":dict(s=estimated.s),"heading":dict(h=estimated.h),"yaw":dict(yaw=estimated.yaw),
                  "pose":dict(s=estimated.s,h=estimated.h,x=estimated.x,y=estimated.y,sx=estimated.sx,sy=estimated.sy)}
        return self.oracle(replace(true,**channels[kind]))

    def ready(self,policy,fix,raw,tick):
        return (bool(fix.flags&OK) and fix.ms>0 and tick-fix.ms<=max(20,policy.model.period*2)
                and fix.sigma_s<=policy.sigma_limit and fix.sigma_h<=.42 and raw not in (0,15,5,9,10,11,13))

    def assist(self,policy,fix,raw,tick):
        # This live candidate boundary contains no simulated vehicle or true pose.
        off=(0,0,0,-1,0,0)
        if not self.ready(policy,fix,raw,tick):
            return off
        est=self.pose(fix,policy.model.front,policy.model.mpp)
        if policy.kind=="estimated":
            return (1,*self.oracle(est),-1,0,0)
        p=self.profile
        progress=est.s%p.length
        next_mark,direction=min(MARKS,key=lambda m:(m[0]-progress)%p.length)
        distance=(next_mark-progress)%p.length
        now=p.interp(self.kappa,progress)
        preview=p.interp(self.kappa,progress+30)
        dx,dy=p.interp(self.path,progress+8)-p.interp(self.path,progress-8)
        heading=wrap(math.atan2(dy,dx)-est.h)
        lane_correction=0
        cap=-1
        region=0
        if policy.kind in ("brake","fusion","gated") and 8<distance<55+124*max(0.,fix.v):
            cap=policy.cap
        if policy.kind in ("lead","fusion","gated") and raw==6:
            rate=(.6*preview+.4*now)*policy.trim*420 + heading*policy.trim*.85
            if abs(now)+abs(preview)>.0028 and (abs(heading)<.31 or rate*heading>=0):
                lane_correction=round(min(policy.trim,max(-policy.trim,rate)))
        if policy.kind in ("region","gated"):
            upper=2760<=progress<3100
            lower=1440<=progress<1940
            if upper or lower:
                cap=policy.cap-(16 if upper else 0)
                region=(1 if now>=0 else -1)*(24 if lower else 36)
        if policy.kind=="gated" and (fix.alternative>.12 or fix.mismatch>.28):
            return off
        return (0,0,0,cap,lane_correction,region)
