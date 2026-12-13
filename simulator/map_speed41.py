"""Reference speed envelopes and simulator-only position inputs."""

from dataclasses import dataclass
from functools import lru_cache
import json
import math

import numpy as np

from controller import ROOT


REFERENCE = ROOT/"results/sim41/reference"
ZONES = ((40,550),(2140,2330),(3920,4280))
NOMINAL_PHYSICS = (.00075,.95,.105,.78,.20,65)


@dataclass(frozen=True)
class SpeedPlan:
    source: str = "none"
    gain: float = 1.
    boost: int = 0
    safe_extra_px: int = 0
    zone: tuple = ()
    zone_cap: int = 0
    advance_px: int = 0
    middle: int = -1000
    position: str = "truth"
    uncertainty_px: int = 0
    local_landmarks: bool = False


@dataclass(frozen=True)
class Error:
    name: str = "exact"
    bias: int = 0
    drift: int = 0
    oscillation: int = 0
    delay_ms: int = 0
    missing_windows: bool = False
    wrong_sector: bool = False

    def shift(self, s, tick, length):
        y = s+self.bias+self.drift*max(0.,s)/length+self.oscillation*math.sin(tick/370.)
        if self.wrong_sector and 2350<=s<2950:
            y += 780
        return y

    def visible(self,tick):
        return not self.missing_windows or not (500<=tick<920 or 2650<=tick<3250)


def gaussian_periodic(values, sigma, order=0):
    radius=int(4*sigma+.5)
    offsets=np.arange(-radius,radius+1)
    kernel=np.exp(-.5*(offsets/sigma)**2)
    kernel/=kernel.sum()
    if order==1:
        kernel*=-offsets/sigma**2
    elif order==2:
        kernel*=offsets**2/sigma**4-1/sigma**2
    return sum(w*np.roll(values,int(k),axis=0) for k,w in zip(offsets,kernel))


def curvature(path,sigma,ds):
    d=gaussian_periodic(path,sigma/ds,1)/ds
    dd=gaussian_periodic(path,sigma/ds,2)/ds**2
    return (d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/np.maximum(np.linalg.norm(d,axis=1),1e-6)**3


def backwards(values, ds_px, physical_decel, mpp=.00075):
    result=np.r_[values,values[0]]
    for i in range(len(values)-1,-1,-1):
        result[i]=min(result[i],math.sqrt(result[i+1]**2+2*physical_decel*ds_px*mpp))
    return result[:-1]


def wheel_ceiling(k,mpp,top,width,eff,slip):
    lo=np.zeros_like(k)
    hi=np.full_like(k,top)
    for _ in range(40):
        v=(lo+hi)/2
        ok=v*(1+abs(k)*width/(2*mpp*eff*(1-slip*v/top)))<=top
        lo=np.where(ok,v,lo)
        hi=np.where(ok,hi,v)
    return lo


def distances_to_pwm(speed, gain=1.):
    return np.clip(np.rint(65+334*speed*gain/.95),0,399).astype(np.int16)


class Profile41:
    def __init__(self,track):
        self.length=track.line.length
        source=np.genfromtxt(REFERENCE/"profile39.csv",delimiter=",",names=True)
        self.grid=source["s_px"][:-1]
        self.ds=self.grid[1]
        assert abs(source["s_px"][-1]-self.length)<1e-6
        self.nominal=source["nominal_braking_envelope_m_s"][:-1]
        self.common=source["common_braking_envelope_m_s"][:-1]
        self.shape=np.column_stack((source["x_px"][:-1],source["y_px"][:-1]))
        oracle=json.loads((REFERENCE/"oracle40_frozen.json").read_text(encoding="utf-8"))
        self.oracle_params={key:oracle["parameters"][str(oracle[key])] for key in ("nominal_best","robust_best")}

    @lru_cache(maxsize=4)
    def geometry(self,sigma):
        return gaussian_periodic(self.shape,sigma/self.ds),curvature(self.shape,sigma,self.ds)

    @lru_cache(maxsize=4)
    def oracle_profile(self,which):
        p=self.oracle_params[which]
        path,k=self.geometry(p[-1])
        ceiling=wheel_ceiling(k,*NOMINAL_PHYSICS[:-1])
        return p,path,k,backwards(ceiling,self.ds,p[3])

    @lru_cache(maxsize=128)
    def caps(self,plan,radius):
        if plan.source=="nominal":
            source=self.nominal
        elif plan.source=="common":
            source=self.common
        elif plan.source.startswith("oracle"):
            source=self.oracle_profile("nominal_best")[3]
        else:
            source=np.full_like(self.nominal,.95)
        raw=distances_to_pwm(source,plan.gain)
        if plan.zone and plan.zone_cap:
            lo,hi=plan.zone
            inside=(self.grid>=lo-plan.advance_px)&(self.grid<=hi)
            raw[inside]=np.minimum(raw[inside],plan.zone_cap)
        width=math.ceil(radius/self.ds)
        if width:
            raw=np.minimum.reduce([np.roll(raw,i) for i in range(-width,width+1)])
        return raw

    def lookup(self,plan,s,radius=0):
        if s is None or not -12<=s<=self.length+12 or radius>100:
            return -1,0,-1000
        s=min(self.length,max(0.,s))
        caps=self.caps(plan,int(math.ceil(radius/5)*5))
        k=int(s/self.ds)%len(caps)
        cap=int(min(caps[k],caps[(k+1)%len(caps)]))
        margin=radius+plan.safe_extra_px
        boost=plan.boost if any(lo+margin<=s<=hi-margin for lo,hi in ZONES) else 0
        limit=cap if plan.source!="none" or plan.zone_cap else -1
        if limit>=0:
            boost=min(boost,limit)
        in_corner=plan.zone and plan.zone[0]+radius<=s<=plan.zone[1]-radius
        return limit,boost,plan.middle if in_corner else -1000

    def interp(self,a,s):
        q=s/self.ds
        i=math.floor(q)
        return a[i%len(a)]*(1-q+i)+a[(i+1)%len(a)]*(q-i)


class Oracle40Controller:
    """Original frozen pose policy, evaluated by the 37 drive/finish loop."""
    def __init__(self,profile,name):
        self.profile=profile
        self.params, self.path, self.kappa, self.caps=profile.oracle_profile(name)
        self.last_s=0.

    def step(self,car,error_s):
        if car is None:
            return (0,0)
        p=self.profile
        look,lt,fac,_,yaw_gain,blend,speed_gain,_=self.params
        mpp,top,width,eff,slip,dead=NOMINAL_PHYSICS
        forward=(car.vl+car.vr)/2
        h=car.h
        sx=car.x+.048/mpp*math.cos(h)
        sy=car.y+.048/mpp*math.sin(h)
        anchor=round(self.last_s/p.ds)
        indices=np.arange(anchor-45,anchor+66)
        positions=self.path[indices%len(self.path)]
        self.last_s=float(indices[np.argmin(np.sum((positions-(sx,sy))**2,axis=1))]*p.ds)
        lookup=self.last_s+error_s
        ahead=lookup+(look/1000+lt*max(0.,forward))/mpp
        tx,ty=p.interp(self.path,ahead)-(car.x,car.y)
        ld=max(.025,math.hypot(tx,ty)*mpp)
        alpha=wrap(math.atan2(ty,tx)-h)
        k=p.interp(self.kappa,lookup)/mpp
        dx,dy=p.interp(self.path,lookup+8)-p.interp(self.path,lookup-8)
        tangent=math.atan2(dy,dx)
        x,y=p.interp(self.path,lookup)
        lateral=(-(sx-x)*math.sin(tangent)+(sy-y)*math.cos(tangent))*mpp
        desired=tangent-math.atan(.048*k)
        reference=min(top*.99,p.interp(self.caps,lookup)*fac)*max(.45,1-abs(lateral)*12)
        pursuit=2*max(forward,.12)*math.sin(alpha)/ld
        heading=k*max(forward,.12)+10*wrap(desired-h)-30*lateral
        w=min(22.,max(-22.,(1-blend)*pursuit+blend*heading))
        cmd_yaw=w+yaw_gain*(w-car.yaw)
        effective=eff*(1-slip*min(1.,abs(forward)/top))
        diff=cmd_yaw*width/(2*max(.12,effective))
        v=min(max(0.,reference+speed_gain*(reference-forward)),top,max(0.,top-abs(diff)))
        diff=min(top,max(-top,diff))

        def pwm(value):
            return 0 if abs(value)<.005 else round(math.copysign(dead+(399-dead)*min(1.,abs(value)/top),value))
        return pwm(v+diff),pwm(v-diff)


def wrap(angle):
    return (angle+math.pi)%(2*math.pi)-math.pi
