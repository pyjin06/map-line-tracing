"""30 Hz chassis observations, uncertainty and ordered progress for scoring only."""

from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np

from .data import number


FPS = 30


@lru_cache(maxsize=None)
def sg_weights(window, derivative):
    mid=window//2
    t=np.arange(-mid,mid+1,dtype=float)/FPS
    fit=np.linalg.pinv(np.column_stack((np.ones(window),t,t*t)))
    if derivative==0:
        coef=np.column_stack((np.ones(window),t,t*t))@fit
    else:
        coef=np.column_stack((np.zeros(window),np.ones(window),2*t))@fit
    return coef[mid],coef[:mid],coef[-mid:]


def savgol(values, window, derivative=0):
    """Quadratic Savitzky–Golay with edge polynomial interpolation."""
    vals=np.asarray(values,dtype=float)
    if len(vals)<window:
        return np.full_like(vals,np.nan)
    c,left,right=sg_weights(window,derivative)
    blocks=np.lib.stride_tricks.sliding_window_view(vals,window,axis=0)
    return np.concatenate((left@vals[:window],np.tensordot(blocks,c,axes=(-1,0)),right@vals[-window:]))


def groups(mask):
    ids=np.flatnonzero(mask)
    return np.split(ids,np.flatnonzero(np.diff(ids)>1)+1) if len(ids) else ()


class Recorder:
    """Resample from adjacent 1ms plant poses without supplying data to the firmware."""
    def __init__(self):
        self.frames=[]
        self.previous=None
        self.index=0

    def __call__(self, ms, car, raw, ctrl, channels):
        at = self.index*1000/FPS
        if ms+1.<at:
            return
        point=np.array([car.x,car.y,car.h])
        current=(raw,ctrl.req_left,ctrl.req_right,*channels,ctrl.finish)
        commands=current
        if ms>=at:
            if ms>at and self.previous is not None:
                old_t,old,older=self.previous
                delta=point-old
                delta[2]=(delta[2]+math.pi)%(2*math.pi)-math.pi
                point_out=old+delta*((at-old_t)/(ms-old_t))
                commands=older
            else:
                point_out=point
            self.frames.append((at/1000, *point_out, *commands))
            self.index+=1
        self.previous=(ms,point,current)


@dataclass
class Series:
    t: np.ndarray
    xy: np.ndarray
    smooth: np.ndarray
    speed: np.ndarray
    accel: np.ndarray
    yaw: np.ndarray
    heading: np.ndarray
    order: np.ndarray
    nearest: np.ndarray
    ambiguous: np.ndarray
    fit: np.ndarray
    signed_offset: np.ndarray
    inputs: np.ndarray | None = None


def ordered_projection(line, points, valid, supplied_jumps, *, tolerance):
    n=len(points)
    ordered=np.full(n,np.nan)
    nearest=np.full(n,np.nan)
    lateral=np.full(n,np.nan)
    ambiguous=supplied_jumps.copy()
    extended=np.tile(line.all,3)
    stations=np.concatenate((line.s-line.length,line.s,line.s+line.length))
    prev=prev_xy=None
    for i in np.flatnonzero(valid):
        xy=points[i]
        near,dglobal=line.project(*xy)
        nearest[i]=near
        if prev is None:
            prev=near-line.length if near>line.length-160 else near
        motion=np.linalg.norm(xy-prev_xy) if prev_xy is not None else 0.
        step=min(128.,max(56.,motion*2.1+26.))
        lo,hi=np.searchsorted(stations,[prev-step,prev+step])
        ids=extended[lo:hi]
        if not len(ids):
            continue
        dx=xy[0]-line.x[ids]
        dy=xy[1]-line.y[ids]
        f=np.clip((dx*line.dx[ids]+dy*line.dy[ids])/line.d2[ids],0,1)
        xx=dx-f*line.dx[ids]
        yy=dy-f*line.dy[ids]
        dist=np.hypot(xx,yy)
        k=int(np.argmin(dist))
        choice=stations[lo+k]+float(f[k]*line.ds[ids[k]])
        gap=abs((near-choice+line.length/2)%line.length-line.length/2)
        if gap>110 and dglobal+13<dist[k]:
            ambiguous[i]=True
        prev_xy=xy
        if dist[k]<=tolerance and not ambiguous[i]:
            ordered[i]=choice
            prev=choice
            s=ids[k]
            lateral[i]=(line.dx[s]*yy[k]-line.dy[s]*xx[k])/math.sqrt(line.d2[s])
    return ordered,nearest,ambiguous,lateral


def observe(line,t,xy,axis,axis_ratio,valid,jumps,*,tolerance,inputs=None):
    smooth=np.full_like(xy,np.nan)
    speed,accel,yaw,heading=(np.full(len(xy),np.nan) for _ in range(4))
    for ix in groups(valid):
        if len(ix)<13:
            continue
        smooth[ix]=savgol(xy[ix],13)
        velocity=savgol(xy[ix],13,1)
        v=np.linalg.norm(velocity,axis=1)
        a=savgol(v,13,1)
        speed[ix[6:-6]]=v[6:-6]
        accel[ix[6:-6]]=a[6:-6]
        travel=np.degrees(np.arctan2(velocity[:,1],velocity[:,0]))%360
        delta=(axis[ix]-travel+90)%180-90
        facing=np.isfinite(delta)&(v>50)&(abs(delta)<35)&(axis_ratio[ix]>=1.25)
        heading[ix[facing]]=(travel[facing]+delta[facing])%360
        for sub in groups(np.isfinite(axis[ix])&(axis_ratio[ix]>=1.25)):
            if len(sub)<11:
                continue
            angle = np.unwrap(np.radians(axis[ix[sub]]*2))/2
            rate = np.degrees(savgol(angle,11,1))
            retained=sub[5:-5]
            usable=facing[retained]&np.isfinite(speed[ix[retained]])
            yaw[ix[retained[usable]]]=rate[5:-5][usable]
    s,near,ambiguous,lateral=ordered_projection(line,xy,valid,jumps,tolerance=tolerance)
    return Series(t,xy,smooth,speed,accel,yaw,heading,s,near,ambiguous,
                  valid&~ambiguous&np.isfinite(s),lateral,inputs)


def real_series(dataset,vid,track):
    f=dataset.frames[vid]
    return observe(track.line,np.array([int(r["frame"])/FPS for r in f]),
                   np.array([(number(r["x_map_px"]),number(r["y_map_px"])) for r in f]),
                   np.array([number(r["axis_deg_mod180"]) for r in f]),
                   np.array([number(r["axis_ratio"]) for r in f]),
                   np.array([r["fit_pose"] for r in f]),
                   np.array([r["progress_jump_flag"]=="1" for r in f]),
                   tolerance=min(86., max(60.,2*dataset.uncertainty[vid])))


def sim_series(samples,track):
    a=np.asarray(samples)
    valid=np.ones(len(a),dtype=bool)
    return observe(track.line,a[:,0],a[:,1:3],np.degrees(a[:,3])%180,np.full(len(a),2.),
                   valid,~valid,tolerance=64.,inputs=a[:,4:].astype(int))
