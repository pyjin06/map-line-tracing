"""Score camera-equivalent motion on a shared ordered route, by video group."""

from dataclasses import dataclass
import math
from statistics import fmean as mean

import numpy as np

from track import ZONES
from .data import MIDRUN, TRAIN, number, split


STRAIGHT = {"depart","middle_straight","home_straight"}
UPPER = {"upper_entry","upper_u"}
MIN_POSE, MIN_MOVING = 15, 10
MISSING_SECTION_LOSS = 3.6


def bands(length):
    for i,(start,region) in enumerate(ZONES):
        end=ZONES[i+1][0] if i+1<len(ZONES) else length
        yield region,(start,end)


def percentiles(a,qs):
    a=a[np.isfinite(a)]
    return tuple(map(float,np.quantile(a,qs))) if len(a) else ()


def crossing(series, level):
    ix=np.flatnonzero(series.fit & np.isfinite(series.smooth[:,0]))
    if len(ix)<2:
        return None
    s=series.order[ix]
    crossing_at=np.flatnonzero((s[:-1]<=level)&(s[1:]>=level)&(s[1:]>s[:-1])&
                               ((series.t[ix[1:]]-series.t[ix[:-1]])<=.135))
    if not len(crossing_at):
        return None
    k=int(crossing_at[0])
    a,b=ix[k:k+2]
    f=(level-s[k])/(s[k+1]-s[k])
    return series.t[a]+f*(series.t[b]-series.t[a]),series.smooth[a]+f*(series.smooth[b]-series.smooth[a])


@dataclass
class Segment:
    poses: int
    moving: int
    yaw_count: int
    span: bool
    duration: float | None
    xy: np.ndarray
    speed: tuple
    acceleration: tuple
    yaw: tuple


def segment(series,ends):
    lo,hi=ends
    s=series.order
    in_zone=series.fit&(s>=lo)&(s<hi)
    steps=[crossing(series,v) for v in np.linspace(lo+.18*(hi-lo),hi-.18*(hi-lo),5)]
    span=all(v is not None for v in steps)
    dt=steps[-1][0]-steps[0][0] if span else None
    # Exclude stationary/occluded samples from moving speed and acceleration,
    # while keeping stops as separate observable location/outcome evidence.
    moving=in_zone&np.isfinite(series.speed)&(series.speed>=40)
    if span:
        elapsed=(series.t>=steps[0][0]-.10)&(series.t<=steps[-1][0]+.10)
        held=moving&elapsed
        if held.sum()>=MIN_MOVING:
            moving=held
    rotation=series.yaw[moving]
    n_yaw=int(np.isfinite(rotation).sum())
    return Segment(int(in_zone.sum()),int(moving.sum()),n_yaw,span,dt,
                   np.array([v[1] for v in steps]) if span else np.empty((0,2)),
                   percentiles(series.speed[moving],(.10,.50,.90)),
                   percentiles(series.accel[moving],(.10,.90)),
                   percentiles(abs(rotation),(.50,.90)) if n_yaw>=7 else ())


def sufficient(s):
    return s.span and s.poses>=MIN_POSE and s.moving>=MIN_MOVING and s.duration>=.10


def inputs(dataset,track,observed):
    plan, sections={},{}
    for vid,series in observed.items():
        for region,ends in bands(track.line.length):
            real=segment(series,ends)
            initial=dataset.initial.get((vid,region))
            group=split(vid)
            use=group in ("train","holdout") and sufficient(real)
            if group=="train" and initial is None:
                use=False
            reason="eligible" if use else "diagnostic_video" if group=="diagnostic" else (
                "no_supplied_common_span" if initial is None and group=="train" else "insufficient_ordered_motion_span")
            sections[vid,region]=real
            plan[vid,region]=dict(video=vid,split=group,group=TRAIN.get(vid,vid),controller=dataset.mode(vid),
                                  segment=region,segment_kind="straight" if region in STRAIGHT else "curve",
                                  admitted=int(use),reason=reason,bundle_initial_candidate=int(initial is not None),
                                  pose_samples=real.poses,moving_samples=real.moving,healthy_yaw_samples=real.yaw_count,
                                  first_crossing_span_s=real.duration,real_speed_p10_px_s=real.speed[0] if real.speed else None,
                                  real_speed_p50_px_s=real.speed[1] if real.speed else None,
                                  real_speed_p90_px_s=real.speed[2] if real.speed else None,
                                  real_accel_p10_px_s2=real.acceleration[0] if real.acceleration else None,
                                  real_accel_p90_px_s2=real.acceleration[1] if real.acceleration else None,
                                  real_abs_yaw_p50_deg_s=real.yaw[0] if real.yaw else None,
                                  real_abs_yaw_p90_deg_s=real.yaw[1] if real.yaw else None,
                                  sigma_map_px=dataset.uncertainty[vid],
                                  bundle_nominal_speed_ratio=initial["speed_ratio_real_to_sim"] if initial else None)
    return plan,sections


def section_score(real,sim,sigma):
    if not sufficient(sim):
        return MISSING_SECTION_LOSS, (None,)*5
    path=float(np.sqrt(np.mean(np.sum((sim.xy-real.xy)**2,axis=1))))
    timing=math.log(sim.duration/real.duration)
    speed=mean(abs(math.log(x/y)) for x,y in zip(sim.speed,real.speed))
    accel=mean(abs(x-y)/(650+abs(y)) for x,y in zip(sim.acceleration,real.acceleration)) if sim.acceleration and real.acceleration else None
    yaw=mean(abs(x-y)/(40+y) for x,y in zip(sim.yaw,real.yaw)) if sim.yaw and real.yaw else None
    cost=.75*min(path/(16+sigma),4.)+.9*min(abs(timing),2.3)+1.15*min(speed,2.3)
    if accel is not None:
        cost+=.25*min(accel,3.)
    elif real.acceleration:
        cost+=.25
    if yaw is not None:
        cost+=.35*min(yaw,3.)
    elif real.yaw:
        cost+=.35
    return cost,(path,timing,speed,accel,yaw)


def outcome(dataset,vid,sim,series,length):
    e=dataset.events[vid]
    expect_route=e["geometric_route_visible"]=="1"
    expect_upper="adjacent return line" in e["visual_event"] and e["event_segment_visual"]=="upper_u"
    # Chassis observation may end before the sensor-triggered stop. A near
    # complete ordered route is intentionally separate from firmware finish.
    reached=float(np.nanmax(series.order)) if np.isfinite(series.order).any() else 0.
    route=reached>=.94*length and sim["first_wrong_ms"] is None
    sim_zone=sim["wrong_segment"] or sim["departure_segment"] or sim["failure_segment"]
    is_upper=sim_zone in UPPER and not route
    event_frame=int(e["event_frame"])
    event_pose=dataset.frames[vid][event_frame]
    event_xy=np.array([number(e[k]) for k in ("x_map_px","y_map_px")])
    t=sim["first_wrong_ms"] if sim["first_wrong_ms"] is not None else sim["first_departure_ms"]
    if t is None:
        t=sim["end_ms"]
    ti=int(np.argmin(abs(series.t-t/1000)))
    dist=None
    if expect_upper and is_upper and event_pose["fit_pose"] and np.isfinite(event_xy).all():
        dist=float(np.linalg.norm(event_xy-series.xy[ti]))
    # This comparison is geometric only, with the sequential event and route
    # outcome scored independently from the camera's absolute timestamps.
    score=(1.15*int(expect_route!=route) if vid not in MIDRUN else 0.)
    score+=.8*int(expect_upper and not is_upper)
    if dist is not None:
        score+=.30*min(3.,dist/(35+dataset.uncertainty[vid]))
    return dict(video_geometric_route=int(expect_route),model_geometric_route=int(route),expected_upper_adjacent=int(expect_upper),
                model_upper_end=int(is_upper),event_model_px_distance=dist,
                modeled_event_section=sim_zone,route_event_loss=score,ordered_chassis_max_px=reached)


def compare(dataset,vid,model,sim,series,track,plan,reals,*,details=False):
    section_rows=[]
    costs={"straight":[],"curve":[]}
    matching=admitted=yaw_sections=0
    ratios=[]
    for name,ends in bands(track.line.length):
        r=reals[vid,name]
        include=bool(plan[vid,name]["admitted"])
        if not include and not details:
            continue
        s=segment(series,ends)
        if include:
            cost,err=section_score(r,s,dataset.uncertainty[vid])
            costs["straight" if name in STRAIGHT else "curve"].append(cost)
            admitted+=1
            matching+=int(sufficient(s))
            yaw_sections+=int(err[-1] is not None)
            if err[2] is not None:
                ratios.append(err[2])
        else:
            cost,err=None,(None,)*5
        if details:
            path,timing,speed,accel,yaw=err
            section_rows.append(dict(video=vid,model=model.name,section=name,eligible=int(include),
                real_t_s=r.duration,model_t_s=s.duration,real_pose=r.poses,model_pose=s.poses,
                real_moving=r.moving,model_moving=s.moving,real_yaw_n=r.yaw_count,model_yaw_n=s.yaw_count,
                path_rmse_map_px=path,duration_log_model_real=timing,speed_quantile_error=speed,
                accel_quantile_error=accel,yaw_quantile_error=yaw,
                real_speed_p50_map_px_s=r.speed[1] if r.speed else None,model_speed_p50_map_px_s=s.speed[1] if s.speed else None,
                real_speed_p90_map_px_s=r.speed[2] if r.speed else None,model_speed_p90_map_px_s=s.speed[2] if s.speed else None,
                real_speed_p10_map_px_s=r.speed[0] if r.speed else None,model_speed_p10_map_px_s=s.speed[0] if s.speed else None,
                real_accel_p10_map_px_s2=r.acceleration[0] if r.acceleration else None,
                model_accel_p10_map_px_s2=s.acceleration[0] if s.acceleration else None,
                real_accel_p90_map_px_s2=r.acceleration[1] if r.acceleration else None,
                model_accel_p90_map_px_s2=s.acceleration[1] if s.acceleration else None,
                real_abs_yaw_p50_deg_s=r.yaw[0] if r.yaw else None,model_abs_yaw_p50_deg_s=s.yaw[0] if s.yaw else None,
                real_abs_yaw_p90_deg_s=r.yaw[1] if r.yaw else None,model_abs_yaw_p90_deg_s=s.yaw[1] if s.yaw else None,
                section_loss=cost))
    events=outcome(dataset,vid,sim,series,track.line.length)
    strata=[mean(vals) for vals in costs.values() if vals]
    return dict(model=model.name,geometry=model.geometry,video=vid,split=split(vid),group=TRAIN.get(vid,vid),
                controller=sim["mode"],sections=admitted,matched_sections=matching,matched_yaw_sections=yaw_sections,
                straight_loss=mean(costs["straight"]) if costs["straight"] else None,
                curve_loss=mean(costs["curve"]) if costs["curve"] else None,
                motion_loss=mean(strata) if strata else None,
                loss=mean(strata)+events["route_event_loss"] if strata else None,
                mean_speed_quantile_log_error=mean(ratios) if ratios else None,
                official_video_verified=0,model_sensor_lap_ms=sim["lap_ms"],model_finish=sim["finish_class"],
                model_progress_percent=sim["progress_percent"],model_ended=sim["end_reason"],
                model_wrong_line=sim["wrong_segment"] or "",reversal_count=sim["reversal_count"],
                reversal_violations=sim["reversal_violations"],**events),section_rows


def pooled(rows):
    groups={}
    for r in rows:
        if r["loss"] is not None:
            groups.setdefault(r["group"],[]).append(r["loss"])
    values=[mean(v) for v in groups.values()]
    sections=sum(r["sections"] for r in rows)
    matching=sum(r["matched_sections"] for r in rows)
    return dict(loss=mean(values) if values else None,worst_group=max(values,default=None),groups=len(values),
                videos=len(rows),sections=sections,matched_sections=matching,coverage=matching/sections if sections else 0.,
                worst_video=max((r["loss"] for r in rows if r["loss"] is not None),default=None),
                matched_yaw_sections=sum(r["matched_yaw_sections"] for r in rows))
