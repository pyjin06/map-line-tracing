"""Matched observations with estimation errors scored against a separate truth stream."""

from dataclasses import replace
import math
from statistics import median

import numpy as np

from track import ZONES

from . import trial
from .bridge import (AMBIGUOUS, DAMPED, DR, Estimator, LANDMARK, MATCH, Model, OK, PARTICLE, RESAMPLED, ROUTE, SIGMA)


MODELS=(Model("A-raw",DR),Model("A-lag-slip",DAMPED),Model("B-current",MATCH,history=0),Model("B-history",MATCH),
        Model("C-sigma",SIGMA),Model("C-fast-yaw",SIGMA,yaw_tau=.009,turn_eff=.69),
        *(Model(f"D-pf{n}",PARTICLE,count=n) for n in (8,16,32,64,128)),
        Model("E-map",ROUTE,count=9),Model("E-landmark",ROUTE,count=9,landmarks=1),
        Model("E-compact",ROUTE,count=9,landmarks=1,compact=1))


def periodic(values):
    return (values+np.pi)%(2*np.pi)-np.pi


def stat(values,method=np.mean):
    clean=values[np.isfinite(values)]
    return round(float(method(clean)),5) if len(clean) else None


def sector(s):
    return np.searchsorted(np.array([k for k,_ in ZONES]),s%trial.TRACK.line.length,side="right")-1


def error_rows(name,case,mode,truth,fix,indices=None):
    if len(truth)!=len(fix["ms"]) or not np.array_equal(truth["ms"],fix["ms"]):
        raise AssertionError("Unmatched or future sample")
    tl=trial.TRACK.line.length
    s,e=truth["s"],truth["e"]
    es=fix["s"]-s
    ee=fix["e"]-e
    eh=np.degrees(periodic(fix["h"]-truth["h"]))
    ey=np.degrees(fix["yaw"]-truth["yaw"])
    exy=np.hypot(fix["x"]-truth["x"],fix["y"]-truth["y"])
    center=np.array([a for a,_ in trial.CORNERS])
    next_corner=np.mod(center-(s%tl)[:,None],tl)
    next_est=np.mod(center-(fix["s"]%tl)[:,None],tl)
    distance=next_corner.min(axis=1)
    ed=next_est.min(axis=1)-distance
    entry=(distance>0)&(distance<=86)&(truth["on_race"]!=0)
    difference=sector(fix["s"])!=sector(s)
    on_path=truth["on_race"].astype(bool)&(truth["distance"]<44)
    wrong=(np.abs(es)>110)&on_path
    line=trial.TRACK.line
    lane_gap=np.hypot(*(np.interp(fix["s"]%tl,line.s,a)-np.interp(s%tl,line.s,a) for a in (line.x,line.y)))
    other_tape=wrong&(np.abs((es+tl/2)%tl-tl/2)>110)&(lane_gap<=92)
    other_tape_events=other_tape&~np.r_[False,other_tape[:-1]]
    believe=fix["ok"].astype(bool)&((fix["sigma_s"]<=54))
    false=believe&((np.abs(es)>50)|(np.abs(eh)>20))
    in_band=(fix["lower"]<=s)&(fix["upper"]>=s)
    is_heading=np.isfinite(eh)
    wrong_basin_events=wrong&~np.r_[False,wrong[:-1]]
    phase_errors=difference&~np.r_[False,difference[:-1]]
    idx=np.flatnonzero(np.isin(sector(s),[0,4,8]))
    edges=np.flatnonzero(entry&~np.r_[False,entry[:-1]])
    recovery=[]
    for j in edges:
        if abs(es[j])<=28 and (not is_heading[j] or abs(eh[j])<=12):
            continue
        after=np.flatnonzero((s>s[j]+165)&(truth["ms"]>truth["ms"][j]))
        if not len(after):
            continue
        start=after[0]
        for r in range(start,len(s)):
            if truth["ms"][r]-truth["ms"][start]>900:
                break
            end=np.searchsorted(truth["ms"],truth["ms"][r]+48)
            if end<len(s) and np.all(np.abs(es[r:end+1])<=28) and np.all(~is_heading[r:end+1] | (np.abs(eh[r:end+1])<=12)):
                recovery.append((start,float(truth["ms"][r]-truth["ms"][start])))
                break
    if indices is None:
        take=np.ones(len(s),bool)
    else:
        take=indices
    if not np.any(take): return None
    update_ms=int(np.median(np.diff(truth["ms"]))) if len(s)>1 else 0
    first=int(np.argmax(take))
    def mae(v): return stat(np.abs(v[take]))
    def p95(v): return stat(np.abs(v[take]),lambda a:np.percentile(a,95))
    outside=on_path&take
    trusted=believe&take&outside
    selected_entry=entry&take
    recover=[time for i,time in recovery if take[i]]
    score=dict(estimator=name,case=case.name,driver=mode,stratum=case.stratum,geometry=case.geometry,n=int(take.sum()),
     first_ms=int(truth["ms"][first]),sample_ms=update_ms,s_mae_px=mae(es),s_rmse_px=stat(es[take]**2,lambda a:math.sqrt(np.mean(a))),
     s_p95_px=p95(es),s_max_px=stat(np.abs(es[take]),np.max),e_mae_px=mae(ee),e_p95_px=p95(ee),xy_mae_px=mae(exy),
     h_mae_deg=mae(eh),h_p95_deg=p95(eh),yaw_mae_deg_s=mae(ey),yaw_p95_deg_s=p95(ey),
     v_mae_m_s=mae(fix["v"]-truth["v"]),wheel_diff_mae_m_s=mae(fix["diff"]-truth["diff"]),
     entry_n=int(selected_entry.sum()),entry_s_mae_px=stat(np.abs(es[selected_entry])),entry_s_p95_px=stat(np.abs(es[selected_entry]),lambda a:np.percentile(a,95)),
     next_corner_mae_px=mae(ed),phase_wrong_ms=int(np.count_nonzero(take&difference)*update_ms),
     phase_errors=int(np.count_nonzero(phase_errors&take)),wrong_basin_events=int(np.count_nonzero(wrong_basin_events&take)),wrong_basin_ms=int(np.count_nonzero(wrong&take)*update_ms),
     adjacent_alias_events=int(np.count_nonzero(other_tape_events&take)),adjacent_alias_ms=int(np.count_nonzero(other_tape&take)*update_ms),
     s_band_coverage=stat(in_band[outside].astype(float)) if np.any(outside) else None,
     s_band_avg_width_px=stat((fix["upper"]-fix["lower"])[outside]),
     confident_fraction=float(trusted.sum()/max(1,outside.sum())),false_confident_ms=int(np.count_nonzero(false&trusted)*update_ms),
     false_confident_fraction=float(np.count_nonzero(false&trusted)/max(1,trusted.sum())),
     trusted_s_mae_px=stat(np.abs(es[trusted])),straight_s_mae_px=stat(np.abs(es[idx[take[idx]]])),
     recovered_corners=len(recover),recover_ms=median(recover) if recover else None,
     legacy_big_jumps=0,updates=int(take.sum()),probes_per_update=fix["probes"],draws_per_update=fix["draws"],
     resamples=fix["resamples"],landmarks=fix["landmarks"],ambiguous_ms=int(np.count_nonzero(fix["ambiguous"]&take)*update_ms))
    return score


def native_fix(lib,model,frames,truth,meter):
    raw=Estimator(lib,trial.MAP,model,meter).batch(frames)
    idx=np.searchsorted(truth["ms"],raw["ms"])
    bounded=idx<len(truth)
    sample=raw[bounded]
    common=truth[idx[bounded]]
    exact=sample["ms"]==common["ms"]
    sample,common=sample[exact],common[exact]
    if len(sample)==0:
        raise ValueError("Empty estimator replay")
    f=sample[-1]
    arrays={key:sample[key] for key in sample.dtype.names}
    arrays.update(ok=(sample["flags"]&OK)!=0,ambiguous=(sample["flags"]&AMBIGUOUS)!=0,
                  probes=round(float(f["probes"])/max(1,int(f["updates"])),3),draws=round(float(f["draws"])/max(1,int(f["updates"])),3),
                  resamples=int(f["resamples"]),landmarks=int(f["landmarks"]))
    return common,arrays


def old_fix(truth,name):
    rows=truth[truth["ms"]%16==0]
    raw=name=="legacy-raw"
    s=rows["raw_mm" if raw else "legacy_mm"].astype(float)/.75-64.
    sigma=(12+.08*np.abs(s+64)) if raw else (rows["legacy_uncertainty_mm"]/1.96/.75)
    empty=np.full(len(rows),np.nan)
    return rows,dict(ms=rows["ms"],s=s,e=empty,h=empty,yaw=empty,v=empty,diff=empty,x=empty,y=empty,
                     lower=s-1.96*sigma,upper=s+1.96*sigma,sigma_s=sigma,ok=rows["legacy_status"]==0,
                     ambiguous=np.zeros(len(rows),bool),probes=0,draws=0,resamples=0,landmarks=0)


def shadow_trial(job):
    policy,case,models,detail=job
    base,_,_,(frames,truth,meter)=trial.simulate((policy,case,False,True))
    models=(*models,"legacy-raw","legacy-anchor")
    scores=[]; segment=[]; traces={}; worst=[]
    for m in models:
        name=m if isinstance(m,str) else m.name
        sample,fix=old_fix(truth,name) if isinstance(m,str) else native_fix(trial.LIB,m,frames,truth,meter)
        score=error_rows(name,case,policy.name,sample,fix)
        if name=="legacy-anchor":
            score["legacy_big_jumps"]=int(np.count_nonzero(np.abs(np.diff(fix["s"]))>45.))
        scores.append(score)
        zones=sector(sample["s"])
        for j,(_,zn) in enumerate(ZONES):
            sub=error_rows(name,case,policy.name,sample,fix,zones==j)
            if sub is not None: segment.append(dict(zone=zn,**sub))
        error=np.abs(fix["s"]-sample["s"])
        w=int(np.argmax(error))
        ds=float((fix["s"][w]-sample["s"][w]))
        worst.append(dict(estimator=name,case=case.name,driver=policy.name,ms=int(sample["ms"][w]),zone=ZONES[int(zones[w])][1],
                     error_px=round(ds,4),truth_s=float(sample["s"][w]),estimate_s=float(fix["s"][w]),
                     sigma_s=float(fix["sigma_s"][w]),claimed=int(fix["ok"][w]),ir=int(sample["ir"][w])))
        if detail:
            traces[name]=trace_rows(sample,fix)
    return base,scores,segment,worst,traces


def trace_rows(sample,fix):
    rows=[]
    for i,r in enumerate(sample):
        def get(key):
            value=fix[key][i]
            return round(float(value),5) if np.isfinite(value) else None
        rows.append(dict(ms=int(r["ms"]),ir=int(r["ir"]),truth_x=round(float(r["x"]),4),truth_y=round(float(r["y"]),4),
                         truth_s=round(float(r["s"]),4),truth_e=round(float(r["e"]),4),truth_heading_deg=math.degrees(r["h"]),
                         truth_yaw_deg_s=math.degrees(r["yaw"]),truth_v=float(r["v"]),est_heading_deg=math.degrees(get("h")) if get("h") is not None else None,
                         est_yaw_deg_s=math.degrees(get("yaw")) if get("yaw") is not None else None,
                         **{f"est_{key}":get(key) for key in ("s","e","x","y","v","lower","upper","sigma_s")},
                         estimate_ready=int(fix["ok"][i]),legacy_status=int(r["legacy_status"]),
                         flags=int(fix["flags"][i]) if "flags" in fix else 0,
                         particle_ess=get("ess") if "ess" in fix else None,alternative_weight=get("alternative") if "alternative" in fix else None,
                         return_race_mask=int(r["on_race"])))
    return rows


def timings(models):
    return [replace(m,name=f"{m.name}@{ms}ms",period=ms) for m in models for ms in (4,8,16,32)]
