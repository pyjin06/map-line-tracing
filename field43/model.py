"""Open-loop replay of the unmodified Vehicle plant and conditional model fitting."""

from dataclasses import asdict, dataclass, fields, replace
import json
import math
from pathlib import Path
from statistics import median
import sys

import numpy as np

from .motion import Calibration, encoder, meter
from .session import ROOT
from .telemetry import METERS, read_log
from .video import homography, read_poses, synchronize

sys.path.insert(0,str(ROOT/"simulator"))
from track import Start
from vehicle import Config, Vehicle


BASE = Config(map_m_per_px=.001)
COLS = ("left_m_s","right_m_s","forward_m_s","yaw_rad_s","x_mm","y_mm","heading_deg","travel_mm")
IDENTIFIABILITY = {
    "pwm_deadband":"Fixed prior. PWM200/300/399 cannot establish the low-duty threshold.",
    "top_speed_m_s":"Conditional on adopted deadband, gear/load, battery, and 1m wheel calibration.",
    "motor_bias":"Side wheel speed difference; common wheel slip cannot be discovered here.",
    "motor_fall_ms":"Only varied with a sustained lower, nonzero applied-PWM command. Zero commands inform coast_ms.",
    "coast_ms":"Effective decay in zero-applied-PWM observation; wheel travel and floor travel are separate.",
    "turn_efficiency/wheel_track_m":"Effective gain from floor video yaw. Width is held fixed to a measured width or a declared prior.",
    "skid_loss":"Fixed prior. A narrow set of turn speeds does not separate slip from wheel/ground gain.",
    "reverse_response":"Unidentified by the five fixed meter modes.",
    "geometry":"Recorded separately; the original Vehicle optical map has one isotropic scale. Open-loop plant uses mm floor coordinates.",
}


@dataclass
class Trial:
    meta: dict
    log: object
    wheels: list
    poses: list
    sync: object
    floor_fit_rmse_mm: float | None

    @property
    def name(self):
        return self.meta["trial_id"]

    @property
    def mode(self):
        return self.log.metadata["mode"]

    @property
    def category(self):
        return "straight" if self.mode.startswith("PWM") else "arc" if self.mode in METERS else "lap"


def load_trial(meta):
    log=read_log(meta["log_path"])
    if meta.get("log_key") and log.key!=meta["log_key"]:
        raise ValueError(f"{meta['trial_id']}: 연결 후 로그 내용이 바뀌었습니다")
    sync=synchronize(meta["sync_anchors"]) if meta.get("sync_anchors") else None
    projection,error=homography(meta["floor_points"]) if meta.get("floor_points") else (None,None)
    poses=read_poses(meta.get("pose_csv"),meta["trial_id"],sync=sync,projection=projection)
    if not sync and meta.get("pose_uncertainty_ms") is not None:
        resolution=float(meta["pose_uncertainty_ms"])
        if not math.isfinite(resolution) or resolution<=0:
            raise ValueError("외부 동기화 오차는 양수여야 합니다")
        for p in poses:
            p["sync_uncertainty_ms"]=resolution
            p["sync_extrapolated"]=0
    return Trial(meta,log,encoder(log,Calibration.from_trial(meta)),poses,sync,error)


def read_manifest(path):
    path=Path(path).resolve()
    meta=json.loads(path.read_text(encoding="utf-8-sig"))
    for row in meta["trials"]:
        for k in ("log_path","video_path","pose_csv"):
            if row.get(k):
                row[k]=str((path.parent/row[k]).resolve())
    return meta


def measured_geometry(trial):
    row=dict(trial.get("geometry",{}))
    for axis in ("x","y"):
        mm,px=row.get(f"map_reference_{axis}_mm"),row.get(f"map_reference_{axis}_px")
        if mm is not None and px is not None:
            mm,px=float(mm),float(px)
            if not all(math.isfinite(v) and v>0 for v in (mm,px)):
                raise ValueError("지도 기준거리와 픽셀 거리는 양수여야 합니다")
            row[f"map_scale_{axis}_mm_px"]=mm/px
    return row


def config(data):
    raw=data.get("parameters",data)
    known={f.name for f in fields(Config)}
    unknown=set(raw)-known
    if unknown:
        raise ValueError(f"Unknown Vehicle parameters {unknown}")
    out=replace(BASE,**raw)
    out.validate()
    return replace(out,map_m_per_px=.001,substeps=1,start_offset_mm=0,start_heading_error_deg=0)


def replay(trial, settings):
    if not trial.log.usable or trial.log.motion[0]["ms"]>10:
        raise ValueError("Open-loop에는 시작 부분이 포함된 정상 로그가 필요합니다")
    rows=trial.log.motion
    # Event rows remain forensic observations. The applied regular stream is
    # the declared input regardless of asynchronous events within the interval.
    first=rows[0]["ms"]
    last=rows[-1]["ms"]
    if last>32000:
        raise ValueError("Regular telemetry exceeds a 32s replay limit")
    heading=float(trial.meta.get("floor_heading_deg_at_start",0))
    if not math.isfinite(heading):
        raise ValueError("출발 방위는 유한한 각도여야 합니다")
    yaw0=math.radians(heading)
    start=Start(0,0,yaw0,1)
    car=Vehicle(settings,start)
    car.x=car.y=0
    result=np.empty((last+1,len(COLS)))
    index=0
    travel=0.
    command=(0,0)
    for ms in range(last+1):
        before=(car.vl+car.vr)/2
        result[ms]=(car.vl,car.vr,before,car.yaw,car.x,car.y,math.degrees(car.h),travel)
        if ms>=first and index<len(rows) and ms==rows[index]["ms"]:
            command=(rows[index]["applied_left"],rows[index]["applied_right"])
            index+=1
        car.step(*command)
        travel+=(before+(car.vl+car.vr)/2)/2  # metres/s integrated for 1ms, expressed in mm.
    return result


def circular(degrees):
    return (degrees+180)%360-180


def wheel_observations(trial):
    # At t, the encoder count difference is the mean motion over the previous interval.
    return [(prior["ms"],row["ms"],row["left_raw"]/1000,row["right_raw"]/1000)
            for prior,row in zip(trial.wheels,trial.wheels[1:]) if row["trusted"] and row["ms"]-prior["ms"]<=15]


def floor_observations(trial, last):
    return [p for p in trial.poses if p["log_time_ms"] is not None and 0 <= p["log_time_ms"] <= last
            and p["confidence"]>=.75 and p["sync_uncertainty_ms"] is not None and p["sync_uncertainty_ms"]<=70
            and (p["source"]=="manual" or trial.meta.get("auto_pose_reviewed") is True)]


def evaluate(trial, sequence, *, comparison=False, supplied_wheels=None):
    values={}
    out=[]
    observations=wheel_observations(trial) if supplied_wheels is None else supplied_wheels
    if observations:
        o=np.asarray(observations)
        start,end=o[:,0].astype(int),o[:,1].astype(int)
        wheel_integral=np.vstack((np.zeros(2),np.cumsum((sequence[1:,:2]+sequence[:-1,:2])/2,axis=0)))
        want=(wheel_integral[end]-wheel_integral[start])/(end-start)[:,None]
        values["wheel_speed_rmse_m_s"]=float(np.sqrt(np.mean((want-o[:,2:])**2)))
    poses=floor_observations(trial,len(sequence)-1)
    if not poses:
        return values,out
    times=np.array([p["log_time_ms"] for p in poses])
    ts=np.arange(len(sequence))
    prediction=np.column_stack([np.interp(times,ts,sequence[:,k]) for k in (2,3,4,5,7)])
    simulated_heading=np.interp(times,ts,np.unwrap(np.radians(sequence[:,6])))
    has_h=np.array([p["heading_deg"] is not None for p in poses])
    heading=np.array([p["heading_deg"] if p["heading_deg"] is not None else np.nan for p in poses])
    first_h=np.flatnonzero(has_h)
    offset=0.
    if len(first_h):
        anchor=first_h[0]
        offset=math.radians(heading[anchor])-simulated_heading[anchor]
        dh=circular(np.degrees(simulated_heading+offset)-heading)
        if len(first_h)>=2:
            # The anchored row itself has zero error by construction.
            values["floor_heading_rmse_deg"]=float(np.sqrt(np.mean(dh[first_h[1:]]**2)))
        a,b=first_h[:-1],first_h[1:]
        dt=(times[b]-times[a])/1000
        good=(dt>=.025)&(dt<=.150)
        if np.any(good):
            delta=np.radians(circular(heading[b]-heading[a]))
            predicted=simulated_heading[b]-simulated_heading[a]
            values["floor_yaw_rmse_rad_s"]=float(np.sqrt(np.mean(((delta-predicted)[good]/dt[good])**2)))
    xy=np.array([[p["axle_x_mm"],p["axle_y_mm"]] for p in poses],dtype=float)
    valid_xy=np.flatnonzero(np.isfinite(xy).all(axis=1))
    pred_xy=prediction[:,2:4].copy()
    observed_v,observed_yaw,observed_s={},{},{}
    for i,j in zip(first_h[:-1],first_h[1:]):
        dt=(times[j]-times[i])/1000
        if .025<=dt<=.150:
            observed_yaw[j]=math.radians(circular(heading[j]-heading[i]))/dt
    if len(valid_xy):
        q=valid_xy[0]
        co,si=math.cos(offset),math.sin(offset)
        pred_xy=(pred_xy-pred_xy[q])@np.array(((co,si),(-si,co)))+xy[q]
        if len(valid_xy)>=2 and (len(first_h) or "floor_heading_deg_at_start" in trial.meta):
            values["floor_position_rmse_mm"]=float(np.sqrt(np.mean(np.sum((pred_xy[valid_xy[1:]]-xy[valid_xy[1:]])**2,axis=1))))
        a,b=valid_xy[:-1],valid_xy[1:]
        dt=(times[b]-times[a])/1000
        good=(dt>=.025)&(dt<=.150)
        measured=np.linalg.norm(xy[b]-xy[a],axis=1)
        predicted=np.abs(prediction[b,4]-prediction[a,4])
        total=0.
        for i,j,length,interval in zip(a[good],b[good],measured[good],dt[good]):
            total+=length
            observed_s[j]=total
            observed_v[j]=length/interval/1000
        if np.any(good):
            values["floor_speed_rmse_m_s"]=float(np.sqrt(np.mean(((measured-predicted)[good]/dt[good]/1000)**2)))
        if len(measured):
            values["floor_observed_path_mm"]=float(np.sum(measured[good]))
            values["model_same_window_path_mm"]=float(np.sum(predicted[good]))
        m=meter(trial.log,trial.wheels)
        stop=m.get("first_coast_sample_ms") if m else None
        if stop is not None and times[-1]-stop>=150:
            ca=[(i,j) for i,j in zip(a,b) if times[i]>=stop and .025<=((times[j]-times[i])/1000)<=.150]
            if ca:
                values["floor_stop_window_mm"]=float(sum(np.linalg.norm(xy[j]-xy[i]) for i,j in ca))
                values["model_stop_window_mm"]=float(sum(abs(prediction[j,4]-prediction[i,4]) for i,j in ca))
    if comparison:
        for i,p in enumerate(poses):
            out.append(dict(log_time_ms=times[i],video_time_s=p["video_time_s"],observed_x_mm=p["axle_x_mm"],
                            observed_y_mm=p["axle_y_mm"],observed_heading_deg=p["heading_deg"],
                            predicted_x_mm=pred_xy[i,0],predicted_y_mm=pred_xy[i,1],
                            predicted_forward_m_s=prediction[i,0],predicted_yaw_rad_s=prediction[i,1],
                            predicted_heading_deg=circular(math.degrees(simulated_heading[i]+offset)),
                            predicted_distance_mm=prediction[i,4],observed_interval_speed_m_s=observed_v.get(i),
                            observed_interval_yaw_rad_s=observed_yaw.get(i),observed_interval_path_mm=observed_s.get(i)))
    return values,out


def split(trials):
    rows={"train":[],"holdout":[]}
    ignored={}
    seen=set()
    names=set()
    for t in trials:
        role=t.meta.get("role")
        if role not in rows:
            ignored[t.name]="role is not train or holdout"
            continue
        if t.name in names:
            raise ValueError("같은 시험 ID가 두 번 기록되어 있습니다")
        names.add(t.name)
        if t.log.key in seen:
            raise ValueError("중복 로그가 train/holdout 또는 여러 시험에 있습니다")
        seen.add(t.log.key)
        reasons={i["code"] for i in t.log.issues}
        incomplete=bool(reasons & {"stop_event_missing_or_invalid","sample_limit","missing_start","regular_gap"})
        shaft_faults=sum(bool(w["flags"]) for w in t.wheels)
        if (not t.log.usable or incomplete or shaft_faults>len(t.wheels)*.1 or
                t.log.metadata.get("stop_reason")=="METER_ABORT"):
            ignored[t.name]="incomplete, corrupted, aborted, or low encoder quality"
            continue
        if not all(t.meta.get(n) for n in ("session_id","battery_group","vehicle_id")):
            ignored[t.name]="session_id, battery_group and vehicle_id are required"
            continue
        rows[role].append(t)
    for key in ("session_id","battery_group"):
        if {t.meta[key] for t in rows["train"]}&{t.meta[key] for t in rows["holdout"]}:
            raise ValueError(f"{key} appears in both train and holdout")
    if len({t.meta["vehicle_id"] for r in rows.values() for t in r})>1:
        raise ValueError("하나의 차량 ID에서만 모델을 보정할 수 있습니다")
    return rows,ignored


def tune(trials, baseline):
    groups,ignored=split(trials)
    train,holdout=groups.values()
    report=dict(status="independent_validation_unavailable",baseline=asdict(baseline),candidate=None,accepted=False,
                identified=[],interpretation=IDENTIFIABILITY,train=[t.name for t in train],holdout=[t.name for t in holdout],
                ignored=ignored,tests=[],data_origin=("no_data" if not trials else "synthetic" if all(t.meta.get("synthetic") for t in trials)
                          else "mixed_unverified" if any(t.meta.get("synthetic") for t in trials) else "user_supplied_unverified"),
                geometry={t.name:measured_geometry(t.meta) for t in trials})
    straights=[t for t in train if t.category=="straight" and len(wheel_observations(t))>=40]
    if len(straights)<2:
        return report
    meters=[meter(t.log,t.wheels) for t in straights]
    steady=[(m["left_steady"],m["right_steady"],METERS[m["mode"]][0]) for m in meters
            if m and m.get("tail_samples",0)>=10 and m.get("left_steady",0)>0 and m.get("right_steady",0)>0]
    steady=[r for r in steady if r[2]>baseline.pwm_deadband]
    report["observed_steady_pwm"]=sorted({r[2] for r in steady})
    if len(report["observed_steady_pwm"])<2:
        return report
    wheel_top=[median([v[i]/1000*(399-baseline.pwm_deadband)/(v[2]-baseline.pwm_deadband)
                       for v in steady]) for i in (0,1)]
    if not all(.1<=k<=4 for k in wheel_top):
        return report | {"status":"steady_response_outside_supported_bounds"}
    total=sum(wheel_top)
    current=replace(baseline,top_speed_m_s=total/2,motor_bias=max(-.25,min(.25,(wheel_top[0]-wheel_top[1])/total)))
    widths=[float(t.meta.get("geometry",{}).get("wheel_track_mm")) for t in train if t.meta.get("geometry",{}).get("wheel_track_mm")]
    if widths:
        if not all(math.isfinite(w) and 20<=w<=1000 for w in widths) or max(widths)/min(widths)>1.08:
            raise ValueError("학습 시험의 실측 윤거 값이 맞지 않습니다")
        current=replace(current,wheel_track_m=median(widths)/1000)
    identified=["top_speed_m_s","motor_bias"]

    def error(t,c,key):
        return evaluate(t,replay(t,c),supplied_wheels=wheel_observations(t) if key=="wheel_speed_rmse_m_s" else [])[0].get(key)

    def search(c, key, choices, trials, metric):
        def loss(x):
            values=[error(t,replace(c,**{key:x}),metric) for t in trials]
            return sum(v*v for v in values if v is not None)/max(1,sum(v is not None for v in values))
        return replace(c,**{key:min(choices,key=loss)})

    for _ in range(2):
        for k,grid in (("motor_rise_ms",(22,32,42,55,68,83,100,125,155,200)),("coast_ms",(34,46,58,72,88,107,130,160,200))):
            current=search(current,k,grid,straights,"wheel_speed_rmse_m_s")
    identified.extend(("motor_rise_ms","coast_ms"))
    powered_drop=[]
    for t in train:
        run=0
        rows=t.log.motion
        for i,(a,b) in enumerate(zip(rows,rows[1:])):
            for side in ("left","right"):
                k="applied_"+side
                if 0<b[k]<a[k]-30:
                    target=b[k]
                    run=max(run,sum(1 for row in rows[i+1:i+12] if row[k]==target))
        if run>=10 and wheel_observations(t):
            powered_drop.append(t)
    if powered_drop:
        current=search(current,"motor_fall_ms",(20,29,40,54,69,88,110,140),powered_drop,"wheel_speed_rmse_m_s")
        identified.append("motor_fall_ms")
    turns=[]
    for t in train:
        if t.category!="arc":
            continue
        pose=floor_observations(t,t.log.motion[-1]["ms"])
        heading=[p for p in pose if p["heading_deg"] is not None]
        if len(heading)>=8 and abs(circular(heading[-1]["heading_deg"]-heading[0]["heading_deg"]))>=5 and error(t,current,"floor_yaw_rmse_rad_s") is not None:
            turns.append(t)
    if turns:
        for _ in range(2):
            current=search(current,"turn_efficiency",(.35,.45,.55,.65,.72,.78,.84,.90,1.),turns,"floor_yaw_rmse_rad_s")
            current=search(current,"yaw_tau_ms",(12,18,25,32,42,55,70,90),turns,"floor_yaw_rmse_rad_s")
        identified.extend(("turn_efficiency/wheel_track_m","yaw_tau_ms"))
    quality=[]
    criterion=("wheel_speed_rmse_m_s","floor_speed_rmse_m_s","floor_yaw_rmse_rad_s","floor_position_rmse_mm")
    for role,items in groups.items():
        for t in items:
            first,_=evaluate(t,replay(t,baseline))
            second,_=evaluate(t,replay(t,current))
            quality.append(dict(role=role,trial_id=t.name,category=t.category,baseline=first,candidate=second))
    metrics=[]
    for category in ("straight","arc","lap"):
        for key in criterion:
            rows=[r for r in quality if r["role"]=="holdout" and r["category"]==category and key in r["baseline"] and key in r["candidate"]]
            if rows:
                metrics.append(dict(category=category,metric=key,n=len(rows),
                                    baseline=median(r["baseline"][key] for r in rows),candidate=median(r["candidate"][key] for r in rows)))
    available=any(m["category"]=="straight" and m["metric"]=="wheel_speed_rmse_m_s" for m in metrics)
    available=available and (not turns or any(m["category"]=="arc" and m["metric"]=="floor_yaw_rmse_rad_s" for m in metrics))
    allowances=dict(wheel_speed_rmse_m_s=.01,floor_speed_rmse_m_s=.02,floor_yaw_rmse_rad_s=.15,floor_position_rmse_mm=15.)
    regressions=[dict(trial_id=r["trial_id"],metric=k,baseline=r["baseline"][k],candidate=r["candidate"][k])
                 for r in quality if r["role"]=="holdout" for k in criterion if k in r["baseline"] and k in r["candidate"]
                 and r["candidate"][k]>r["baseline"][k]*1.15+allowances[k]]
    accepted=available and not regressions and all(m["candidate"]<=m["baseline"]*1.05+1e-8 for m in metrics) and any(m["candidate"]<m["baseline"]*.95 for m in metrics)
    return report | dict(candidate=asdict(current),accepted=accepted,identified=identified,tests=quality,holdout_scores=metrics,
                         status=("accepted_open_loop" if accepted else "rejected_open_loop") if available else "independent_validation_unavailable",
                         candidate_yaw_gain_per_m=current.turn_efficiency/current.wheel_track_m,
                         holdout_lap_evidence=any(m["category"]=="lap" for m in metrics),
                         holdout_floor_lap_evidence=any(m["category"]=="lap" and m["metric"].startswith("floor_") for m in metrics),
                         independent_run_regressions=regressions,widths_from_measurement=widths)
