"""Audit the supplied archives and replay their frozen configurations."""

import argparse
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import stat
import sys
from zipfile import ZipFile

import numpy as np

from controller import ROOT
from map_speed41 import backwards, curvature, wheel_ceiling
from simulate import write_csv
from track import Track
from vehicle import Config, Vehicle


OUT=ROOT/"results/sim41"
WORK=ROOT/"tests/out/sim41/incoming"
REF=OUT/"reference"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def json_out(path, data):
    path.write_text(json.dumps(data,indent=2,ensure_ascii=False)+"\n",encoding="utf-8",newline="\n")


def read_csv(file):
    with file.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def unzip(path,label):
    with ZipFile(path) as z:
        for entry in z.infolist():
            target=(WORK/entry.filename).resolve()
            if (not target.is_relative_to(WORK/label) or
                    stat.S_ISLNK(entry.external_attr>>16)):
                raise ValueError(f"Unsafe archive member {entry.filename}")
        z.extractall(WORK)
    return WORK/label


def copy_text(source,target):
    text=source.read_text(encoding="utf-8-sig")
    if source.suffix==".log":
        text="\n".join(line.rstrip() for line in text.splitlines())+"\n"
    target.write_text(text,encoding="utf-8",newline="\n")


def compare_pwm(oracle,track):
    maxima=dict(vl=0.,vr=0.,x_px=0.,y_px=0.,heading_rad=0.,yaw_rad_s=0.)
    for cfg in (Config(),Config(top_speed_m_s=.79,motor_bias=.055,turn_efficiency=.65,skid_loss=.29,
                                motor_rise_ms=90,motor_fall_ms=60,yaw_tau_ms=42,start_offset_mm=4,
                                start_heading_error_deg=-3)):
        car=Vehicle(cfg,track.start)
        x,y,h=car.x,car.y,car.h
        vl=vr=yaw=0.
        rise,fall,coast,yg=[1-math.exp(-1/t) for t in
            (cfg.motor_rise_ms,cfg.motor_fall_ms,cfg.coast_ms,cfg.yaw_tau_ms)]
        for l,r,n in ((0,0,50),(399,399,442),(280,0,125),(260,-380,305),(0,0,25),
                      (-290,310,212),(-150,-150,186),(0,0,382),(310,399,277)):
            for _ in range(n):
                original=(vl+vr)/2
                vl=oracle.wheel(vl,l,cfg.top_speed_m_s,cfg.pwm_deadband,1+cfg.motor_bias,rise,fall,coast)
                vr=oracle.wheel(vr,r,cfg.top_speed_m_s,cfg.pwm_deadband,1-cfg.motor_bias,rise,fall,coast)
                f=(vl+vr)/2
                target=cfg.turn_efficiency*(1-cfg.skid_loss*min(1,abs(f)/cfg.top_speed_m_s))*(vl-vr)/cfg.wheel_track_m
                yaw+=(target-yaw)*yg
                mid=h+yaw*.0005
                distance=(original+f)/2*.001/car.mpp
                x+=distance*math.cos(mid)
                y+=distance*math.sin(mid)
                h=oracle.wrap(h+yaw*.001)
                car.step(l,r)
                for key,a,b in zip(maxima,(vl,vr,x,y,h,yaw),(car.vl,car.vr,car.x,car.y,car.h,car.yaw)):
                    maxima[key]=max(maxima[key],abs(a-b))
    if max(maxima.values())>1e-8:
        raise ValueError(f"Fixed PWM replay disagrees: {maxima}")
    return maxima


def compare_observations(oracle,track,archive):
    car=Vehicle(Config(),track.start)
    rows=read_csv(archive/"results/nominal_best_nominal_trace.csv")
    mismatch=0
    max_progress_delta=0.
    max_lateral_delta=0.
    for row in rows:
        car.x,car.y,car.h=(float(row[k]) for k in ("x","y","heading_rad"))
        mask,bar,_=car.infrared(track.sensor,int(float(row["ms"])))
        mismatch+=mask!=int(float(row["raw"]))
        a,b=track.line.project(*bar)
        c,d=oracle.project(*bar,oracle.P,oracle.D,oracle.D2,oracle.S,oracle.DS,oracle.C,oracle.L)
        max_progress_delta=max(max_progress_delta,abs((a-c+oracle.L/2)%oracle.L-oracle.L/2))
        max_lateral_delta=max(max_lateral_delta,abs(b-d))
    assert mismatch==0 and max(max_progress_delta,max_lateral_delta)<1e-8
    return dict(nominal_4ms_pose_samples=len(rows),ir_mismatches=mismatch,
                progress_projection_max_delta_px=max_progress_delta,lateral_projection_max_delta_px=max_lateral_delta,
                excludes_ir_noise=True)


def reproduce39(arch):
    data=np.genfromtxt(arch/"results/profile.csv",delimiter=",",names=True)
    meta=json.loads((arch/"results/summary.json").read_text(encoding="utf-8"))
    ds=data["s_px"][1]
    points=np.column_stack((data["x_px"][:-1],data["y_px"][:-1]))
    k=np.maximum(abs(curvature(points,12,ds)),abs(curvature(points,24,ds)))
    max_k_delta=float(max(abs(k-data["abs_curvature_per_px"][:-1])))
    params=meta["cases"]["nominal"]
    sc,top,width,eff,slip=[params[name] for name in ("scale","top","track","eff","slip")]
    v=np.r_[wheel_ceiling(k,sc,top,width,eff,slip),0.]
    v[-1]=v[0]
    v[0]=0.
    distance=np.diff(data["s_px"])*sc
    for i,d in enumerate(distance):
        v[i+1]=min(v[i+1],math.sqrt(v[i]**2+2*params["accel"]*d))
    for i in range(len(distance)-1,-1,-1):
        v[i]=min(v[i],math.sqrt(v[i+1]**2+2*params["brake"]*distance[i]))
    seconds=float(np.sum(2*distance/(v[1:]+v[:-1])))
    assert max_k_delta<1e-9 and abs(seconds-meta["nominal_reference_s"])<1e-8
    common=data["common_reference_m_s"]
    for c in meta["cases"].values():
        limits=wheel_ceiling(data["abs_curvature_per_px"],c["scale"],c["top"],c["track"],c["eff"],c["slip"])
        assert np.all(common<=limits+1e-8)
        dv=np.diff(common**2)
        assert np.all(dv<=2*c["accel"]*np.diff(data["s_px"])*c["scale"]+1e-8)
        assert np.all(-dv<=2*c["brake"]*np.diff(data["s_px"])*c["scale"]+1e-8)
    return dict(nominal_reference_s=seconds,max_k_delta=max_k_delta,common_checks="passed",
                common_reference_s=meta["common_reference_s"], archived_timing_is_open_loop_reference=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive-dir",type=Path,default=ROOT.parents[1])
    p.add_argument("--deps",type=Path,default=ROOT/"tests/out/sim41/deps")
    args=p.parse_args()
    sys.path.append(str(args.deps.resolve()))
    OUT.mkdir(parents=True,exist_ok=True)
    REF.mkdir(exist_ok=True)
    track=Track(ROOT/"track_model")
    compare=[]
    archives={}
    for tag,names in (("map_profile39",("track.json","centerline.csv","race_line_mask.png")),
                      ("oracle40",Track.FILES)):
        path=args.archive_dir/(tag+".zip")
        archive=unzip(path,tag)
        archives[tag]=(archive,sha(path.read_bytes()))
        for name in names:
            bundled=archive/name if tag=="map_profile39" else archive/"track_model"/name
            digest=sha(bundled.read_bytes())
            compare.append(dict(archive=tag,file=name,sha256=digest,repo_sha256=track.hashes[name],
                                matches=int(digest==track.hashes[name])))
    write_csv(OUT/"track_hashes.csv",compare)
    assert all(r["matches"] for r in compare), "An imported map differs from the original"
    a,b=archives["map_profile39"][0],archives["oracle40"][0]
    for prefix,root,script,names in (("39",a,"map_profile.py",("profile.csv","zones.csv","summary.json","sensitivity.csv")),
           ("40",b,"oracle.py",("frozen.json","holdout.csv","summary.json","sensitivity_summary.csv","endpoint_diagnostics.csv"))):
        copy_text(root/"README.md",REF/f"README{prefix}.md")
        copy_text(root/script,REF/f"{Path(script).stem}{prefix}.py")
        for name in names:
            dest=f"{Path(name).stem}{prefix}{Path(name).suffix}" if prefix=="39" else f"oracle40_{name}"
            copy_text(root/"results"/name,REF/dest)
    for name in ("oracle_exploratory.py","report.py","verification.log"):
        copy_text(b/name,REF/f"oracle40_{name}")
    spec=importlib.util.spec_from_file_location("oracle40_handoff",b/"oracle.py")
    oracle=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=oracle
    spec.loader.exec_module(oracle)
    fixed=compare_pwm(oracle,track)
    observation=compare_observations(oracle,track,b)
    book=json.loads((REF/"oracle40_frozen.json").read_text(encoding="utf-8"))
    original=read_csv(b/"results/holdout.csv")
    replay=[]
    for row in original:
        key=row["case"]
        cfg=np.array(book["holdout_cases"][key]) if key!="nominal" else oracle.NOM
        params=np.array(book["parameters"][str(book[row["controller"]])])
        got,_=oracle.trial(cfg,params)
        same=all(math.isclose(float(row[k]),got[k],abs_tol=1e-8) for k in oracle.FIELDS)
        replay.append(dict(controller=row["controller"],case=key,full_output_match=int(same),**got))
    write_csv(OUT/"reproduced_oracle40.csv",replay)
    assert all(r["full_output_match"] for r in replay)
    old_total=0
    direct_reversals=0
    for folder in ("results","exploratory_results"):
        for name in ("development.csv","holdout.csv","sensitivity.csv"):
            rows=read_csv(b/folder/name)
            old_total+=len(rows)
            direct_reversals+=sum(int(float(r["reversals"])) for r in rows)
            assert not any(float(r["violations"]) for r in rows)
    endpoint=[float(r["center_to_finish_mask_px"]) for r in read_csv(b/"results/endpoint_diagnostics.csv")
              if r["case"]!="nominal" and r["failure"]=="stripe_center_not_in_mask"]
    json_out(OUT/"handoff.json",dict(input_archive_sha256={k:v[1] for k,v in archives.items()},
             track_hash_checks=len(compare), branch39=reproduce39(a),
             branch40_host_cases_reproduced=len(replay), source_runs_audited=old_total,
             source_reversals_audited=direct_reversals, fixed_pwm_max_differences=fixed,
             source_pose_observation=observation,
             source_endpoint_center_misses=dict(count=len(endpoint),nearest_px=min(endpoint),farthest_px=max(endpoint))))
    print("39 nominal reproduced; 40 frozen",len(replay), "matches; fixed PWM deltas",fixed)


if __name__=="__main__":
    main()
