"""Calibrate video observations and plant assumptions without changing any firmware."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache
import json
import math
import os
from pathlib import Path

import numpy as np

from controller import ROOT
from controller32 import Candidate
from experiment import NOMINAL, run_trial
from simulate import write_csv
from track import Track

from calibration36.data import Dataset, HOLDOUT, TRAIN, number, rows, sha, unzip
from calibration36.fit import compare, crossing, inputs, pooled
from calibration36.geometry import EXPORTED_MASKS, GEOMETRY_BASELINES, Optics, export, geometries, read
from calibration36.identifiability import tables
from calibration36.legacy import build_legacy, pinned_sources, selection
from calibration36.observations import Recorder, real_series, sim_series
from calibration36.plant import Plant, baseline, refine, search_design
from calibration36.provenance import host_regression, verify_unchanged


def dump(path,payload):
    path.write_text(json.dumps(payload,indent=2,ensure_ascii=False,allow_nan=False)+"\n",encoding="utf-8",newline="\n")


def csv(path,data):
    write_csv(path,[{k:None if isinstance(v,(float,np.floating)) and not math.isfinite(v) else v for k,v in r.items()}
                    for r in data])


def worker_init(data,masks,libraries,plan,stats):
    global DATA, MASKS, LIBS, TRACK, PLAN, REALS
    DATA=Dataset(data)
    MASKS=masks
    LIBS=libraries
    PLAN=plan
    REALS=stats
    TRACK=Track(ROOT/"track_model")


@lru_cache(maxsize=8)
def optical_mask(name):
    return None if name=="nominal" else Optics(read(MASKS/f"{name}.png",TRACK.size))


def trace_rows(series):
    keys=("time_s","x_map_px","y_map_px","smooth_x_map_px","smooth_y_map_px","speed_map_px_s","accel_map_px_s2",
          "heading_conditioned_deg","yaw_conditioned_deg_s","ordered_s_map_px","nearest_s_map_px","ordered_fit","jump_or_ambiguous")
    for i,t in enumerate(series.t):
        if not np.isfinite(series.xy[i,0]) or (series.inputs is None and not np.isfinite(series.nearest[i])):
            continue
        row=dict(zip(keys,(t,*series.xy[i],*series.smooth[i],series.speed[i],series.accel[i],series.heading[i],series.yaw[i],
                           series.order[i],series.nearest[i],int(series.fit[i]),int(series.ambiguous[i]))))
        if series.inputs is not None:
            raw,req_l,req_r,left_front,left_rear,right_front,right_rear,finish=map(int,series.inputs[i])
            row.update(observed_mock_ir=raw,req_left=req_l,req_right=req_r,applied_left=(left_front+left_rear)/2,
                       applied_right=(right_front+right_rear)/2,applied_left12=left_front,applied_left34=left_rear,
                       applied_right12=right_front,applied_right34=right_rear,mock_finish=finish)
        yield {k:round(float(v),5) if isinstance(v,np.floating) and np.isfinite(v) else v for k,v in row.items()}


def simulate_one(job):
    model,label,vids,details,take_trace=job
    source=Candidate(label,"archived",selection(label))
    camera=Recorder()
    kwargs={} if model.unchanged_plant else {"vehicle_factory":lambda cfg,start: Plant(cfg,start,model)}
    summary,_,_=run_trial(LIBS,label,model.name,NOMINAL if model.unchanged_plant else model.config(),TRACK,
                          candidate=source,optics_mask=optical_mask(model.geometry),observe_pose=camera,**kwargs)
    obs=sim_series(camera.frames,TRACK)
    raw=[]
    sections=[]
    for vid in vids:
        pair,detail=compare(DATA,vid,model,summary,obs,TRACK,PLAN,REALS,details=details)
        raw.append(pair)
        sections.extend(detail)
    enter=crossing(obs,0.)
    exit=crossing(obs,TRACK.line.length)
    chassis=exit[0]-enter[0] if enter and exit else None
    result=dict(model=model.name,geometry=model.geometry,chassis_cross_to_cross_30hz_s=chassis,**summary)
    return result,raw,sections,list(trace_rows(obs)) if take_trace else None


def jobs_for(model,dataset,vids,*,details=False,trace=False):
    groups=defaultdict(list)
    for vid in vids:
        if dataset.mode(vid):
            groups[dataset.mode(vid)].append(vid)
    return [(model,mode,tuple(v),details,trace) for mode,v in groups.items()]


def batch(pool,jobs,stage):
    print(f"{stage}: {len(jobs)} C replays",flush=True)
    results=[]
    for i,r in enumerate(pool.map(simulate_one,jobs,chunksize=2),1):
        results.append(r)
        if i%48==0 or i==len(jobs): print(f"{stage}: {i}/{len(jobs)}",flush=True)
    return results


def by_video(results):
    return [r for _,pairs,_,_ in results for r in pairs]


def score(model,items,stage):
    p=pooled([r for r in items if r["model"]==model.name])
    return {**asdict(model),"stage":stage,**p}


def rank(r):
    return (r["loss"]+.20*r["worst_group"] if r["loss"] is not None else math.inf,-r["coverage"],r["name"])


def acceptable(candidate, reference, gain):
    if candidate["loss"] is None or reference["loss"] is None:
        return False
    return (candidate["loss"]<=reference["loss"]*(1-gain) and candidate["worst_group"]<=reference["worst_group"]*1.05 and
            candidate["coverage"]>=reference["coverage"]*.85 and candidate["groups"]==reference["groups"])


def percent_change(a,b):
    return 100*(b-a)/b if a is not None and b is not None and b else None


def validate_nominal(dataset,baseline_results):
    checks=[]
    for replay,_,_,_ in baseline_results:
        old=dataset.archived_results[replay["mode"]]
        truths=[]
        for key in ("lap_ms","finish_ms","progress_percent","reversal_count","reversal_violations"):
            supplied=number(old.get(key))
            actual=number(replay[key])
            truths.append((not math.isfinite(supplied) and not math.isfinite(actual)) or math.isclose(actual,supplied,abs_tol=1e-6))
        same=all(truths) and all(replay[k]==old[k] for k in ("end_reason","finish_class"))
        checks.append(dict(controller=replay["mode"],matches_bundle=int(same),nominal_sensor_lap_ms=replay["lap_ms"],
                            nominal_chassis_cross_s=replay["chassis_cross_to_cross_30hz_s"],
                            finish_class=replay["finish_class"],progress_percent=replay["progress_percent"],
                            end_reason=replay["end_reason"],encoder=dataset.replays[replay["mode"]]["mock_encoder"]))
    return checks


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data",type=Path,required=True,help="unchanged user ZIP or its unpacked folder")
    ap.add_argument("--output",type=Path,default=ROOT/"results/sim36")
    ap.add_argument("--jobs",type=int,default=min(8,os.cpu_count() or 1))
    args=ap.parse_args()
    work=ROOT/"tests/out/sim36"
    out=args.output.resolve()
    mkdir=[out,out/"geometry",out/"traces",work/"masks"]
    for path in mkdir: path.mkdir(parents=True,exist_ok=True)
    source=args.data.resolve()
    data=unzip(source,work/"input") if source.suffix.lower()==".zip" else source
    dataset=Dataset(data)
    track=Track(ROOT/"track_model")
    provenance=verify_unchanged(track,dataset)
    regression=host_regression(work/"regression")
    dump(out/"regression35.json",regression)
    commits,source_checks=pinned_sources(dataset.provenance)
    if not all(r["match"] for r in source_checks): raise ValueError("A legacy repository source differs from the supplied hash")
    masks,geo,stations,gaps=geometries(track,data/"geometry")
    for name,array in masks.items():
        export(array,work/"masks"/f"{name}.png")
        if name in EXPORTED_MASKS:
            export(array,out/"geometry"/f"{name}.png")
    for name,items in (("camera_audit",dataset.audit),("mapping",list(dataset.mapping_rows())),("legacy_source_hashes",source_checks),
                       ("geometry_audit",geo),("geometry_stations",stations),("geometry_gap",gaps)):
        csv(out/f"{name}.csv",items)
    observed={vid:real_series(dataset,vid,track) for vid in dataset.frames}
    plan,stats=inputs(dataset,track,observed)
    csv(out/"fit_inputs.csv",list(plan.values()))
    reference_fields=("video_id","segment","real_n_speed","sim_n_speed","real_speed_p50_map_px_s",
                      "sim_speed_p50_map_px_s","speed_ratio_real_to_sim","measurement_scale")
    csv(out/"archived_reference_speeds.csv",[{k:r[k] for k in reference_fields} for r in
        rows(data,"real_vs_sim_segments.csv") if r["video_id"] in ("V17","V18","V06")])
    print(f"Audit: {dataset.counts['eligible_after_camera']} observations; "
          f"{sum(r['admitted'] for r in plan.values() if r['split']=='train')} train segments",flush=True)
    libs=build_legacy(work/"legacy",commits,dataset.replays,jobs=min(args.jobs,6))
    base=baseline("nominal","nominal")
    geometry_baselines=[baseline(n,n) for n in GEOMETRY_BASELINES]
    audited={r["geometry"]:r for r in geo}
    fit_geometry=["nominal"]+["train_consensus"]*int(bool(audited["train_consensus"]["fit_eligible"]))
    fallback=[r for r in dataset.frames if dataset.mode(r) and r!="V15"]
    init=(data,work/"masks",libs,plan,stats)

    with ProcessPoolExecutor(max_workers=args.jobs,initializer=worker_init,initargs=init) as pool:
        mapping=defaultdict(list)
        for v in fallback: mapping[dataset.mode(v)].append(v)
        nominal=batch(pool,[(base,k,mapping[k],True,False) for k in dataset.replays],"archived_nominal")
        legacy=validate_nominal(dataset,nominal)
        csv(out/"legacy_nominal_replay.csv",legacy)
        if not all(r["matches_bundle"] for r in legacy):
            raise ValueError("Nominal replay differs from a supplied archive row")
        geometry_runs=batch(pool,[j for m in geometry_baselines for j in jobs_for(m,dataset,fallback,details=True)],"geometry_before_fit")
        indiv=[]
        for vid in dataset.frames:
            if vid=="V15": continue
            mode=dataset.mode(vid) or "05-default"
            indiv.append((baseline(f"individual_{vid}",vid),mode,(),False,False))
        individual=batch(pool,indiv,"individual_geometry_diagnostic")
        csv(out/"individual_geometry_replays.csv",[dict(video=r["geometry"],fit_eligible=audited[r["geometry"]]["fit_eligible"],
                    controller=r["mode"],actual_mapping=int(dataset.mode(r["geometry"]) is not None),
                    model_progress_percent=r["progress_percent"],model_finish=r["finish_class"],
                    failure_segment=r["failure_segment"],end_reason=r["end_reason"],modeled_sensor_lap_ms=r["lap_ms"])
                    for r,_,_,_ in individual])
        early_rows=by_video(nominal+geometry_runs)
        csv(out/"geometry_baselines.csv",early_rows)
        csv(out/"geometry_baseline_segments.csv",[r for _,_,s,_ in nominal+geometry_runs for r in s])

        profiles=search_design(fit_geometry)
        coarse_videos=("V17","V18","V03","V09")
        coarse=batch(pool,[j for m in profiles for j in jobs_for(m,dataset,coarse_videos)],"development_coarse")
        coarse_rows=by_video(coarse)
        registry={p.name:p for p in profiles}
        coarse_scores=sorted([score(p,coarse_rows,"coarse") for p in profiles],key=rank)
        enter=list(dict.fromkeys([r["name"] for r in coarse_scores[:8]]+
                                [next(r["name"] for r in coarse_scores if r["geometry"]==g) for g in fit_geometry]))
        rework=refine([registry[n] for n in enter[:2]])
        registry.update({p.name:p for p in rework})
        promoted=[registry[n] for n in enter]+rework
        omitted=[v for v in TRAIN if v not in coarse_videos]
        fine=batch(pool,[j for p in promoted for j in jobs_for(p,dataset,omitted if p.name in enter else TRAIN)],"development_full")
        fine_rows=by_video(fine)+[r for r in coarse_rows if r["model"] in enter]
        train_base=score(base,[r for r in early_rows if r["split"]=="train"],"baseline")
        full_scores=sorted([score(p,fine_rows,"full_train") for p in promoted],key=rank)
        viable=[r for r in full_scores if acceptable(r,train_base,.025)]
        finalist_scores=viable[:4]
        # Freeze the best diagnostic alternative if every candidate failed
        # development criteria. It cannot be promoted by the holdout alone.
        if not finalist_scores:
            finalist_scores=full_scores[:2]
        finalists=[registry[r["name"]] for r in finalist_scores]
        dump(out/"frozen_fit.json",dict(before_holdout=True,training_groups=TRAIN,holdout_videos=HOLDOUT,
                   finalist_names=[p.name for p in finalists],train_mean_gain_min=.025,holdout_mean_gain_min=.02,
                   worst_group_relative_limit=1.05,baseline_coverage_fraction_min=.85,training_scope=coarse_videos))

        test=batch(pool,[j for m in finalists for j in jobs_for(m,dataset,HOLDOUT,details=True)],"locked_holdout")
        final_train_details=batch(pool,[j for m in finalists for j in jobs_for(m,dataset,TRAIN,details=True)],"finalist_development_detail")
        # These runs measure isolated effects on the original mask. They are
        # carried out after the holdout candidates and criteria are frozen.
        sensitivity_names=("x_compressed","x_stretched","pace_only")
        sensitivity=[registry[name] for name in sensitivity_names if name not in {m.name for m in finalists}]
        sensitivities=batch(pool,[j for m in sensitivity for j in jobs_for(m,dataset,(*TRAIN,*HOLDOUT),details=True)],
                            "isolated_physical_sensitivity")
        test_rows=by_video(test)
        hold=early_rows+test_rows
        hold_base=score(base,[r for r in hold if r["split"]=="holdout"],"holdout")
        frozen_tests=[score(p,test_rows,"holdout") for p in finalists]
        decisions=[]
        admitted=[]
        for p,tr,hs in zip(finalists,finalist_scores,frozen_tests):
            good_train=acceptable(tr,train_base,.025)
            good_hold=acceptable(hs,hold_base,.02)
            if good_train and good_hold:
                admitted.append(p)
            decisions.append(dict(model=p.name,geometry=p.geometry,train_loss=tr["loss"],holdout_loss=hs["loss"],
                       train_improvement_percent=percent_change(tr["loss"],train_base["loss"]),
                       holdout_improvement_percent=percent_change(hs["loss"],hold_base["loss"]),
                       worst_holdout_group=hs["worst_group"],worst_holdout_video=hs["worst_video"],holdout_coverage=hs["coverage"],
                       accepted=int(good_train and good_hold),reason="within_predeclared_limits" if good_train and good_hold else
                       "development_gate_failed" if not good_train else "holdout_gain_coverage_or_worst_group_failed"))

        representative=[base,*geometry_baselines[:3],*finalists[:2]]
        vids=("V17","V18","V06","V14")
        trace_jobs=[j for p in representative for j in jobs_for(p,dataset,vids,trace=True)]
        traces=batch(pool,trace_jobs,"30Hz_representative")

    names=[r["model"] for r in decisions]
    csv(out/"calibration_candidates.csv",[{**r,"selection":("finalist" if r["name"] in names else
                      "not_advanced" if r["stage"]=="coarse" else "outside_frozen_finalists")} for r in coarse_scores+full_scores])
    csv(out/"development_scores.csv",fine_rows+coarse_rows)
    csv(out/"baseline_vs_calibrated.csv",early_rows+by_video(final_train_details)+test_rows)
    csv(out/"comparison_segments.csv",[r for _,_,s,_ in nominal+geometry_runs+final_train_details+test for r in s])
    csv(out/"isolated_physical_sensitivity.csv",by_video(sensitivities))
    csv(out/"isolated_physical_sensitivity_segments.csv",[r for _,_,s,_ in sensitivities for r in s])
    csv(out/"holdout.csv",[r for r in hold if r["split"]=="holdout"])
    csv(out/"model_decisions.csv",decisions)
    for vid in vids:
        csv(out/"traces"/f"video--{vid}.csv",list(trace_rows(observed[vid])))
    for result,pairs,_,trace in traces:
        for pair in pairs:
            csv(out/"traces"/f'{result["model"]}--{pair["video"]}.csv',trace)
    ids,id_json=tables(track,list(registry.values()),admitted,finalists[0],train_base["groups"],hold_base["groups"])
    csv(out/"parameter_identifiability.csv",ids)
    dump(out/"parameter_identifiability.json",id_json)

    compared=[]
    rr=early_rows+by_video(final_train_details)+test_rows+by_video(sensitivities)
    for m in (base,*geometry_baselines,*finalists,*sensitivity):
        for group in ("train","holdout"):
            s=pooled([r for r in rr if r["model"]==m.name and r["split"]==group])
            scope="descriptive_uses_all_video_geometry" if m.name=="supplied_consensus" else (
                "diagnostic_ablation" if m in sensitivity or m.name.startswith("tape_edges_") else "split_safe")
            compared.append(dict(model=m.name,split=group,geometry=m.geometry,scope=scope,**s))
    csv(out/"pooled_comparison.csv",compared)
    manifest=dict(provenance, dataset_archive_sha256=sha(source) if source.is_file() else None,
                  dataset_files_sha256={p:sha(data/p) for p in ("frames_all.csv","camera_transforms.csv","camera_landmarks.csv",
                     "video_summary.csv","visual_events.csv","segment_metrics.csv","calibration_candidates.csv","validation_samples.csv",
                     "validation_pose_samples.csv","real_vs_sim_segments.csv","real_vs_sim_outcomes.csv","legacy_nominal_summary.csv",
                     "legacy_replay_manifest.csv","legacy_regression_parity.csv","repository_provenance.json")},
                  intake=dataset.counts,train=TRAIN,holdout=HOLDOUT,legacy_commit=commits,nominal_parity=sum(r["matches_bundle"] for r in legacy),
                  geometry_fit_pool=fit_geometry, decision_order="fixed development selection then held-video rejection",
                  accepted_models=[p.name for p in admitted],qualified_model_scope="camera-plane observables only",
                  official_racetimer_video_results=0, branch35_video_results=0, branch35_host_regression=regression,
                  sg=dict(fps=30,position_window=13,axis_window=11,polynomial=2),
                  recording="source unmodified; 1ms controller / 30Hz camera interpolation",
                  scoring=dict(ordered_reference="unmodified centerline, aperture and sequence",mask="geometry changes only mock IR optics",
                               supplied_consensus="descriptive, excluded from fit and held-out adoption",
                               width_sensitivity="same physical scale and finish, original optical tape edges moved by a 5x5 morphology",
                               v15="alternate angular geometry audit only", legacy_12_and_14_exit="zero-counter fallback"),
                  development_candidate_count=len(registry),fresh_video_fit_results=decisions)
    dump(out/"manifest.json",manifest)
    from calibration36.report import build_report
    build_report(out,manifest,compared,decisions)
    print("Retained",manifest["accepted_models"],flush=True)


if __name__=="__main__":
    main()
