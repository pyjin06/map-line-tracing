"""Compare imported speed plans on the archived C loop and original vehicle."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json
from pathlib import Path
from statistics import fmean, median

from calibration36.geometry import Optics, read
from controller import ROOT
from controller35 import build35
from controller41 import BASE41, build41
from experiment import run_trial
from experiment35 import optics35
from handoff41 import json_out, read_csv
from map_speed41 import Error, Profile41, REFERENCE, SpeedPlan
from report_sim import build_report
from simulate import aggregate, write_csv
from study41 import (BASELINES, DEADLINE, ORACLES, archive_cases, corner_modes, datasets,
                     development_modes, field_estimators, uncertainty_cases)
from track import Track, zone
from trial41 import Mode, Trial41


OUT=ROOT/"results/sim41"
WORK=ROOT/"tests/out/sim41"
GATE=dict(paired_ms_gain=100,extra_normal_finishes=1,allowed_new_bad_events=0)


def initialize(libraries):
    global LIBS, TRACK, PROFILE, NARROW
    LIBS=libraries
    TRACK=Track(ROOT/"track_model")
    PROFILE=Profile41(TRACK)
    NARROW=Optics(read(ROOT/"results/sim36/geometry/upper_only.png",TRACK.size))


def one(job):
    mode,case,(vehicle,wheels,shape),dataset,detail=job
    trial=Trial41(mode,wheels,case,PROFILE,TRACK)
    mask={"upper25":NARROW,"original":TRACK.sensor}.get(shape)
    if mask is None:
        mask=optics35(TRACK,vehicle)
    result,trace,speeds=run_trial(LIBS,mode.name,case,vehicle,TRACK,candidate=mode.candidate,
                                  encoder=trial,trace_ms=16 if detail else None,optics_mask=mask)
    result=dict(dataset=dataset,policy=("whole_oracle" if mode.oracle else mode.plan.position if mode.plan else "archived_c"),
                geometry=shape,error=mode.error.name,**result,**trial.metrics(result["end_ms"]))
    return result,trace,speeds,[dict(mode=mode.name,case=case,segment=z,duration_ms=t,
                                    dataset=dataset,error=mode.error.name) for z,t in trial.zone_times()]


def batch(pool,modes,cases,label,detail=False):
    jobs=[(m,n,config,label,detail) for m in modes for n,config in cases.items()]
    print(f"{label}: {len(jobs)} trials",flush=True)
    output=[]
    for i,result in enumerate(pool.map(one,jobs,chunksize=2),1):
        output.append(result)
        if i%60==0 or i==len(jobs):
            print(f"{label}: {i}/{len(jobs)}",flush=True)
    return output


def grouped(runs, tag=None):
    groups=defaultdict(list)
    for row,*_ in runs:
        key=(row["mode"],row[tag]) if tag else row["mode"]
        groups[key].append(row)
    return groups


def score(rows):
    times=[r["finish_ms"] for r in rows if r["timed_success"]]
    def mid(name):
        values=[r[name] for r in rows if r[name] is not None]
        return round(median(values),4) if values else None
    n=len(rows)
    return dict(mode=rows[0]["mode"],error=rows[0]["error"],runs=n,normal=len(times),
                valid=sum(r["valid_lap"] for r in rows),sub10=sum(t<10000 for t in times),
                sub9=sum(t<9000 for t in times),sub8=sum(t<8000 for t in times),
                fastest_ms=min(times,default=None),median_ms=median(times) if times else None,
                penalized_ms=(sum(times)+DEADLINE*(n-len(times)))/n,
                false_finish=sum(r["finish_class"] in ("early","off_stripe") for r in rows),
                lower_pass=sum(r["lower_u_pass"] for r in rows),upper_pass=sum(r["upper_u_pass"] for r in rows),
                adjacent=sum(r["adjacent_events"] for r in rows),
                departures=sum(r["first_departure_ms"] is not None for r in rows),
                off_center_finish=sum(r["finish_class"]=="on_finish" and r["finish_center_on_stripe"]==0 for r in rows),
                reversal_count=sum(r["reversal_count"] for r in rows),
                violations=sum(r["reversal_violations"] for r in rows),
                first_outside_px=mid("first_outside_px"),lower_u_outside_px=mid("lower_u_outside_px"),
                upper_u_outside_px=mid("upper_u_outside_px"),recovery_ms=mid("recovery_total_ms"),
                position_error_median_px=mid("position_error_median_px"),brake_ms=mid("brake_ms41"),
                boost_ms=mid("boost_ms41"),fallback_ms=mid("fallback_ms41"))


def ordering(s):
    return (s["violations"],-s["normal"],s["false_finish"],s["adjacent"],s["departures"],
            -s["sub8"],s["penalized_ms"],s["mode"])


def paired(mode,reference,base,s):
    originals={r["case"]:r for r in reference}
    pairs=[(r,originals[r["case"]]) for r in mode]
    differences=[a["finish_ms"]-b["finish_ms"] for a,b in pairs if a["timed_success"] and b["timed_success"]]
    median_diff=median(differences) if differences else None
    regress=any(s[k]>base[k]+GATE["allowed_new_bad_events"] for k in ("false_finish","adjacent","departures"))
    strength=(s["normal"]>=base["normal"]+GATE["extra_normal_finishes"] or
              (median_diff is not None and median_diff<=-GATE["paired_ms_gain"]))
    validated=not s["violations"] and not regress and strength and all(s[k]>=base[k] for k in ("normal","sub8","lower_pass","upper_pass"))
    return dict(mode=s["mode"],common_finishes=len(differences),paired_median_ms=median_diff,
                normal_gain=s["normal"]-base["normal"],sub8_gain=s["sub8"]-base["sub8"],
                no_new_event_regression=not regress,qualifies=validated)


def configs(rows):
    return {n:dict(vehicle=asdict(v),encoder=asdict(e),optics=m) for n,(v,e,m) in rows.items()}


def write_runs(out,name,runs):
    if runs:
        write_csv(out/f"{name}.csv",[r for r,*_ in runs])
        write_csv(out/f"{name}_scores.csv",[score(r) for r in grouped(runs,"error").values()])


def format_plans(out):
    p=Profile41(Track(ROOT/"track_model"))
    raw=p.caps(SpeedPlan("nominal"),0)
    common=p.caps(SpeedPlan("common"),0)
    robust=p.caps(SpeedPlan("nominal"),50)
    write_csv(out/"speed_profile.csv",[
        dict(s_px=float(s),x_px=float(x),y_px=float(y),section=zone(s,p.length),
             nominal_m_s=float(n),common_m_s=float(c),pwm_nominal=int(r),
             pwm_common=int(d),pwm_nominal_range50=int(u))
        for s,(x,y),n,c,r,d,u in zip(p.grid,p.shape,p.nominal,p.common,raw,common,robust)])


def sensitivity_batch(pool,probe,hold):
    # Same post-freeze physical conditions and signed errors for each policy.
    # Oracle has no missing-position fallback; unavailable/delay comparisons
    # are reported for the speed-only modes that implement this interface.
    bounded=replace(probe,name=probe.name+"-window50",plan=replace(probe.plan,uncertainty_px=50))
    timing=uncertainty_cases()
    variants=[replace(m,error=err) for m in (probe,bounded) for err in timing]
    variants.extend(replace(ORACLES[0],error=err) for err in timing if not err.delay_ms and not err.missing_windows)
    return batch(pool,variants,hold,"position_sensitivity")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=9)
    parser.add_argument("--output",type=Path,default=OUT)
    parser.add_argument("--sensitivity-only",action="store_true",help="replay a frozen comparison without changing candidate selection")
    args=parser.parse_args()
    out=args.output.resolve()
    (out/"traces").mkdir(parents=True,exist_ok=True)
    dev,hold=datasets()
    frozen=json.loads((REFERENCE/"oracle40_frozen.json").read_text(encoding="utf-8"))
    libraries={**build35(WORK/"archived",BASE41),**build41(WORK/"overlay")}
    proposed=development_modes()
    if args.sensitivity_only:
        freeze=json.loads((out/"frozen.json").read_text(encoding="utf-8"))
        decision=json.loads((out/"decision.json").read_text(encoding="utf-8"))
        assert freeze["base"]==BASE41
        assert json.dumps(configs(hold),sort_keys=True)==json.dumps(freeze["independent"],sort_keys=True)
        raw=next(r for r in freeze["candidates"] if r["name"]==decision["map_brake_diagnostic"])
        params=raw["plan"]
        params["zone"]=tuple(params["zone"])
        probe=Mode(raw["name"],SpeedPlan(**params),raw["oracle"],Error(**raw["error"]))
        with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libraries,)) as pool:
            sensitivity=sensitivity_batch(pool,probe,hold)
        write_runs(out,"position_sensitivity",sensitivity)
        decision["sensitivity_cases"]=list(hold)
        json_out(out/"decision.json",decision)
        return
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libraries,)) as pool:
        equivalence=batch(pool,ORACLES,archive_cases(frozen),"shared_oracle_archive")
        development=batch(pool,(*BASELINES,*ORACLES,*proposed),dev,"development")
        d=grouped(development)
        ref=d["U-TURN"]
        baseline=score(ref)
        disabled=d["hook-disabled"]
        for a,b in zip(ref,disabled):
            assert all(a[k]==b[k] for k in ("lap_ms","finish_ms","reversal_count","first_wrong_ms",
                                           "first_departure_ms","first_outside_px","end_reason"))
        scores={m.name:score(d[m.name]) for m in proposed}
        rank=lambda m:ordering(scores[m.name])
        a_lead=min((m for m in proposed if m.name.startswith(("A-","39-"))),key=rank)
        accel=min((m for m in proposed if m.name.startswith("B-boost")),key=rank)
        both=min((m for m in proposed if "paired" in m.name),key=rank)
        leaders=[a_lead,accel,both]
        dev_choices=[paired(d[m.name],ref,baseline,scores[m.name]) for m in leaders]
        eligible=[m for m,r in zip(leaders,dev_choices) if r["qualifies"]]
        corner=[]
        realistic=[]
        region=None
        if eligible:
            seed=min(eligible,key=rank)
            # Choose the area with most residual failures in development.
            regions={"lower_u":(1440,1940),"upper_u":(2760,3100),"bottom_lefts":(645,1280)}
            region=max(regions,key=lambda r:sum(x["failure_segment"]==r for x in d[seed.name]))
            options=corner_modes(seed,regions[region])
            runs=batch(pool,options,dev,"corner_development")
            development+=runs
            for m,rows in ((m,grouped(runs)[m.name]) for m in options):
                scores[m.name]=score(rows)
            corner=[min(options,key=rank)]
            realistic=field_estimators(seed)
            development+=batch(pool,realistic,dev,"estimator_development")
        # Preserve the explicit 39 nominal/common counterparts on holdout.
        ready=list({m.name:m for m in (*BASELINES,*ORACLES,*proposed[1:3],*leaders,*corner,*realistic)}.values())
        deployment=dict(base=BASE41,decision_gate=GATE,held_out_after_freeze=True,
                        development=configs(dev),independent=configs(hold),
                        candidates=[asdict(m) for m in ready],development_qualified=[m.name for m in eligible],
                        corner_target=region,field_estimators_evaluated=bool(realistic))
        json_out(out/"frozen.json",deployment)
        independent=batch(pool,ready,hold,"independent")
        h=grouped(independent)
        base_score=score(h["U-TURN"])
        decisions=[paired(h[m.name],h["U-TURN"],base_score,score(h[m.name])) for m in ready if m.plan]
        winners=[r["mode"] for r in decisions if r["qualifies"]]
        # Complete the requested pose-vs-speed error diagnostic even if a
        # candidate is only promising locally. It never promotes a candidate.
        probe=min(eligible,key=rank) if eligible else a_lead
        sensitivity=sensitivity_batch(pool,probe,hold)
        report_cases=tuple(dict.fromkeys(("h03_close_yaw",
                     next((r["case"] for r in h[probe.name] if r["timed_success"]), "h01_coast"),
                     next((r["case"] for r in h[probe.name] if not r["timed_success"]), "h08_soft_turn"))))
        trace_runs=batch(pool,[BASELINES[0],probe,ORACLES[0]],{k:hold[k] for k in report_cases},"representative",True)

    for tag,results in (("development",development),("independent",independent),
                        ("shared_oracle_archive",equivalence),("position_sensitivity",sensitivity)):
        write_runs(out,tag,results)
    write_csv(out/"zone_times.csv",[row for _,_,_,z in independent for row in z])
    write_csv(out/"segment_speeds.csv",[row for _,_,s,_ in independent for row in s])
    write_csv(out/"paired.csv",decisions)
    archived=read_csv(REFERENCE/"oracle40_holdout.csv")
    lookup={(r["controller"],r["case"]):r for r in archived}
    report=[]
    for row,*_ in equivalence:
        tag="nominal_best" if row["mode"]=="Oracle40-fast" else "robust_best"
        old=lookup[tag,row["case"]]
        report.append(dict(mode=row["mode"],case=row["case"],source_normal=int(float(old["valid"])),
             shared_normal=row["timed_success"],source_call_ms=float(old["end_ms"]) if float(old["finish_class"]) else None,
             shared_call_ms=row["finish_ms"],source_finish_class=old["finish_class"],shared_finish_class=row["finish_class"],
             shared_center_on_stripe=row["finish_center_on_stripe"],shared_lap_at=row["lap_ms"]))
    write_csv(out/"oracle_finish_comparison.csv",report)
    format_plans(out)
    json_out(out/"decision.json",dict(qualified=winners,plant="original simulator/vehicle.py",map_brake_diagnostic=probe.name,
                    sensitivity_cases=list(hold),closed_loop_baseline_parity_cases=len(dev),
                    corner_experiment_run=bool(corner),field_estimators_run=bool(realistic),
                    qualification="simulation only",protected_firmware=BASE41))
    track=Track(ROOT/"track_model")
    episodes=[]
    for r,trace,speeds,_ in trace_runs:
        file=f'traces/{r["mode"]}--{r["case"]}.csv'
        write_csv(out/file,trace)
        episodes.append((r,trace,speeds,file))
    summaries=[r for r,*_ in independent]
    rows,failures=aggregate(summaries,h)
    write_csv(out/"aggregate.csv",rows)
    if failures:
        write_csv(out/"failures.csv",failures)
    build_report(out,ROOT/"track_model",track,episodes,rows,summaries)
    html=out/"report.html"
    data=html.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","41번 맵 속도 계획과 IR 주행")
    data=data.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    data=data.replace('id="traceLink" href="independent.csv"',f'id="traceLink" href="{episodes[0][3]}"')
    data=data.replace('<section id="replay">','<p><a href="README.md">결과와 판정</a> · '
        '<a href="position_sensitivity.svg">위치 편향 그래프</a> · <a href="speed_profile.svg">속도 계획</a></p><section id="replay">')
    html.write_text(data,encoding="utf-8",newline="\n")
    print("Qualified",winners,flush=True)


if __name__=="__main__":
    main()
