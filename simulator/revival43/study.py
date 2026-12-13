"""Screen historical strategies, perturb one factor at a time, and freeze a holdout."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from statistics import median

from handoff41 import json_out
from simulate import write_csv

from .conditions import AXES, Case, Extra, compound, describe, interactions, ofat, tune
from .controller import ARCHIVE, BASE, D_RATE, OUT, REF, ROOT, TURN, build, policies, restore, retunes
from .inventory import inventory
from .trials import CORNERS, LIMIT_CORNER, Fixture, initialize, isolated, lap


CORE=("BC300","BC399","U-TURN","ENC-L","ADAPTIVE","TREND","D-rate-trend","SAFE05","FORWARD_PD-22",
      "C-PD-strong-only-reverse","C-P8","C-PD10","A-filtered-slope","A-time-normalized","B-zero-inside","B-strong-reverse",
      "B-decay100","38-time430","38-odometry415","38-trend-brake","A-encoder-010","C-distance32","F-closed-strength",
      "E-center-now","E-low-diff","F-course-landmark","F-upper-home","MAP-U","22-yellow-carry","06-rolling","19-fast-response")
FAMILIES="ABCDEFG"
MIN_GAIN=100


def digest(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def batch(pool,fn,work,name):
    tasks=list(work)
    print(f"{name}: {len(tasks)} planned",flush=True)
    done=[]
    for i,v in enumerate(pool.map(fn,tasks,chunksize=2),1):
        done.append(v)
        if i%100==0 or i==len(tasks): print(f"{name}: {i}/{len(tasks)}",flush=True)
    return done


def lap_batch(pool,roster,cases,label,detail=False):
    return batch(pool,lap,((p,c,detail) for p in roster for c in cases),label)


def group(rows):
    groups=defaultdict(list)
    for r in rows: groups[r["mode"]].append(r)
    return groups


def mid(rows,key):
    values=[r[key] for r in rows if r[key] is not None]
    return median(values) if values else None


def score(rows):
    times=[r["finish_ms"] for r in rows if r["timed_success"]]
    n=len(rows)
    return dict(mode=rows[0]["mode"],n=n,normal=len(times),valid=sum(r["valid_lap"] for r in rows),
        **{f"sub{k}":sum(t<1000*k for t in times) for k in (10,9,8,7,6)},
        median_ms=median(times) if times else None,fastest_ms=min(times,default=None),
        penalty_ms=round((sum(times)+(n-len(times))*32000)/n,4),
        adjacent=sum(r["first_wrong_ms"] is not None for r in rows),departures=sum(r["first_departure_ms"] is not None for r in rows),
        false_finish=sum(r["finish_class"] in ("early","off_stripe") for r in rows),lower=sum(r["lower_u_pass"] for r in rows),
        upper=sum(r["upper_u_pass"] for r in rows),reversals=sum(r["reversal_count"] for r in rows),
        violations=sum(r["reversal_violations"] for r in rows),guard_side_ms=sum(r["guard_side_ms"] for r in rows),
        reverse_ms=mid(rows,"reverse_ms"),zero_ir_ms=mid(rows,"zero_ir_ms"),changes=mid(rows,"applied_intervention_ms"),
        flips=mid(rows,"steering_sign_flips"),progress=mid(rows,"progress_percent"))


def compare(row,ref):
    c,r=row["timed_success"],ref["timed_success"]
    shift=row["finish_ms"]-ref["finish_ms"] if c and r else None
    failure=lambda a: (bool(a["reversal_violations"]),bool(a["first_wrong_ms"] is not None),
                       bool(a["first_departure_ms"] is not None),a["finish_class"] in ("early","off_stripe"))
    adverse=any(a>b for a,b in zip(failure(row),failure(ref)))
    difference= (row["finish_ms"] if c else 32000)-(ref["finish_ms"] if r else 32000)
    if c and not adverse and (not r or shift<=-MIN_GAIN): result=1
    elif r and (not c or adverse or shift>=MIN_GAIN): result=-1
    else: result=0
    return shift,newly(c,r),newly(r,c),result,float(difference)


def newly(a,b): return int(bool(a) and not bool(b))


def paired(rows,base):
    refs={r["case"]:r for r in base}
    cmp=[compare(r,refs[r["case"]]) for r in rows]
    d=[t[0] for t in cmp if t[0] is not None]
    return dict(mode=rows[0]["mode"],reference=base[0]["mode"],n=len(rows),common=len(d),
         median_delta_ms=median(d) if d else None,gained=sum(t[1] for t in cmp),lost=sum(t[2] for t in cmp),
         better=sum(t[3]>0 for t in cmp),worse=sum(t[3]<0 for t in cmp),mean_penalty_delta=round(sum(t[4] for t in cmp)/len(cmp),4))


def rank(v):
    return (v["violations"],-v["normal"],v["false_finish"],v["adjacent"],v["departures"],-v["sub8"],v["penalty_ms"],-v["progress"])


def record(out,tag,runs,with_segments=True):
    rows=[a[0] for a in runs]
    groups=group(rows)
    scores={k:score(v) for k,v in groups.items()}
    write_csv(out/f"{tag}.csv",rows)
    write_csv(out/f"{tag}_scores.csv",list(scores.values()))
    refs=[k for k in ("D-rate-trend","U-TURN") if k in groups]
    if refs:
        write_csv(out/f"{tag}_paired.csv",[paired(rows,groups[r]) for r in refs for name,rows in groups.items()
                   if {a["case"] for a in rows}<={a["case"] for a in groups[r]}])
    if with_segments: write_csv(out/f"{tag}_corners.csv",[row for a in runs for row in a[3]])
    return groups,scores


def corner_screen(pool,out,roster,cases):
    configs={c.name:c for c in cases}
    chosen=["nominal","reverse_tau_ms-high","yaw_tau_ms-high","yaw_tau_ms-low","sensor_fore_mm-high","upper_gap_px-low"]
    fixtures=[Fixture(configs[name],c,.63 if name not in ("sensor_fore_mm-high","upper_gap_px-low") else .74)
              for name in chosen for c in (CORNERS[0],CORNERS[2],CORNERS[4])]
    ran=batch(pool,isolated,((p,f,False) for p in roster for f in fixtures),"corner_screen")
    rows=[r for r,_ in ran]
    by_fixture=defaultdict(set)
    for r in rows: by_fixture[r["case"]].add(r["fixture"])
    assert all(len(s)==1 for s in by_fixture.values())
    write_csv(out/"corner_screen.csv",rows)
    scores={key:dict(mode=key,n=len(r),passes=sum(v["passed"] for v in r),adjacent=sum(v["adjacent"] for v in r),
        entry_penalty_ms=sum(v["corner_ms"] if v["passed"] else LIMIT_CORNER for v in r)/len(r),
        median_corner_ms=mid(r,"corner_ms"),median_exit_m_s=mid(r,"exit_m_s"),median_cross_px=mid(r,"max_cross_px"),
        median_guard_side_ms=mid(r,"guard_side_ms"),median_peak_derivative=mid(r,"peak_derivative"),reversals=sum(v["reversals"] for v in r))
             for key,r in group(rows).items()}
    write_csv(out/"corner_screen_scores.csv",list(scores.values()))
    return scores


def corner_rank(v): return (-v["passes"],v["adjacent"],v["entry_penalty_ms"],v["median_cross_px"])


def effect_rows(groups,reference,anchor):
    refs={r["case"]:r for r in groups[reference]}
    rows=[]
    for name,items in groups.items():
        base=next((r for r in items if r["case"]==anchor),None)
        if base is None: continue
        base_status=compare(base,refs[anchor])[3]
        base_gap=compare(base,refs[anchor])[4]
        for r in items:
            if r["case"]==anchor: continue
            ref=refs[r["case"]]
            diff,win,loss,ranking,penalty=compare(r,ref)
            rows.append(dict(mode=name,family=r["family"],reference=reference,case=r["case"],axis=r["axis"],level=r["level"],
              axis_value=r["axis_value"],base_order=base_status,changed_order=ranking,
              reversal=int(ranking>0 and base_status<=0),opposite=int(ranking<0 and base_status>=0),normal=r["timed_success"],
              ref_normal=ref["timed_success"],gained=win,lost=loss,time_delta_ms=diff,penalty_delta_ms=penalty,
              interaction_delta_ms=penalty-base_gap,guard_delta_side_ms=r["guard_side_ms"]-ref["guard_side_ms"],
              lower_delta=r["lower_u_pass"]-ref["lower_u_pass"],upper_delta=r["upper_u_pass"]-ref["upper_u_pass"],
              finish_class=r["finish_class"],failure_segment=r["failure_segment"]))
    return rows


def axis_priority(rows):
    keys=defaultdict(list)
    for r in rows:
        if r["family"]!="reference": keys[r["axis"]].append(r)
    return sorted([dict(axis=k,n=len(a),became_better=sum(r["reversal"] for r in a),became_worse=sum(r["opposite"] for r in a),
       gained=sum(r["gained"] for r in a),lost=sum(r["lost"] for r in a),
       mean_abs_pair_effect_ms=round(sum(abs(r["interaction_delta_ms"]) for r in a)/len(a),3),
       median_guard_shift=median(abs(r["guard_delta_side_ms"]) for r in a)) for k,a in keys.items()],
       key=lambda r:(-(r["became_better"]+r["became_worse"]),-r["mean_abs_pair_effect_ms"]))


DEFAULT_SCENES=dict(A="sensor_fore_mm-high",B="reverse_tau_ms-high",C="motor_fall_ms-high",
                    D="yaw_tau_ms-high",E="motor_rise_ms-high",F="encoder_scale_error-low",G="coast_ms-high")


def candidates_by_env(roster,effects,cs,cases):
    result=[]
    names={p.name:p for p in roster}
    for family in FAMILIES:
        options=[r for r in effects if r["family"]==family and r["mode"] in names and r["changed_order"]==1]
        if options:
            r=min(options,key=lambda r:(-r["reversal"],-r["ref_normal"],r["penalty_delta_ms"],r["mode"],r["case"]))
            target=next(c for c in cases if c.name==r["case"])
            p=names[r["mode"]]
        else:
            p=min((p for p in roster if p.family==family),key=lambda p:corner_rank(cs[p.name]))
            target=next(c for c in cases if c.name==DEFAULT_SCENES[family])
        result.append((family,p,target))
    return result


def local_cases(target):
    return [target,replace(target,name=target.name+"--low-load",car=replace(target.car,top_speed_m_s=target.car.top_speed_m_s*.91,
              start_heading_error_deg=-2.1,seed=4374)),replace(target,name=target.name+"--offset",car=replace(target.car,
              motor_bias=target.car.motor_bias*.7+.023,start_heading_error_deg=3.1,start_offset_mm=2.4,seed=4377))]


def supports(case,rule):
    axis=rule["axis"]
    if axis=="upper_gap_px": return case.geometry=="upper25" if rule["target"]==25 else case.geometry=="original"
    if axis=="encoder_scale_error": return case.wheels.calibrate and abs(sum(case.wheels.meter_error)/4-rule["target"])<=.035
    if axis=="encoder_front_error": return case.wheels.calibrate and abs((case.wheels.meter_error[2]-case.wheels.meter_error[0])-rule["target"])<=.035
    x=getattr(case.extra,axis) if axis in Extra.__dataclass_fields__ else getattr(case.car,axis)
    lo,hi=AXES[axis]
    return abs(x-rule["target"])<=.32*(hi-lo)


def recommend(case,rules):
    if case.stratum!="regular": return D_RATE.name
    supported=[r for r in rules if r["supported"] and supports(case,r)]
    if not supported: return D_RATE.name
    return min(supported,key=lambda r:r["mean_dev_penalty_delta_ms"])["policy"]


def develop(pool,out):
    roster=policies()
    by_name={p.name:p for p in roster}
    sweep=ofat()
    phases=corner_screen(pool,out,roster,sweep)
    nominal=[Case()]
    raw=[replace(p,name=p.name+"-original",original=True) for p in ARCHIVE]
    stock=lap_batch(pool,(*roster,*raw),nominal,"nominal_and_historical")
    record(out,"nominal",stock)
    leaders=[min((p for p in roster if p.family==k),key=lambda p:corner_rank(phases[p.name])) for k in FAMILIES]
    shortlist=tuple(dict.fromkeys([*(by_name[n] for n in CORE),*leaders]))
    singles=lap_batch(pool,shortlist,sweep,"one_factor")
    groups,_=record(out,"ofat",singles)
    changes=[*effect_rows(groups,"D-rate-trend","nominal"),*effect_rows(groups,"U-TURN","nominal")]
    write_csv(out/"rank_reversals.csv",changes)
    d_change=[r for r in changes if r["reference"]=="D-rate-trend"]
    write_csv(out/"factor_priority.csv",axis_priority(d_change))
    regular=compound("compound")
    complex_laps=lap_batch(pool,shortlist,regular,"compound_development")
    record(out,"compound_dev",complex_laps)

    twins=tuple(dict.fromkeys((D_RATE,by_name["U-TURN"],by_name["B-zero-inside"],by_name["A-filtered-slope"],
                                by_name["D-hold-IR30"],by_name["38-time430"],*leaders)))
    record(out,"interactions",lap_batch(pool,twins,list(interactions()),"interactions"),False)

    choices=candidates_by_env(shortlist,d_change,phases,sweep)
    local_data=[]
    decision=[]
    tuned=[]
    for family,p,target in choices:
        variants=[p,*retunes(p)]
        tested=lap_batch(pool,[D_RATE,by_name["U-TURN"],*variants],local_cases(target),"local_"+family)
        by_mode=group(r[0] for r in tested)
        best=min(variants,key=lambda v:rank(score(by_mode[v.name])))
        chosen=by_mode[best.name]
        original=paired(chosen,by_mode[p.name])
        d=paired(chosen,by_mode[D_RATE.name]); rd=score(by_mode[D_RATE.name]); v=score(chosen)
        safe=all(v[k]<=rd[k] for k in ("violations","adjacent","departures","false_finish"))
        supported=safe and d["better"]>=2 and d["worse"]==0 and v["normal"]>=rd["normal"]
        decision.append(dict(family=family,policy=best.name,original=p.name,environment=target.name,
             axis=target.axis,target=target.value,supported=int(supported),normal=v["normal"],baseline_normal=rd["normal"],
             better=d["better"],worse=d["worse"],common_delta_ms=d["median_delta_ms"],
             mean_dev_penalty_delta_ms=d["mean_penalty_delta"],original_common_delta_ms=original["median_delta_ms"],
             original_gained=original["gained"],original_lost=original["lost"]))
        tuned.append(best)
        local_data.extend((r[0]|{"tune_family":family,"tune_environment":target.name},*r[1:]) for r in tested)
    write_csv(out/"local_tuning.csv",[r[0] for r in local_data])
    write_csv(out/"environment_rules.csv",decision)
    frozen_set=tuple(dict.fromkeys([*(by_name[n] for n in ("BC300","BC399","U-TURN","ENC-L","ADAPTIVE","TREND","D-rate-trend","FORWARD_PD-22",
         "C-PD-strong-only-reverse","B-decay100","38-time430","38-odometry415","SAFE05","06-rolling","19-fast-response","22-yellow-carry")),
         *(p for _,p,_ in choices),*tuned]))
    cases=compound("independent")
    assert {c.car for c in (*sweep,*regular)}.isdisjoint(c.car for c in cases)
    json_out(out/"frozen.json",dict(base=BASE,turn_archive=TURN,min_break_ms=10,paired_threshold_ms=MIN_GAIN,
        policy=[asdict(p) for p in frozen_set],control_cases=[describe(c) for c in sweep],compound_dev=[describe(c) for c in regular],
        independent=[describe(c) for c in cases],rules=decision,selected=[dict(family=k,policy=asdict(p),case=describe(c)) for k,p,c in choices]))
    print(f"Frozen {len(frozen_set)} policies before {len(cases)} independent compound cases",flush=True)


def independent(pool,out):
    from .reporting import holdout_report
    loc=out/"frozen.json"
    checksum=digest(loc)
    frozen=json.loads(loc.read_text(encoding="utf-8"))
    assert frozen["base"]==BASE and frozen["paired_threshold_ms"]==MIN_GAIN
    cases=compound("independent")
    assert json.loads(json.dumps([describe(c) for c in cases]))==frozen["independent"]
    roster=[restore(p) for p in frozen["policy"]]
    runs=lap_batch(pool,roster,cases,"independent")
    actual={(r[0]["case"],r[0]["mode"]):r for r in runs}
    selection=[]
    for c in cases:
        chosen=recommend(c,frozen["rules"])
        result=actual[(c.name,chosen)]
        selection.append((result[0]|{"mode":"environment-rule","selected_policy":chosen},*result[1:]))
    write_csv(out/"rule_independent.csv",[r[0] for r in selection])
    holdout_report(pool,out,roster,cases,frozen,runs,selection,checksum)
    assert digest(loc)==checksum


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage",choices=("develop","independent"),required=True)
    parser.add_argument("--jobs",type=int,default=8)
    parser.add_argument("--out",type=Path,default=OUT)
    args=parser.parse_args()
    args.out=args.out.resolve(); args.out.mkdir(parents=True,exist_ok=True)
    if args.stage=="develop": inventory(args.out)
    libs=build()
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libs,)) as pool:
        (develop if args.stage=="develop" else independent)(pool,args.out)


if __name__=="__main__": main()
