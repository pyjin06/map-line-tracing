"""Run a staged corner search, then freeze full-lap candidates before holdout."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from statistics import median

from handoff41 import json_out, read_csv
from simulate import write_csv

from .bridge import (ALL, ANTICIPATE, APPLIED, BASELINES, CAPTURE, CENTER, DISTANCE, ENCODER, FORWARD_FIRST,
                    IR, JOINT, LOST, NO_BREAK, OPPOSITE, PERSIST, RATE, RATE_WINDOW, READ, RELEASE, REQUEST,
                    REVERSE, SEQUENCE, SPLIT, STRONG, TAPER, TIME, Policy, Setup)
from .cases import SEEDS, corner_cases, lap_cases
from .corner import LIMIT_MS, one_corner
from .lap import BASE, OUT, WORK, initialize, libraries, one_lap


TIME_GRID=(0,5,10,15,20,30,40,60,80,100,150)
CLOCKS=("ir","request","applied","encoder")
BASELINE=next(p for p in BASELINES if p.name=="U-TURN")
GATE=dict(common_gain_ms=100,normal_gain=2,independent_n=32)


def run_batch(pool,fn,jobs,label):
    jobs=list(jobs)
    print(f"{label}: {len(jobs)} runs",flush=True)
    out=[]
    for n,row in enumerate(pool.map(fn,jobs,chunksize=2),1):
        out.append(row)
        if n%100==0 or n==len(jobs):
            print(f"{label}: {n}/{len(jobs)}",flush=True)
    return out


def lap_batch(pool,policies,cases,tag,detail=False):
    return run_batch(pool,one_lap,((p,c,tag,detail,False) for p in policies for c in cases),tag)


def corner_batch(pool,policies,cases,tag,detail=False):
    results=run_batch(pool,one_corner,((p,c,detail) for p in policies for c in cases),tag)
    initial={}
    for row,_ in results:
        actual=row["matched_initial"]
        expected=initial.setdefault(row["case"],actual)
        if expected!=actual:
            raise AssertionError((tag,row["mode"],row["case"],"Corner warmup diverged"))
        row["dataset"]=tag
    return results


def group(runs):
    groups=defaultdict(list)
    for row,*_ in runs:
        groups[row["mode"]].append(row)
    return groups


def median_of(rows,key):
    values=[r[key] for r in rows if r[key] is not None]
    return median(values) if values else None


def corner_score(rows):
    return dict(mode=rows[0]["mode"],cases=len(rows),passed=sum(r["passed"] for r in rows),
         adjacent=sum(r["adjacent_events"] for r in rows),departures=sum(r["first_departure_ms"] is not None for r in rows),
         false_finish=sum(r["finish_called"] for r in rows),median_corner_ms=median_of(rows,"corner_ms"),
         penalized_ms=sum(r["corner_ms"] if r["passed"] else LIMIT_MS for r in rows)/len(rows),
         progress_mid=median_of(rows,"progress_fraction"),cross_median_px=median_of(rows,"max_cross_px"),
         under_median_deg=median_of(rows,"max_under_deg"),over_median_deg=median_of(rows,"max_over_deg"),
         reacquire_median_ms=median_of(rows,"reacquire_ms"),median_exit_m_s=median_of(rows,"exit_m_s"),
         guard_side_ms=sum(r["guard_off_side_ms"] for r in rows),reversals=sum(r["reversal_count"] for r in rows),
         violations=sum(r["reversal_violations"] for r in rows),overlay_sum_ms=sum(r["overlay_ms"] for r in rows))


def lap_score(rows):
    times=[r["finish_ms"] for r in rows if r["timed_success"]]
    return dict(mode=rows[0]["mode"],cases=len(rows),normal=len(times),valid=sum(r["valid_lap"] for r in rows),
         **{f"sub{k}":sum(v<k*1000 for v in times) for k in (10,9,8,7)},
         median_ms=median(times) if times else None,fastest_ms=min(times,default=None),
         penalized_ms=(sum(times)+(len(rows)-len(times))*32000)/len(rows),
         lower_pass=sum(r["lower_u_pass"] for r in rows),upper_pass=sum(r["upper_u_pass"] for r in rows),
         adjacent=sum(r["adjacent_events"] for r in rows),departures=sum(r["first_departure_ms"] is not None for r in rows),
         false_finish=sum(r["finish_class"] in ("early","off_stripe") for r in rows),
         reversals=sum(r["reversal_count"] for r in rows),violations=sum(r["reversal_violations"] for r in rows),
         guard_side_ms=sum(r["guard_off_side_ms"] for r in rows),lost_median_ms=median_of(rows,"ir_zero_ms"),
         flips_median=median_of(rows,"applied_sign_flips_within55ms"),
         overlay_median_ms=median_of(rows,"turn_overlay_ms"),enc_fallback_median_ms=median_of(rows,"turn_encoder_fallback_ms"),
         coarse_phase_overlay_total_ms=sum(r["turn_course_ms"] for r in rows),
         progress_mid=median_of(rows,"progress_percent"))


def rank_corner(s):
    return (s["violations"],-s["passed"],s["false_finish"],s["adjacent"],s["departures"],s["penalized_ms"],
            s["cross_median_px"] if s["cross_median_px"] is not None else 1e6,-s["progress_mid"])


def rank_lap(s):
    return (s["violations"],-s["normal"],s["false_finish"],-s["valid"],s["adjacent"],s["departures"],
            -s["sub8"],s["penalized_ms"],-s["progress_mid"])


def paired(left,right,corner=False):
    ref={r["case"]:r for r in right}
    pairs=[(a,ref[a["case"]]) for a in left]
    ok,dt=("passed","corner_ms") if corner else ("timed_success","finish_ms")
    common=[a[dt]-b[dt] for a,b in pairs if a[ok] and b[ok]]
    return dict(mode=left[0]["mode"],reference=right[0]["mode"],common=len(common),
                paired_median_ms=median(common) if common else None,
                added=sum(a[ok] and not b[ok] for a,b in pairs),lost=sum(b[ok] and not a[ok] for a,b in pairs))


def save_runs(out,stem,runs,corner=False):
    rows=[r for r,*_ in runs]
    write_csv(out/f"{stem}.csv",rows)
    grouped=group(runs)
    score=corner_score if corner else lap_score
    scores={k:score(v) for k,v in grouped.items()}
    write_csv(out/f"{stem}_scores.csv",list(scores.values()))
    if "U-TURN" in grouped:
        write_csv(out/f"{stem}_paired.csv",[paired(v,grouped["U-TURN"],corner) for v in grouped.values()])
    return grouped,scores


def variants(name,family,template,rows):
    return [Policy(f"{family}-{n}",family,replace(template,**changes)) for n,changes in rows]


def a_grid():
    return [Policy(f"A-{clock}-{ms:03}","A",Setup(start=i,hold_ms=ms,mask=ALL,break_rule=NO_BREAK,
                   confirm_ms=0,maximum_ms=ms+70)) for i,clock in enumerate(CLOCKS) for ms in TIME_GRID]


def choose(rows,scores):
    return min(rows,key=lambda p:(rank_corner(scores[p.name]),p.setup.hold_ms,p.name))


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def develop(pool,out):
    if not (out/"archive_parity.csv").is_file():
        raise RuntimeError("Run the archived causes audit first")
    basic=corner_cases()
    compound=corner_cases(True)
    grid=a_grid()
    trials=corner_batch(pool,[BASELINE,*grid],basic,"clock_grid")
    grouped,scores=save_runs(out,"clock_grid",trials,True)
    grid_states={g.name:g for g in grid}
    pace_rows=[]
    for fixture in basic:
        r={p.name:next(x for x in grouped[p.name] if x["case"]==fixture.name) for p in grid}
        leaders=sorted(grid,key=lambda p:(rank_corner(corner_score([r[p.name]])),p.setup.hold_ms,p.name))
        win=leaders[0]
        baseline=next(x for x in grouped[BASELINE.name] if x["case"]==fixture.name)
        pace_rows.append(dict(corner=fixture.window.name,case=fixture.name,pace=fixture.pace,approach_m_s=fixture.speed,
             best=win.name,best_hold_ms=win.setup.hold_ms,clock=CLOCKS[win.setup.start],baseline_pass=baseline["passed"],
             candidate_pass=r[win.name]["passed"],base_ms=baseline["corner_ms"],candidate_ms=r[win.name]["corner_ms"],
             base_cross_px=baseline["max_cross_px"],candidate_cross_px=r[win.name]["max_cross_px"]))
    write_csv(out/"clock_by_corner_speed.csv",pace_rows)
    # Re-run the nonzero winner of each clock on independently generated
    # development fixtures, together with the short windows at the strongest clock.
    leaders=[choose([p for p in grid if p.setup.start==j and p.setup.hold_ms],scores) for j in range(4)]
    base_a=choose(leaders,scores)
    extra=[grid_states[f"A-{CLOCKS[base_a.setup.start]}-{t:03}"] for t in (10,20,40,80) if t!=base_a.setup.hold_ms]
    a_runs=corner_batch(pool,[BASELINE,*dict.fromkeys(leaders+extra)],compound,"clock_compound")
    _,a_scores=save_runs(out,"clock_compound",a_runs,True)
    a=choose((*leaders,*extra),a_scores)
    template=replace(a.setup,confirm_ms=4)
    b_options=variants("ignore","B",template,[
        ("all",dict(mask=ALL,break_rule=NO_BREAK)),("0000",dict(mask=LOST,break_rule=NO_BREAK)),
        ("0110",dict(mask=CENTER,break_rule=NO_BREAK)),("opposite-only",dict(mask=OPPOSITE,break_rule=NO_BREAK)),
        ("lost-center",dict(mask=LOST|CENTER,break_rule=NO_BREAK)),
        ("opp-persist",dict(mask=LOST|CENTER|OPPOSITE,break_rule=PERSIST,opposite_ms=14)),
        ("opp-strong",dict(mask=LOST|CENTER|OPPOSITE,break_rule=STRONG,opposite_ms=14)),
        ("sequence",dict(mask=LOST|CENTER|OPPOSITE|SPLIT,break_rule=SEQUENCE,opposite_ms=14))])
    b_runs=corner_batch(pool,[BASELINE,*b_options],compound,"selective")
    b_group,b_scores=save_runs(out,"selective",b_runs,True)
    b=choose(b_options,b_scores)
    # Keep the same starting evidence and allowed raw patterns for the
    # distance vs time comparison. The max window is common to the C sweep.
    c_foundation=replace(b.setup,maximum_ms=max(105,b.setup.hold_ms+25))
    c_options=variants("encoder","C",c_foundation,[
        ("time-matched",dict()),("distance16",dict(release=DISTANCE,distance_mm=16)),
        ("distance32",dict(release=DISTANCE,distance_mm=32)),("distance48",dict(release=DISTANCE,distance_mm=48)),
        ("rate-window",dict(release=RATE_WINDOW)),("joint",dict(release=JOINT,distance_mm=26)),
        ("anticipate",dict(release=ANTICIPATE,distance_mm=26))])
    c_runs=corner_batch(pool,[BASELINE,*c_options],compound,"encoder")
    _,c_scores=save_runs(out,"encoder",c_runs,True)
    c=choose([p for p in c_options if p.setup.release!=TIME],c_scores)
    d_foundation=replace(b.setup,hold_ms=max(18,min(42,b.setup.hold_ms)),state_machine=1,
                         mask=LOST|CENTER|OPPOSITE,break_rule=SEQUENCE,maximum_ms=130,profile=READ)
    d_options=variants("state","D",d_foundation,[
        ("ir-short",dict(release=TIME,center_ms=10,maximum_ms=92)),
        ("ir-long",dict(release=TIME,center_ms=18,maximum_ms=142)),
        ("joint",dict(release=JOINT,distance_mm=22,center_ms=12)),
        ("anticipate",dict(release=ANTICIPATE,distance_mm=20,center_ms=14,profile=RELEASE))])
    d_runs=corner_batch(pool,[BASELINE,*d_options],compound,"state_machine")
    _,d_scores=save_runs(out,"state_machine",d_runs,True)
    d=choose(d_options,d_scores)

    e_free=Policy("E-local-reference","E",d.setup)
    e_course=Policy("E-course","E",replace(d.setup,course=1))
    # Course estimation is only judged in full laps, where IR landmarks and odometer
    # progress have been accumulated from the original start stripe.
    f_foundation=replace(b.setup,mask=ALL,break_rule=STRONG,opposite_ms=14,maximum_ms=max(100,b.setup.hold_ms+25))
    f_options=variants("output","F",f_foundation,[
        ("captured",dict(profile=CAPTURE)),("reverse160",dict(profile=REVERSE)),("taper",dict(profile=TAPER)),
        ("forward-first",dict(profile=FORWARD_FIRST)),("wheel-rate",dict(profile=RATE)),
        ("closed-strength",dict(profile=READ)),("inside-release",dict(profile=RELEASE))])
    combination=Policy("F-d-rate-trend-combo","F",replace(d.setup,profile=READ),"D-rate-trend")
    f_runs=corner_batch(pool,[BASELINE,*f_options,combination],compound,"output_profiles")
    _,f_scores=save_runs(out,"output_profiles",f_runs,True)
    f=choose(f_options,f_scores)
    controlled=[*dict.fromkeys((a,b,c,e_free,e_course,d,f,combination,
                 next(p for p in f_options if p.name=="F-closed-strength"),
                 next(p for p in f_options if p.name=="F-reverse160")))]
    dev=lap_cases("development")
    independent=lap_cases("independent")
    assert not {c.vehicle for c in dev}&{c.vehicle for c in independent}
    laps=lap_batch(pool,[*BASELINES,*controlled],dev,"lap_development")
    lap_groups,lap_scores=save_runs(out,"lap_development",laps)
    top=sorted((p for p in controlled if p.family not in ("D","E")),key=lambda p:rank_lap(lap_scores[p.name]))
    # Four independent experimental roles plus a matched course pair. The
    # best output profile or the D-rate-trend combination can fill the last role.
    shortlist=list(dict.fromkeys((next(p for p in top if p.family in ("A","B")),c,e_free,e_course,
                                  next(p for p in top if p.family=="F"))))
    if lap_scores[combination.name]["normal"]>=lap_scores[BASELINE.name]["normal"] and combination not in shortlist:
        shortlist.append(combination)
    frozen=dict(base=BASE,conditions="independent generated before evaluation and excluded from tuning",
                roster=[asdict(p) for p in (*BASELINES,*shortlist)],development=[asdict(c) for c in dev],
                independent=[asdict(c) for c in independent],seeds=SEEDS,independent_count=GATE["independent_n"],
                gate=GATE,corner_leaders={k:p.name for k,p in zip("ABCDF",(a,b,c,d,f))},
                case_windows=[asdict(c) for c in (x.window for x in basic[:]) if c.name in {y.window.name for y in basic}],
                all_development_setups=[asdict(p) for p in (*grid,*b_options,*c_options,*d_options,e_free,e_course,*f_options,combination)])
    frozen["case_windows"]=list({c["name"]:c for c in frozen["case_windows"]}.values())
    json_out(out/"frozen.json",frozen)
    print(f"Frozen {len(shortlist)} experimental candidates for {len(independent)} new conditions",flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage",choices=("develop","independent"),required=True)
    parser.add_argument("--jobs",type=int,default=8)
    parser.add_argument("--out",type=Path,default=OUT)
    args=parser.parse_args()
    args.out=args.out.resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libraries(WORK),)) as pool:
        if args.stage=="develop":
            develop(pool,args.out)
        else:
            from .reporting import held_out
            held_out(pool,args.out)


if __name__=="__main__":
    main()
