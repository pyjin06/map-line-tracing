"""Screen causal estimators, then freeze the controller roster before holdout."""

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
from study42 import conditions42

from .bridge import BASE, OUT, ROOT, WORK, Model, build_estimator, build_host
from .cases import SEEDS, Case, condition_payload, split
from .shadow import MODELS, shadow_trial, timings
from .steering import BASELINES, DIAGNOSTICS, SHADOW, Policy
from .trial import initialize, simulate


GATE=dict(reference="D-rate-trend",paired_gain_ms=100,extra_normal=2,min_intervention_ms=180,holdout_cases=30)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def batch(pool,fn,args,label):
    jobs=list(args)
    out=[]
    print(f"{label}: {len(jobs)}",flush=True)
    for idx,item in enumerate(pool.map(fn,jobs,chunksize=1),1):
        out.append(item)
        if idx%32==0 or idx==len(jobs): print(f"{label}: {idx}/{len(jobs)}",flush=True)
    return out


def median_of(rows,key):
    values=[r[key] for r in rows if r[key] is not None]
    return round(median(values),6) if values else None


def lap_group(rows):
    groups=defaultdict(list)
    for row in rows: groups[row["mode"]].append(row)
    return groups


def lap_score(rows):
    times=[r["finish_ms"] for r in rows if r["timed_success"]]
    count=len(rows)
    return dict(mode=rows[0]["mode"],n=count,normal=len(times),valid=sum(r["valid_lap"] for r in rows),
          **{f"sub{k}":sum(t<k*1000 for t in times) for k in (10,9,8,7,6)},
          fastest_ms=min(times,default=None),median_ms=median(times) if times else None,
          failure_penalty_ms=round((sum(times)+(count-len(times))*32000)/count,4),
          lower_pass=sum(r["lower_u_pass"] for r in rows),upper_pass=sum(r["upper_u_pass"] for r in rows),
          adjacent=sum(r["first_wrong_ms"] is not None for r in rows),departures=sum(r["first_departure_ms"] is not None for r in rows),
          false_finish=sum(r["finish_class"] in ("early","off_stripe") for r in rows),
          reversals=sum(r["reversal_count"] for r in rows),violations=sum(r["reversal_violations"] for r in rows),
          changed_runs=sum(any(r[k] for k in ("oracle_intervention_ms","brake_intervention_ms","lead_intervention_ms","corner_intervention_ms")) for r in rows),
          active_median_ms=median([sum(r[k] for k in ("oracle_intervention_ms","brake_intervention_ms","lead_intervention_ms","corner_intervention_ms")) for r in rows]),
          active_normal_median_ms=median([sum(r[k] for k in ("oracle_intervention_ms","brake_intervention_ms","lead_intervention_ms","corner_intervention_ms")) for r in rows if r["timed_success"]]) if times else None,
          usable_median_ms=median_of(rows,"available_ms"),fallback_median_ms=median_of(rows,"fallback_ms"))


def rank_lap(score):
    return (score["violations"],-score["normal"],score["false_finish"],score["adjacent"],score["departures"],
            -score["sub8"],score["failure_penalty_ms"])


def paired(left,right):
    base={r["case"]:r for r in right}
    pairs=[(r,base[r["case"]]) for r in left]
    differences=[a["finish_ms"]-b["finish_ms"] for a,b in pairs if a["timed_success"] and b["timed_success"]]
    return dict(mode=left[0]["mode"],reference=right[0]["mode"],common=len(differences),
                paired_median_ms=median(differences) if differences else None,
                gained=sum(a["timed_success"] and not b["timed_success"] for a,b in pairs),
                lost=sum(b["timed_success"] and not a["timed_success"] for a,b in pairs))


def save_laps(out,tag,runs):
    raw=[r for r,*_ in runs]
    write_csv(out/f"{tag}.csv",raw)
    groups=lap_group(raw)
    scores={k:lap_score(v) for k,v in groups.items()}
    write_csv(out/f"{tag}_scores.csv",list(scores.values()))
    refs=[m for m in ("U-TURN","D-rate-trend","Oracle40-fast") if m in groups]
    if refs: write_csv(out/f"{tag}_paired.csv",[paired(rows,groups[ref]) for ref in refs for rows in groups.values()])
    return groups,scores


def shadow_scores(rows):
    grouped=defaultdict(list)
    for r in rows: grouped[(r["estimator"],r["stratum"])].append(r)
    keys=("s_mae_px","s_rmse_px","s_p95_px","e_mae_px","h_mae_deg","h_p95_deg","yaw_mae_deg_s","v_mae_m_s",
          "entry_s_mae_px","entry_s_p95_px","next_corner_mae_px","s_band_coverage","s_band_avg_width_px",
          "confident_fraction","false_confident_fraction","recover_ms","straight_s_mae_px","probes_per_update","draws_per_update")
    return [dict(estimator=m,stratum=f,n=len(a),**{k:median_of(a,k) for k in keys},
                 worst_s_px=max(r["s_max_px"] for r in a),wrong_basin_ms=sum(r["wrong_basin_ms"] for r in a),
                 adjacent_alias_events=sum(r["adjacent_alias_events"] for r in a),adjacent_alias_ms=sum(r["adjacent_alias_ms"] for r in a),
                 phase_errors=sum(r["phase_errors"] for r in a),legacy_big_jumps=sum(r["legacy_big_jumps"] for r in a),
                 false_confident_ms=sum(r["false_confident_ms"] for r in a),samples=sum(r["n"] for r in a))
            for (m,f),a in grouped.items()]


def save_shadow(out,tag,runs):
    raw=[x for a in runs for x in a[1]]
    scores=shadow_scores(raw)
    write_csv(out/f"{tag}_laps.csv",[r[0] for r in runs])
    write_csv(out/f"{tag}.csv",raw)
    write_csv(out/f"{tag}_scores.csv",scores)
    write_csv(out/f"{tag}_segments.csv",[x for a in runs for x in a[2]])
    write_csv(out/f"{tag}_worst.csv",[x for a in runs for x in a[3]])
    return {r["estimator"]:r for r in scores if r["stratum"]=="regular"}


def rank_shadow(r):
    err=r["entry_s_p95_px"] if r["entry_s_p95_px"] is not None else r["s_p95_px"]
    return (.48*err+.32*r["s_mae_px"]+.72*r["h_mae_deg"]+.14*r["e_mae_px"]+
            38*r["false_confident_fraction"]+11*(1-r["s_band_coverage"])+.00007*r["wrong_basin_ms"])


def score_model(rows,m):
    return (rank_shadow(rows[m.name]),m.count,m.period)


def audit_archived(pool,out):
    _,q=conditions42()
    checks=[Case(k,*q[k]) for k in ("q01_inertia_inner","q02_pack_weak","q03_soft_right","q08_polarity")]
    source={(r["mode"],r["case"]):r for r in read_csv(ROOT/"results/sim42/independent.csv")}
    policies=[p for p in SHADOW if p.name in ("U-TURN","D-rate-trend")]
    audit=batch(pool,shadow_trial,((p,c,(MODELS[1],),False) for p in policies for c in checks),"archive_replay")
    checked=[]
    fields=("end_ms","finish_ms","lap_ms","first_departure_ms","first_wrong_ms","reversal_count")
    for row,*_ in audit:
        old=source[(row["mode"],row["case"])]
        mismatches=[k for k in fields if row[k]!=(float(old[k]) if old[k] else None)]
        if mismatches: raise AssertionError((row["mode"],row["case"],mismatches))
        checked.append(dict(mode=row["mode"],case=row["case"],same_fields=len(fields),normal=row["timed_success"]))
    write_csv(out/"archive_parity.csv",checked)
    save_shadow(out,"archive_shadow",audit)


def lap_jobs(pool,policies,conditions,label,detail=False):
    return batch(pool,simulate,((p,c,detail,False) for p in policies for c in conditions),label)


def loc_policy(p):
    p=p.copy()
    if p.get("model") is not None: p["model"]=Model(**p["model"])
    return Policy(**p)


def develop(pool,out):
    audit_archived(pool,out)
    dev=split("development")
    holdout=split("independent")
    assert {c.car for c in dev}.isdisjoint(c.car for c in holdout)
    sweep=batch(pool,shadow_trial,((p,c,MODELS,False) for p in SHADOW for c in dev),"shadow_development")
    scores=save_shadow(out,"shadow_development",sweep)
    best=min(MODELS,key=lambda m:score_model(scores,m))
    map_best=min((m for m in MODELS if m.method>=2),key=lambda m:score_model(scores,m))
    lightweight=min((m for m in MODELS if m.name.startswith("E-")),key=lambda m:score_model(scores,m))
    cadence_models=timings(list(dict.fromkeys((best,map_best,lightweight))))
    cadence=batch(pool,shadow_trial,((p,c,cadence_models,False) for p in SHADOW for c in dev if c.name.endswith(("00","01","03","05","07"))),"cadence")
    cadence_scores=save_shadow(out,"cadence",cadence)
    # Compare control candidates at feasible rates, reserving 4ms as a diagnostic.
    selected=min((m for m in cadence_models if m.name.startswith(map_best.name+"@") and m.period>=8),
                 key=lambda m:score_model(cadence_scores,m))
    selected=replace(selected,name=map_best.name+f"-{selected.period}ms")
    partial=tuple(Policy(f"Oracle-est-{k}",k,selected,base="U-TURN") for k in ("s","heading","yaw","pose"))
    resolved=(Policy("Estimated-Oracle","estimated",selected,sigma_limit=62),
              Policy("Loc-brake","brake",selected,cap=296),Policy("Loc-lead","lead",selected,trim=31),
              Policy("Loc-region","region",selected,cap=316),Policy("Loc-D-rate","fusion",selected,trim=31,cap=312),
              Policy("Loc-gated","gated",selected,sigma_limit=41,trim=26,cap=316))
    trials=lap_jobs(pool,(*BASELINES,*DIAGNOSTICS,*partial,*resolved),dev,"control_development")
    _,scores_lap=save_laps(out,"control_development",trials)
    hybrid=sorted((p for p in resolved if p.kind!="estimated"),key=lambda p:rank_lap(scores_lap[p.name]))[:2]
    # Keep a direct D-rate combination on the comparison roster if neither of the
    # other shortlisted interventions changes both steering and speed.
    if not any(p.kind in ("fusion","gated") for p in hybrid):
        hybrid=(*hybrid,next(p for p in resolved if p.kind=="fusion"))
    write_csv(out/"dev_selection.csv",[dict(estimator=m.name,rank_loss=rank_shadow(scores[m.name]),
              selected_model=m==map_best,selected_for_rate_comparison=m in (best,map_best,lightweight)) for m in MODELS])
    frozen=dict(base=BASE,seeds=SEEDS,gate=GATE,allocation="independent conditions used after this roster is frozen",
                development=condition_payload(dev),independent=condition_payload(holdout),
                model=asdict(selected),shadow=[asdict(m) for m in MODELS]+[asdict(selected)],
                policies=[asdict(p) for p in (*BASELINES,*DIAGNOSTICS,*partial,resolved[0],*hybrid)])
    json_out(out/"frozen.json",frozen)
    print(f"Frozen {selected.name} with {len(hybrid)} hybrid candidates",flush=True)


def independent(pool,out):
    from .reporting import compare_independent
    f=out/"frozen.json"
    sha=digest(f)
    config=json.loads(f.read_text(encoding="utf-8"))
    dev,holdout=split("development"),split("independent")
    assert config["base"]==BASE and config["gate"]==GATE and GATE["holdout_cases"]==len(holdout)
    assert {c.car for c in dev}.isdisjoint(c.car for c in holdout)
    assert config["independent"]==json.loads(json.dumps(condition_payload(holdout)))
    roster=[loc_policy(p) for p in config["policies"]]
    assert tuple(roster[:len(BASELINES)])==BASELINES
    models=tuple(dict.fromkeys(Model(**m) for m in config["shadow"]))
    open_trials=batch(pool,shadow_trial,((p,c,models,False) for p in SHADOW for c in holdout),"shadow_independent")
    save_shadow(out,"shadow_independent",open_trials)
    closed=lap_jobs(pool,roster,holdout,"independent")
    shadow_hash={(r[0]["mode"],r[0]["case"]):r[0]["pwm_sha256"] for r in open_trials}
    for r,*_ in closed:
        key=(r["mode"],r["case"])
        if key in shadow_hash: assert r["pwm_sha256"]==shadow_hash[key],key
    compare_independent(pool,out,roster,holdout,config,sha,open_trials,closed)
    assert digest(f)==sha


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--stage",choices=("develop","independent"),required=True)
    a.add_argument("--jobs",type=int,default=8)
    a.add_argument("--out",type=Path,default=OUT)
    args=a.parse_args()
    args.out=args.out.resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    host=build_host(WORK/"host")
    estimator=build_estimator(WORK/"native")
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(host,estimator)) as pool:
        (develop if args.stage=="develop" else independent)(pool,args.out)


if __name__=="__main__":
    main()
