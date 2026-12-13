"""Split-aware candidate selection, DAgger and archived-C comparisons."""

from collections import defaultdict
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from statistics import fmean, median

from handoff41 import json_out, read_csv
from simulate import write_csv

from .learning import dataset_profile, load_data, observable, train_model
from .models import designs
from .pipeline import batch
from .scenarios import MODEL_SEEDS, NOMINAL_MAX_MS, generate
from .trial import Job, Policy, REFERENCES, TEACHERS

PRIMARY = MODEL_SEEDS[1]
STUDY_BASE = "c859833327046270965f92d7eddd61b7e9df1abc"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def summary(rows):
    n=len(rows)
    success=[r["finish_ms"] for r in rows if r["timed_success"]]
    return dict(mode=rows[0]["mode"],seed=rows[0]["seed"],cases=n,normal=len(success),valid=sum(r["valid_lap"] for r in rows),
                **{f"sub{k}":sum(t<k*1000 for t in success) for k in (10,9,8,7,6,5)},
                fastest_ms=min(success,default=None),median_ms=median(success) if success else None,
                penalized_ms=(sum(success)+(n-len(success))*NOMINAL_MAX_MS)/n,
                progress_mid=median(r["progress_percent"] for r in rows),
                lower_pass=sum(r["lower_u_pass"] for r in rows),upper_pass=sum(r["upper_u_pass"] for r in rows),
                false_finishes=sum(r["finish_class"] in ("early","off_stripe") for r in rows),
                departures=sum(r["first_departure_ms"] is not None for r in rows),
                adjacent=sum(r["adjacent_events"] for r in rows),
                ir_zero_median_ms=median(r["ir_zero_ms"] for r in rows),
                steering_flips_median=median(r["applied_sign_flips_within55ms"] for r in rows),
                reversal_count=sum(r["reversal_count"] for r in rows),
                violations=sum(r["reversal_violations"] for r in rows),
                min_off_ms=min((r["reversal_min_off_ticks"] for r in rows if r["reversal_min_off_ticks"] is not None),default=None),
                encoder_fallback_median_ms=median(r["encoder_fallback_ms"] for r in rows),
                ai_median_ms=median(r["model_on_ms"] for r in rows))


def groups(runs):
    grouped=defaultdict(list)
    for r,*_ in runs:
        grouped[r["mode"]].append(r)
    return grouped


def ranking(score):
    return (score["violations"],-score["normal"],score["false_finishes"],-score["valid"],score["adjacent"],
            -score["sub8"],score["penalized_ms"],-score["progress_mid"],score["departures"])


def pair_rows(left,right):
    lookup={r["case"]:r for r in right}
    paired=[(row,lookup[row["case"]]) for row in left]
    times=[a["finish_ms"]-b["finish_ms"] for a,b in paired if a["timed_success"] and b["timed_success"]]
    return dict(mode=left[0]["mode"],against=right[0]["mode"],cases=len(paired),common_successes=len(times),
                paired_median_ms=median(times) if times else None,paired_mean_ms=fmean(times) if times else None,
                added_successes=sum(a["timed_success"] and not b["timed_success"] for a,b in paired),
                lost_successes=sum(b["timed_success"] and not a["timed_success"] for a,b in paired))


def report_runs(out,stem,runs,*,segments=False):
    write_csv(out/f"{stem}.csv",[r for r,*_ in runs])
    grouped=groups(runs)
    result={p:summary(r) for p,r in grouped.items()}
    write_csv(out/f"{stem}_scores.csv",list(result.values()))
    if segments:
        write_csv(out/f"{stem}_segments.csv",[s for _,_,_,sections in runs for s in sections])
    return grouped,result


def evaluate(pool,policies,cases,label,detail=False):
    return batch(pool,[Job(p,c,label,detail=detail) for p in policies for c in cases],label)


def teacher_data(out,work):
    rows=read_csv(out/"teacher_episodes.csv")
    def data(tag):
        return load_data(work,[r for r in rows if r["dataset"]==tag])
    preferred=max(TEACHERS,key=lambda name:sum(int(r["timed_success"]) for r in rows
                                              if r["dataset"]=="teacher_dev" and r["mode"]==name))
    return rows,data("teacher_train"),data("teacher_dev"),preferred


def model_path(work,name):
    return work/"checkpoints"/(name+".json")


def model_policy(work,spec,seed,stage="BC",limit=None):
    name=f"{stage}-{spec.name}-s{seed}"+(f"-limit{limit}" if limit else "")
    path=model_path(work,f"{stage}-{spec.name}-s{seed}")
    policy=Policy(name,str(path),spec.encoding,seed=seed)
    return replace(policy,residual_limit=limit) if limit else policy


def fit(work,spec,seed,train,dev,preferred,stage="BC",warm=None,epochs=10):
    p=model_policy(work,spec,seed,stage)
    row=train_model(spec,train,dev,preferred,seed,Path(p.checkpoint),epochs=epochs,warm=warm)
    row.update(stage=stage,checkpoint=Path(p.checkpoint).name,checkpoint_sha256=digest(p.checkpoint))
    return p,row


def screen(pool,out,work):
    rows,train,dev,preferred=teacher_data(out,work)
    write_csv(out/"teacher_sample_profile.csv",dataset_profile(train,"train")+dataset_profile(dev,"dev_teacher_episodes"))
    write_csv(out/"observability.csv",observable(train,dev))
    models=[]
    offline=[]
    for spec in designs():
        policy,row=fit(work,spec,PRIMARY,train,dev,preferred,epochs=10)
        models.append(policy)
        offline.append(row)
        print(f"{policy.name} offline PWM MAE={row['pwm_mae']:.1f}",flush=True)
        if spec.name in ("mlp32-64-residual","mlp32-64-residual-ir","mlp-course-residual"):
            models.append(model_policy(work,spec,PRIMARY,limit=70))
    write_csv(out/"bc_screen_offline.csv",offline)
    runs=evaluate(pool,[*(Policy(n) for n in REFERENCES),*models],generate("teacher_dev"),"bc_screen_dev")
    _,scores=report_runs(out,"bc_screen_dev",runs)
    json_out(out/"screen.json",dict(base=STUDY_BASE,preferred_teacher=preferred,policies=[asdict(p)|{
             "checkpoint":Path(p.checkpoint).name} for p in models],best=sorted((scores[p.name] for p in models),key=ranking)[:5],
             fully_simulated_teacher_trials=len(rows)))


def read_screen(out,work):
    raw=json.loads((out/"screen.json").read_text(encoding="utf-8"))
    policies=[Policy(**(r|{"checkpoint":str(work/"checkpoints"/r["checkpoint"])})) for r in raw["policies"]]
    d={r["mode"]:r for r in read_csv(out/"bc_screen_dev_scores.csv")}
    fields=summary_fields()
    def cast(row):
        return {k:float(v) if k in fields and v else v for k,v in row.items()}
    return policies,{key:cast(v) for key,v in d.items()}


def summary_fields():
    return {"violations","normal","valid","adjacent","sub8","penalized_ms","progress_mid","departures","false_finishes"}


def develop(pool,out,work):
    from .rounds import run_rounds
    return run_rounds(pool,out,work)


def holdout(pool,out,work):
    from .reporting import final_holdout
    return final_holdout(pool,out,work)
