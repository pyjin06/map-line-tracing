"""Finish development, aggregate on-policy examples, then freeze a roster."""

from dataclasses import asdict, replace
from pathlib import Path
from statistics import median
import shutil

from handoff41 import json_out
from simulate import write_csv

from .learning import load_data
from .models import load_runtime
from .pipeline import batch, collect_jobs
from .scenarios import MODEL_SEEDS, generate
from .study import (PRIMARY, STUDY_BASE, digest, evaluate, fit, groups, model_policy, ranking,
                    read_screen, report_runs, summary, teacher_data)
from .trial import Policy, REFERENCES, TEACHERS


def choose_families(policies,scores):
    s={p.name:load_runtime(p.checkpoint).spec for p in policies}
    def pick(pred):
        return min((p for p in policies if pred(p,s[p.name])),key=lambda p:ranking(scores[p.name]))
    families={
        "direct_map_free":pick(lambda p,m:m.encoding in ("pair","arc") and m.group!="course"),
        "residual_map_free":pick(lambda p,m:m.encoding=="residual" and m.group!="course"),
        "mixed_map_free":pick(lambda p,m:m.encoding=="mixed"),
        "course_aware":pick(lambda p,m:m.group=="course"),
    }
    # Match the course candidate's encoding, history length, width and bound
    # against a map-free model. This is separate from choosing the top model.
    match={"arc":"mlp32-64","residual":"mlp32-64-residual"}[families["course_aware"].encoding]
    families["course_matched_map_free"]=next(p for p in policies if s[p.name].name==match
               and p.residual_limit==families["course_aware"].residual_limit)
    return families


def rank_across_seeds(rows):
    scores=[summary(bucket) for bucket in rows.values()]
    return (sum(s["violations"] for s in scores),-median(s["normal"] for s in scores),
            -sum(s["normal"] for s in scores),sum(s["false_finishes"] for s in scores),
            sum(s["adjacent"] for s in scores),median(s["penalized_ms"] for s in scores),
            -median(s["progress_mid"] for s in scores))


def run_rounds(pool,out,work):
    proposed,first_scores=read_screen(out,work)
    _,base,valid,preferred=teacher_data(out,work)
    families=choose_families(proposed,first_scores)
    candidates=[]
    offline=[]
    family_names={}
    generated=set()
    for role,policy in families.items():
        spec=load_runtime(policy.checkpoint).spec
        series=[]
        for seed in MODEL_SEEDS:
            p=model_policy(work,spec,seed,limit=policy.residual_limit if policy.residual_limit!=145 else None)
            if seed!=PRIMARY and p.checkpoint not in generated:
                _,r=fit(work,spec,seed,base,valid,preferred)
                offline.append(r)
                generated.add(p.checkpoint)
            series.append(p)
        family_names[role]=series
        candidates.extend(series)
    if offline:
        write_csv(out/"bc_selected_seed_offline.csv",offline)
    candidates=list(dict.fromkeys(candidates))
    dev=generate("teacher_dev")
    initial=evaluate(pool,candidates,dev,"bc_selected_dev")
    grouped,initial_scores=report_runs(out,"bc_selected_dev",initial)
    available={role:series for role,series in family_names.items() if load_runtime(series[0].checkpoint).spec.family=="mlp"}
    dagger_role=min(available,key=lambda role:rank_across_seeds({p.name:grouped[p.name] for p in available[role]}))
    series=available[dagger_role]
    spec=load_runtime(series[0].checkpoint).spec
    development_case_pool=generate("dagger")
    last=series.copy()
    combined={p.seed:base for p in series}
    developments=[]
    collections=[]
    steps=[]
    models_by_stage=[]
    meta_rows=[]
    for step in (1,2):
        collected=[]
        for k,p in enumerate(last):
            rotated=development_case_pool[k*3:]+development_case_pool[:k*3]
            if step==1:
                # Same four cases per seed for the mixed and pure rollouts.
                # Neither policy ever uses Teacher intervention in evaluation.
                cases=rotated[:4]
                for mix in (.35,0.):
                    label=f"dagger_collect1-{p.seed}-{'mix35' if mix else 'pure'}"
                    collected.extend(batch(pool,collect_jobs([p],cases,label,work,teacher_label=preferred,mix=mix),label))
            else:
                cases=rotated[5:11]
                label=f"dagger_collect2-{p.seed}-pure"
                collected.extend(batch(pool,collect_jobs([p],cases,label,work,teacher_label=preferred,mix=0.),label))
        for row,*_ in collected:
            row["iteration"]=step
            row["dataset_sha256"]=digest(work/"datasets"/row["dataset"]/row["dataset_file"])
        collections+=collected
        next_models=[]
        for p in last:
            new=load_data(work,[r for r,*_ in collected if r["seed"]==p.seed])
            combined[p.seed]=combined[p.seed].extend(new)
            stage=f"DAgger{step}"
            model,row=fit(work,spec,p.seed,combined[p.seed],valid,preferred,stage,warm=p.checkpoint,epochs=8)
            if p.residual_limit!=145:
                model=replace(model,residual_limit=p.residual_limit)
            row.update(new_rows=len(new.x),new_eligible=int((new.trust>0).sum()),eligible_recoveries=int(((new.trust>0)&(new.trust<.8)).sum()))
            meta_rows.append(row)
            next_models.append(model)
        measured=evaluate(pool,next_models,dev,f"dagger{step}_dev")
        developments+=measured
        gg=groups(measured)
        metrics=rank_across_seeds(gg)
        models_by_stage.append((metrics,next_models))
        for p in next_models:
            original=summary(grouped[series[MODEL_SEEDS.index(p.seed)].name])
            steps.append(dict(iteration=step,initial_normal=original["normal"],**summary(gg[p.name])))
        last=next_models
    write_csv(out/"dagger_collected.csv",[r for r,*_ in collections])
    write_csv(out/"dagger_offline.csv",meta_rows)
    write_csv(out/"dagger_iterations.csv",steps)
    dagger_groups,dagger_scores=report_runs(out,"dagger_dev",developments)
    selected=min(models_by_stage,key=lambda item:item[0])[1]

    # PPO is conditional. Advance only if multiple no-teacher development
    # runs are fast enough to provide controllable signals. Stable but slower
    # recovery candidates remain useful for ordinary paired comparisons.
    from .rl import maybe_ppo
    rl,rl_notes=maybe_ppo(pool,out,work,dev,family_names,grouped,selected,dagger_groups,first_scores)
    json_out(out/"reinforcement.json",rl_notes)

    # Compare the same intermediate model and its integer versions on dev
    # and on the frozen independent cases. A weaker quantization is kept as
    # evidence rather than being replaced after seeing independent results.
    dense=[p for p in (*candidates,*selected,*rl) if load_runtime(p.checkpoint).spec.family in ("mlp","ridge") and p.seed==PRIMARY]
    scores=initial_scores|dagger_scores
    compact=[p for p in dense if p.name in scores and load_runtime(p.checkpoint).layout.size<=400
             and load_runtime(p.checkpoint).params<=9500]
    if not compact:
        compact=[p for p in dense if p.name in scores]
    quant_base=min(compact,key=lambda p:ranking(scores[p.name]))
    quantized=[replace(quant_base,name=quant_base.name+f"-INT{bits}",quant=bits) for bits in (8,16)]
    quant_dev=evaluate(pool,quantized,dev,"quantized_dev")
    report_runs(out,"quantized_dev",quant_dev)

    frozen_dir=out/"models"
    frozen_dir.mkdir(exist_ok=True)
    roster=[]
    base_refs=[*(Policy(n) for n in REFERENCES),*(Policy(n,teacher=n) for n in TEACHERS)]
    non_ref=list(dict.fromkeys((*candidates,*selected,*rl,*quantized)))
    for p in [*base_refs,*non_ref]:
        r=asdict(p)
        if p.checkpoint:
            target=frozen_dir/Path(p.checkpoint).name
            shutil.copyfile(p.checkpoint,target)
            r.update(checkpoint=target.relative_to(out).as_posix(),checkpoint_sha256=digest(target))
        roster.append(r)
    freeze=dict(base=STUDY_BASE,stage="frozen before independent evaluation",teacher=preferred,
                bc_families={k:[p.name for p in v] for k,v in family_names.items()},dagger_role=dagger_role,
                matched_bc=[p.name for p in series],dagger_policies=[p.name for p in selected],
                quant_reference=quant_base.name,quant_models=[p.name for p in quantized],
                rng_seeds=MODEL_SEEDS,used_holdout_for_learning=False,holdout_names=[c.name for c in generate("holdout")],
                scenario_manifest_sha256=digest(out/"scenarios.json"),policies=roster)
    json_out(out/"frozen.json",freeze)
    print(f"Frozen {len(roster)} policies; DAgger base {dagger_role}; fixed-point reference {quant_base.name}",flush=True)
