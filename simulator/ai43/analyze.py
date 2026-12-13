"""Behavior cloning diagnostics that never change the frozen roster."""

from collections import Counter
import json
from pathlib import Path

import numpy as np

from handoff41 import json_out, read_csv
from simulate import write_csv

from .learning import observable, zone_class
from .study import teacher_data
from .trial import OUT, WORK


def analyze(out=OUT,work=WORK):
    out,work=Path(out),Path(work)
    episodes,train,dev,preferred=teacher_data(out,work)
    write_csv(out/"observability_matched.csv",observable(train,dev,common_healthy=True))
    rows=[]
    for name,mask in (("all_reliable",dev.trust>0),("centered",(dev.trust>0)&(dev.ir==6)),
                      ("centered_turn",(dev.trust>0)&(dev.ir==6)&(zone_class(dev)==2)),
                      ("new_unsigned_ir",(dev.trust>0)&np.any(dev.x[:,-1,:4]!=dev.x[:,-2,:4],axis=1))):
        approx=dev.x[mask,-1,20:22].astype(np.float32)*399/127
        target=dev.teacher[mask]
        rows.append(dict(group=name,n=len(target),previous_teacher_request_pwm_mae=float(np.mean(np.abs(target-approx))),
                         previous_teacher_request_differential_mae=float(np.mean(np.abs((target[:,0]-target[:,1])-(approx[:,0]-approx[:,1]))))))
    write_csv(out/"teacher_previous_action.csv",rows)

    roster=json.loads((out/"frozen.json").read_text(encoding="utf-8"))
    holdout=read_csv(out/"independent.csv")
    direct=set(roster["bc_families"]["direct_map_free"]+roster["bc_families"]["mixed_map_free"])
    direct_rows=[dict(mode=r["mode"],case=r["case"],logged_normal=int(r["timed_success"]),active_ms=float(r["model_on_ms"]),
                      encoder_fallback_ms=float(r["encoder_fallback_ms"]),case_has_fault=int(r["case_has_fault"]))
                 for r in holdout if r["mode"] in direct and int(r["timed_success"])]
    write_csv(out/"ai_activity_at_finish.csv",direct_rows)

    dagger=read_csv(out/"dagger_collected.csv")
    collected=[]
    for iteration in ("1","2"):
        for mix in ("0.35","0.0"):
            subset=[r for r in dagger if r["iteration"]==iteration and r["teacher_mix"]==mix]
            if not subset:
                continue
            counts=Counter(r["end_reason"] for r in subset)
            collected.append(dict(iteration=int(iteration),beta=float(mix),episodes=len(subset),normal=sum(int(r["timed_success"]) for r in subset),
                            samples=sum(int(r["samples"]) for r in subset),eligible=sum(int(r["eligible"]) for r in subset),
                            recovery=sum(int(r["recovery"]) for r in subset),teacher_decisions=sum(int(r["teacher_override_intervals"]) for r in subset),
                            common_end_reasons=json.dumps(counts,sort_keys=True)))
    write_csv(out/"dagger_mixture.csv",collected)
    json_out(out/"data_notes.json",dict(teacher_episodes=len(episodes),teach_train_rows=len(train.x),teach_dev_rows=len(dev.x),
             preference=preferred,nearest_neighbor="Same raw IR. Match three windows from different episodes. Close means RMS<=0.16; incompatible absolute differential error>=100 PWM.",
             matched_feature_diagnostic="Every layout uses the same healthy-encoder train/development subsets, independent of architecture.",
             previous_pwm_observation="Legally observable prior action. Teacher trajectories are optimistically correlated; Student rollouts substitute its own previous output.",
             direct_modes_with_active_normal_runs=sum(r["active_ms"]>0 for r in direct_rows),deployment=False))


if __name__=="__main__":
    analyze()
