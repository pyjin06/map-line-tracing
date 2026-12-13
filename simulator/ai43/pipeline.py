"""Reproduce the staged experiment without training on the final holdout."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

from handoff41 import json_out
from simulate import write_csv

from .scenarios import DATA_SEEDS, MODEL_SEEDS, VEHICLE_RANGES, generate, split_manifest
from .trial import Job, OUT, Policy, TEACHERS, WORK, build_all, initialize, run


def batch(pool,jobs,label):
    jobs=list(jobs)
    print(f"{label}: {len(jobs)} trials",flush=True)
    result=[]
    for i,row in enumerate(pool.map(run,jobs,chunksize=1),1):
        result.append(row)
        if i%24==0 or i==len(jobs):
            print(f"{label}: {i}/{len(jobs)}",flush=True)
    return result


def collect_jobs(policies,cases,split,work,*,teacher_label=TEACHERS[2],mix=0.):
    for policy in policies:
        for case in cases:
            path=work/"datasets"/split/f"{policy.name}--{case.name}.npz"
            yield Job(policy,case,split,collect=True,label_teacher=teacher_label,teacher_mix=mix,save_path=str(path))


def collect_teacher(pool,out,work):
    all_rows=[]
    for split in ("teacher_train","teacher_dev"):
        policies=[Policy(name,teacher=name) for name in TEACHERS]
        runs=batch(pool,collect_jobs(policies,generate(split),split,work),split)
        for row,*_ in runs:
            row["dataset_sha256"]=hashlib.sha256((work/"datasets"/split/row["dataset_file"]).read_bytes()).hexdigest()
            all_rows.append(row)
    write_csv(out/"teacher_episodes.csv",all_rows)
    json_out(out/"scenarios.json",dict(splits=split_manifest(),generation_seeds=DATA_SEEDS,model_seeds=MODEL_SEEDS,
             vehicle_assumption_ranges=VEHICLE_RANGES,delay="IR at input only; geometry truth has no delay; encoder counter delay; inference jitter",
             deadline_ms=32000,holdout_excluded_from_training=True))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage",choices=("teacher","screen","develop","holdout"),required=True)
    parser.add_argument("--jobs",type=int,default=8)
    parser.add_argument("--output",type=Path,default=OUT)
    parser.add_argument("--work",type=Path,default=WORK)
    args=parser.parse_args()
    out,work=args.output.resolve(),args.work.resolve()
    out.mkdir(parents=True,exist_ok=True)
    libs=build_all(work)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libs,)) as pool:
        if args.stage=="teacher":
            collect_teacher(pool,out,work)
        else:
            from .study import develop, holdout, screen
            {"screen":screen,"develop":develop,"holdout":holdout}[args.stage](pool,out,work)


if __name__=="__main__":
    main()
