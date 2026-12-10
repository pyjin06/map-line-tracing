"""Freeze adaptive tuning before testing the actual integrated field firmware."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
import os
from pathlib import Path

from controller import ROOT, Controller
from controller33 import FIELDS, build33, live, tuned
from optimize32 import batch, initialize, pareto_plot, rank, save_json, scores
from report_sim import build_report
from run import git
from simulate import aggregate, write_csv
from study33 import DEFAULT, conditions33, initial33, refine33
from track import Track

BASE33="53637dbbcbac550f73d011e368f5e716d4611b71"
BASE_MODES=("SAFE05","BC300","BC399","TREND","MAP-U")


def write_profile(params):
    values=",".join(f".{key}={params[key]}" for key in FIELDS)
    target=ROOT/"Inc/tuning33.h"
    target.write_text("#ifndef TUNING33_H\n#define TUNING33_H\n\n"
                      "/* Frozen on training scenarios before compound holdout. */\n"
                      f"#define ADAPTIVE33_PROFILE {{ {values} }}\n\n#endif\n",
                      encoding="utf-8",newline="\n")


def selection(ranked, candidates):
    # Fixed training-only order: safe valid laps, wrong-line avoidance, then pace.
    ordered=sorted(ranked,key=rank)
    return next(r for r in ordered if r["safe"] and r["candidate"] in candidates)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"tests/out/sim33/results")
    parser.add_argument("--jobs",type=int,default=min(8,os.cpu_count() or 1))
    parser.add_argument("--freeze",action="store_true",help="write the training winner to Inc/tuning33.h before holdout")
    parser.add_argument("--commit",help="use an archived source revision for search and field validation")
    args=parser.parse_args()
    if args.commit and args.freeze:
        parser.error("--freeze writes to the working tree and cannot be combined with --commit")
    commit=git("rev-parse",f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out=args.output.resolve()
    (out/"traces").mkdir(parents=True,exist_ok=True)
    training, holdout=conditions33()
    assert not ({tuple(asdict(p).values()) for p in training.values()} &
                {tuple(asdict(p).values()) for p in holdout.values()})
    trials={}
    search=[]
    c1=initial33()
    stage1=list(training)[:3]
    libs=build33(ROOT/"tests/out/sim33/search",commit,tuner=True)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libs,)) as pool:
        for row,_,_ in batch(pool,[(tuned(label,p),n,training[n],None,"coarse33")
                                   for label,p in c1.items() for n in stage1],"coarse33"):
            trials[row["mode"],row["case"]]=row
            search.append(row)
        rank1=sorted([scores(tuned(label,p),[trials[label,n] for n in stage1],nominal_case="nominal33")
                      for label,p in c1.items()],key=rank)
        c2=refine33(c1,[r["candidate"] for r in rank1])
        for row,_,_ in batch(pool,[(tuned(label,p),n,config,None,"refine33")
                                  for label,p in c2.items() for n,config in training.items()
                                  if (label,n) not in trials],"refine33"):
            trials[row["mode"],row["case"]]=row
            search.append(row)
        train_scores=sorted([scores(tuned(label,p),[trials[label,n] for n in training],nominal_case="nominal33")
                             for label,p in c2.items()],key=rank)
    frozen=selection(train_scores,c2)
    params=c2[frozen["candidate"]]
    save_json(out/"frozen_adaptive.json", {"training_label":frozen["candidate"],"parameters":params,
                                         "training_score":frozen,"frozen_before_holdout":True})
    if args.freeze:
        write_profile(params)
    print("Frozen before validation:",frozen["candidate"],params,flush=True)
    libs.update(build33(ROOT/"tests/out/sim33/final",commit))
    live_candidates=[live(label) for label in (*BASE_MODES,"ADAPTIVE")]
    adaptive_check=tuned("frozen-parity",params)
    ablations=[tuned(f"factor-{label}",{**DEFAULT,"policy":p}) for label,p in (("A",0),("AB",1),("AC",2),("ABC",3))]
    candidates={c.label:c for c in (*live_candidates,*ablations)}
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libs,)) as pool:
        # Spot-check enough IR activity to cover ramp, hard-turn and recovery actions.
        with (
            Controller(libs, "ADAPTIVE", selection=live("ADAPTIVE").selection) as firm,
            Controller(libs, adaptive_check.label, selection=adaptive_check.selection,
                       tuning=adaptive_check.tuning) as configured,
        ):
            for tick,raw in enumerate([6]*200+[4]*34+[12]*30+[8]*30+[9]*20+[0]*115+[6]*200):
                a,b=firm.step(tick,raw),configured.step(tick,raw)
                if any(getattr(a,k)!=getattr(b,k) for k in
                       ("req_left","req_right","left12","left34","right12","right34","finish")):
                    raise ValueError("Field tuning differs from frozen winner; use --freeze or check tuning33.h.")
        payloads=[(c,case,config,15 if case in ("check_01","check_07") else None,"holdout33")
                  for c in candidates.values() for case,config in holdout.items()]
        result=batch(pool,payloads,"holdout33")
    episodes, speeds=[],[]
    for summary, trace, segment in result:
        speeds.extend(segment)
        if trace:
            rel=f'traces/{summary["mode"]}--{summary["case"]}.csv'
            write_csv(out/rel,trace)
            episodes.append((summary,trace,segment,rel))
    rows=[r for r,_,_ in result]
    combined, failures=aggregate(rows,candidates)
    held=sorted([scores(c,[r for r in rows if r["mode"]==c.label]) for c in candidates.values()],key=rank)
    for name,data in (("summary",rows),("aggregate",combined),("holdout_scores",held),
                      ("coarse_scores",rank1),("training_scores",train_scores),
                      ("search_runs",search),("segment_speeds",speeds),("failures",failures)):
        if data:
            write_csv(out/f"{name}.csv",data)
        else:
            (out/f"{name}.csv").write_text("mode,segment,trials\n",encoding="utf-8",newline="\n")
    track=Track(ROOT/"track_model")
    save_json(out/"manifest.json", {
        "base_commit":BASE33,"firmware_commit":commit,"track_sha256":track.hashes,"train":{n:asdict(c) for n,c in training.items()},
        "holdout":{n:asdict(c) for n,c in holdout.items()},"coarse_cases":stage1,
        "candidates":{**c1,**c2},"holds":{c.label:asdict(c) for c in candidates.values()},
        "limiting_ms":32000,"adaptive_FSM_fields":FIELDS,"freeze":params,
    })
    build_report(out,ROOT/"track_model",track,episodes,combined,rows)
    pareto_plot(out/"holdout.svg",held)
    target=out/"report.html"
    html=target.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","33번 실차 통합판 · 독립 검증")
    html=html.replace('<section id="replay">','<p><a href="frozen_adaptive.json">고정 파라미터</a> · '
                      '<a href="search_runs.csv">탐색 원자료</a> · <a href="holdout_scores.csv">독립 집계</a> · '
                      '<a href="holdout.svg">완주율과 시간 비교</a></p><section id="replay">')
    target.write_text(html,encoding="utf-8",newline="\n")
    print(f"{len(search)} train, {len(rows)} holdout",flush=True)


if __name__=="__main__":
    main()
