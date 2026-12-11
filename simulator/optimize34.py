"""Train encoder assists, freeze an STM32 profile, and evaluate fresh conditions."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
import os
from pathlib import Path

from controller import ROOT
from controller33 import build33
from controller34 import FIELDS34, MODES34, board, build34, prototype
from experiment import run_trial
from experiment34 import EncoderTrial34
from optimize32 import pareto_plot, save_json, scores
from report_sim import build_report
from run import git
from simulate import aggregate, write_csv
from study34 import DEFAULT34, conditions34, initial34, refine34
from track import Track

BASE34 = "bf7346ef65538b499980b0e4562d0c0b97b1d5c1"
BASELINES = ("BC300", "BC399", "SAFE05", "ADAPTIVE", "AC", "ABC", "MAP-U")


def init34(libs):
    global LIBRARIES, TRACK
    LIBRARIES = libs
    TRACK = Track(ROOT/"track_model")


def trial34(item):
    candidate, name, (vehicle, encoder), trace_rate, split = item
    session = EncoderTrial34(candidate, encoder, name)
    row, trace, speeds = run_trial(LIBRARIES, candidate.label, name, vehicle, TRACK,
                                   candidate=candidate, trace_ms=trace_rate, encoder=session)
    return {"split":split,"family":candidate.family,**row}, trace, speeds, session.events


def batch(pool, items, label):
    print(f"{label}: {len(items)} trials", flush=True)
    collected = []
    for i, result in enumerate(pool.map(trial34, items, chunksize=2), 1):
        collected.append(result)
        if i%60==0 or i==len(items):
            print(f"{label}: {i}/{len(items)}", flush=True)
    return collected


def score34(candidate, rows):
    score = scores(candidate, rows, nominal_case="train_center")
    def total(col):
        return sum(r[col] or 0 for r in rows)
    return {**score,"false_corners":total("course_false"),"missed_corners":total("course_missed"),
            "fault_assists":total("enc_untrusted_assist_ticks"),"relocks":total("enc_recoveries"),
            "assist_steps":sum(total(f"enc_{feature}_steps") for feature in ("brake","exit","recover"))}


def rank34(r):
    return (-r["safe"], r["fault_assists"], -r["timed_success"], -r["valid_lap"], r["wrong_line"],
            r["false_corners"], r["missed_corners"], -r["upper_pass"], r["penalty_mean_ms"], r["candidate"])


def freeze_header(p):
    values = ", ".join(f".{key}={p[key]}" for key in FIELDS34)
    (ROOT/"Inc/tuning34.h").write_text("#ifndef TUNING34_H\n#define TUNING34_H\n\n"
                                      "/* Frozen on training cases before independent validation. */\n"
                                      f"#define ENCODER34_PROFILE {{ {values} }}\n\n#endif\n",
                                      encoding="utf-8",newline="\n")


def inputs_json(conditions):
    return {name: {"vehicle":asdict(plant),"encoder":asdict(enc)} for name,(plant,enc) in conditions.items()}


def write_outputs(out, found, candidates):
    episodes, speeds, events = [], [], []
    for summary, trace, metrics, corners in found:
        speeds.extend(metrics)
        events.extend(corners)
        if trace:
            rel=f'traces/{summary["mode"]}--{summary["case"]}.csv'
            write_csv(out/rel,trace)
            episodes.append((summary,trace,metrics,rel))
    rows = [r for r,_,_,_ in found]
    aggregate_rows, failures = aggregate(rows,candidates)
    selected = sorted([score34(c,[r for r in rows if r["mode"]==c.label])
                       for c in candidates.values()],key=rank34)
    pose = [{k:r[k] for k in ("mode","case","failure_segment",*(key for key in r if key.startswith("enc_")))}
            for r in rows if r["enc_calibrated"] is not None]
    for label,data in (("summary",rows),("aggregate",aggregate_rows),("holdout_scores",selected),
                       ("pose_error",pose),("corner_events",events),("segment_speeds",speeds),("failures",failures)):
        write_csv(out/f"{label}.csv",data)
    track=Track(ROOT/"track_model")
    build_report(out,ROOT/"track_model",track,episodes,aggregate_rows,rows)
    pareto_plot(out/"pareto.svg",selected)
    report=out/"report.html"
    html=report.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","34번 엔코더 코스 제어 · 독립 검증")
    html=html.replace('<section id="replay">','<p><a href="frozen_encoder.json">펌웨어 설정</a> · '
                      '<a href="pose_error.csv">위치 오차</a> · <a href="corner_events.csv">코너와 오류 이벤트</a> · '
                      '<a href="pareto.svg">완주율과 시간</a></p><section id="replay">')
    report.write_text(html,encoding="utf-8",newline="\n")
    return track.hashes


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"tests/out/sim34/results")
    parser.add_argument("--jobs", type=int, default=min(8,os.cpu_count() or 1))
    parser.add_argument("--freeze", action="store_true", help="write the training-only winner before holdout")
    parser.add_argument("--commit", help="read the frozen firmware from a committed tree")
    args=parser.parse_args()
    if args.freeze and args.commit:
        parser.error("--freeze is a working-tree operation")
    commit=git("rev-parse", f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out=args.output.resolve()
    (out/"traces").mkdir(parents=True,exist_ok=True)
    train, hold=conditions34()
    prior=json.loads((ROOT/"results/sim33/manifest.json").read_text(encoding="utf-8"))
    assert all(asdict(v) not in prior["holdout"].values() for v,_ in (*train.values(),*hold.values()))
    assert all(v!=h for v,_ in train.values() for h,_ in hold.values())
    stage1=list(train)[:3]
    c1=initial34()
    search=[]
    outcomes={}
    work=ROOT/"tests/out/sim34"
    libs=build34(work/"training",commit,tuner=True)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=init34,initargs=(libs,)) as pool:
        for row,_,_,_ in batch(pool,[(prototype(label,p),case,train[case],None,"coarse34")
                                      for label,p in c1.items() for case in stage1],"coarse34"):
            search.append(row)
            outcomes[row["mode"],row["case"]]=row
        coarse=sorted([score34(prototype(label,p),[outcomes[label,n] for n in stage1])
                       for label,p in c1.items()],key=rank34)
        c2=refine34(c1,[r["candidate"] for r in coarse])
        for row,_,_,_ in batch(pool,[(prototype(label,p),n,cfg,None,"refine34")
                                      for label,p in c2.items() for n,cfg in train.items()
                                      if (label,n) not in outcomes],"refine34"):
            search.append(row)
            outcomes[row["mode"],row["case"]]=row
        ranked=sorted([score34(prototype(label,p),[outcomes[label,n] for n in train])
                       for label,p in c2.items()],key=rank34)
    selected=next(r for r in ranked if r["safe"] and not r["fault_assists"] and r["assist_steps"]>0)
    params=c2[selected["candidate"]]
    if args.freeze:
        freeze_header(params)
    else:
        from run import source
        header=source(commit,"Inc/tuning34.h")
        if any(f".{key}={value}" not in header for key,value in params.items()):
            raise ValueError("Board differs from training freeze. Run with --freeze or select its source revision.")
    save_json(out/"frozen_encoder.json",{"before_holdout":True, "mode":"ENC", "reference":MODES34[params["base"]],
                                         "parameters":params,"training":selected})
    print("Frozen before independent validation:",selected["candidate"],params,flush=True)
    libs.update(build34(work/"validation",commit))
    libs.update(build33(work/"base33",BASE34))
    competitors=[board(m) for m in (*BASELINES,"ENC")]
    competitors.extend(prototype(f"BC399-{name}",{**DEFAULT34,"features":flags}) for name,flags in
                       (("entry",0),("brake",1),("exit",2),("recover",4),("all",7)))
    competitors.extend(prototype(f"{name}-ENC",{**params,"base":MODES34.index(name)}) for name in ("AC","ABC"))
    candidates={c.label:c for c in competitors}
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=init34,initargs=(libs,)) as pool:
        found=batch(pool,[(c,n,config,16 if n in ("fresh_01","fresh_07") else None,"holdout34")
                          for c in candidates.values() for n,config in hold.items()],"holdout34")
    hashes=write_outputs(out,found,candidates)
    for label,rows in (("search_runs",search),("coarse_scores",coarse),("training_scores",ranked)):
        write_csv(out/f"{label}.csv",rows)
    save_json(out/"manifest.json",{"base_commit":BASE34,"firmware_commit":commit,"track_sha256":hashes,
                                   "train":inputs_json(train),"holdout":inputs_json(hold),"coarse_cases":stage1,
                                   "training_candidates":{**c1,**c2},"holdout_modes":{k:asdict(c) for k,c in candidates.items()},
                                   "tuning_fields":FIELDS34,"calibration":"C meter-capture panel via synthetic counters"})
    print(f"{len(search)} training runs, {len(found)} holdout runs",flush=True)


if __name__=="__main__":
    main()
