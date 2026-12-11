"""Search the C controls on development cases, then score frozen modes on fresh cases."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
import os
from pathlib import Path
from statistics import pvariance

from controller import ROOT
from controller33 import FIELDS, build33
from controller35 import BASE35, SAFE35, FIELD_MENU35, FIELDS35, board35, build35, tuned35
from experiment import run_trial
from experiment35 import Trial35, optics35
from optimize32 import pareto_plot, save_json, scores
from report_sim import build_report
from run import git, source
from simulate import aggregate, write_csv
from study35 import coarse35, confirmation35, refine35, study35
from track import Track

BASELINES=("BC300","ABC","AC","BC399","ADAPTIVE","MAP-U","ENC","SAFE05")
TRACE_CASES=("final_02","final_04","final_07")


def init35(libs):
    global LIBS, TRACK
    LIBS=libs
    TRACK=Track(ROOT/"track_model")


def one(item):
    candidate, case, (v,e,variation), rate, split=item
    model=Trial35(candidate,e,case)
    row,trace,speeds=run_trial(LIBS,candidate.label,case,v,TRACK,candidate=candidate,trace_ms=rate,
                               encoder=model,optics_mask=optics35(TRACK,v) if variation else None)
    telemetry=model.upper_events if split=="independent35" else []
    return {"split":split,"family":candidate.family,**row},trace,speeds,telemetry


def batch(pool,items,name):
    print(f"{name}: {len(items)} trials",flush=True)
    rows=[]
    for index,result in enumerate(pool.map(one,items,chunksize=2),1):
        rows.append(result)
        if index%60==0 or index==len(items): print(f"{name}: {index}/{len(items)}",flush=True)
    return rows


def score35(c,rows):
    score=scores(c,rows)
    times=[r["lap_ms"] for r in rows if r["timed_success"]]
    return {**score, "sub8_success":sum(t<=8000 for t in times),
            "timed_variance_s2":round(pvariance(times)/1000000,4) if len(times)>1 else None,
            "untrusted_assist":sum(r["untrusted_encoder_assists"] or 0 for r in rows),
            "local_controls":sum(r["local_action_samples"] or 0 for r in rows),
            "upper_local_controls":sum(r["upper_local_action_samples"] or 0 for r in rows),
            "actual_encoder_ms":sum(r["actual_encoder_ms"] or 0 for r in rows),
            "recovered_development":sum(r["timed_success"] for r in rows if r["case"] in ("develop_fresh_02","develop_fresh_04"))}


def order(r):
    return (-r["safe"],r["untrusted_assist"],-r["timed_success"],-r["valid_lap"],-r["upper_pass"],
            r["wrong_line"],-r["sub8_success"],r["penalty_mean_ms"],
            r["median_time_ms"] if r["median_time_ms"] is not None else float("inf"),
            r["timed_variance_s2"] if r["timed_variance_s2"] is not None else float("inf"),r["candidate"])


def frozen_header(p):
    pace=",".join(str(p[k]) for k in FIELDS)
    other=", ".join(f'.{"hold_ms" if k=="hold_ms_h" else k}={p[k]}' for k in FIELDS35[len(FIELDS):])
    return ("#ifndef TUNING35_H\n#define TUNING35_H\n\n"
            "/* Parameters selected on development cases before independent validation. */\n"
            f"#define HYBRID35_PROFILE {{ .pace={{{pace}}}, {other} }}\n\n#endif\n")


def generate_report(out,complete,modes):
    summaries=[]
    episodes=[]
    speeds=[]
    events=[]
    for row,trace,segment,event_rows in complete:
        summaries.append(row)
        speeds.extend(segment)
        events.extend(event_rows)
        if trace:
            path=f'traces/{row["mode"]}--{row["case"]}.csv'
            write_csv(out/path,trace)
            episodes.append((row,trace,segment,path))
    aggregate_rows,failures=aggregate(summaries,modes)
    ranked=sorted([score35(c,[r for r in summaries if r["mode"]==c.label]) for c in modes.values()],key=order)
    for name,rows in (("summary",summaries),("aggregate",aggregate_rows),("holdout_scores",ranked),
                      ("segment_speeds",speeds),("failures",failures),("local_actions",events)):
        if rows:
            write_csv(out/f"{name}.csv",rows)
    track=Track(ROOT/"track_model")
    build_report(out,ROOT/"track_model",track,episodes,aggregate_rows,summaries)
    pareto_plot(out/"pareto.svg",ranked)
    file=out/"report.html"
    html=file.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","35번 U턴 집중 최적화 · 독립 검증")
    html=html.replace('<section id="replay">','<p><a href="baseline/upper_metrics.csv">34번 상단 실패 분석</a> · '
                      '<a href="holdout_scores.csv">8초 이내 횟수와 분산</a> · '
                      '<a href="frozen_selection.json">현장 고정 설정</a> · <a href="pareto.svg">완주율–시간</a></p>'
                      '<section id="replay">')
    file.write_text(html,encoding="utf-8",newline="\n")
    return track.hashes


def configuration(cases):
    return {name:{"vehicle":asdict(v),"wheel_model":asdict(e),"vary_tape_footprint":o} for name,(v,e,o) in cases.items()}


def check_splits(train,hold):
    def vehicles(value):
        if isinstance(value,dict):
            if set(asdict(next(iter(hold.values()))[0]))<=value.keys():
                yield value
            else:
                for part in value.values(): yield from vehicles(part)
        if isinstance(value,list):
            for item in value: yield from vehicles(item)
    earlier=[]
    for version in (31,32,33,34):
        f=ROOT/f"results/sim{version}/manifest.json"
        earlier.extend(vehicles(json.loads(f.read_text(encoding="utf-8"))))
    assert all(v!=t for v,_,_ in hold.values() for t,_,_ in train.values())
    assert all(asdict(v) not in earlier for v,_,_ in hold.values())


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output",type=Path,default=ROOT/"results/sim35")
    ap.add_argument("--jobs",type=int,default=min(8,os.cpu_count() or 1))
    ap.add_argument("--freeze",action="store_true",help="write the winning development-only profile before validation")
    ap.add_argument("--commit",help="build the archived STM32 sources")
    args=ap.parse_args()
    if args.freeze and args.commit: ap.error("--freeze writes the working tree")
    commit=git("rev-parse",f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out=args.output.resolve()
    (out/"traces").mkdir(parents=True,exist_ok=True)
    train,hold=study35()
    check_splits(train,hold)
    stage1=list(train)[:4]
    c1=coarse35()
    runs=[]
    data={}
    work=ROOT/"tests/out/sim35"
    libs=build35(work/"training",commit,tuner=True)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=init35,initargs=(libs,)) as pool:
        def run_jobs(candidates,names,split):
            todo=[(c,n,train[n],None,split) for c in candidates for n in names if (c.label,n) not in data]
            for row,_,_,_ in batch(pool,todo,split):
                data[row["mode"],row["case"]]=row
                runs.append(row)
        def evaluate(group,names):
            return sorted([score35(c,[data[c.label,n] for n in names]) for c in group],key=order)
        initial=[tuned35(label,p) for label,p in c1.items()]
        run_jobs(initial,stage1,"coarse35")
        coarse=evaluate(initial,stage1)
        c2=refine35(c1,[r["candidate"] for r in coarse])
        developed=[tuned35(label,p) for label,p in c2.items()]
        refs=[board35(n) for n in BASELINES if n!="SAFE05"]
        run_jobs((*developed,*refs),train,"refine35")
        refined=evaluate(developed,train)
        refs_scored=evaluate(refs,train)
        selected=next(r for r in refined if r["safe"] and r["upper_local_controls"] and c2[r["candidate"]]["features"]&2)
        base=c2[selected["candidate"]]
        wheel_search={f"local-encoder-{speed}-{turn}":{**base,"features":base["features"]|4,"speed_mm_s":speed,
                      "release_mm":turn} for speed,turn in ((350,130),(380,175),(440,145),(515,145),(470,200),(560,180))}
        wheel_modes=[tuned35(label,p) for label,p in wheel_search.items()]
        run_jobs(wheel_modes,train,"encoder35")
        encoder_scores=evaluate(wheel_modes,train)
        enc=next(r for r in encoder_scores if r["safe"] and not r["untrusted_assist"])
    parameters=wheel_search[enc["candidate"]]
    encoder_gain=enc["timed_success"]>selected["timed_success"] or enc["upper_pass"]>selected["upper_pass"] or (
        enc["sub8_success"]>selected["sub8_success"] or enc["penalty_mean_ms"]<=selected["penalty_mean_ms"]*.98)
    show_encoder=(encoder_gain and enc["actual_encoder_ms"]>25 and enc["timed_success"]>=selected["timed_success"] and
                  enc["upper_pass"]>=selected["upper_pass"] and enc["wrong_line"]<=selected["wrong_line"])
    header=frozen_header(parameters)
    if args.freeze:
        (ROOT/"Inc/tuning35.h").write_text(header,encoding="utf-8",newline="\n")
    elif source(commit,"Inc/tuning35.h")!=header:
        raise ValueError("Board tuning does not match the development freeze")
    leaders={}
    for r in refined:
        leaders.setdefault(c2[r["candidate"]]["features"],r["candidate"])
    reports=[tuned35(f"H{n+1}",c2[leaders[n]]) for n in (0,1)]
    if base["features"]&1:
        reports.append(tuned35("H3-local-only",c2[leaders[2]]))
    candidates={m.label:m for m in (*[board35(n) for n in (*BASELINES,"U-TURN","ENC-L")],*reports)}
    save_json(out/"frozen_selection.json",{"before_independent":True,"firmware_parameters":parameters,
                "ir_training":selected,"encoder_training":enc,"training_encoder_gain":show_encoder,
                "field_menu":FIELD_MENU35,"training_reference":refs_scored,
                "parameters_by_mode":{c.label:dict(zip(FIELDS35,c.tuning or ())) for c in reports}})
    print("Frozen before independent runs",selected["candidate"],enc["candidate"],parameters,flush=True)
    libs.update(build35(work/"validation",commit))
    libs.update(build33(work/"safe05",SAFE35))
    confirmation=confirmation35()
    assert all(v!=h for v,_,_ in confirmation.values() for h,_,_ in hold.values())
    check_splits(train,confirmation)
    confirms=[candidates[n] for n in ("BC300","ABC","AC","U-TURN","ENC-L","ENC")]
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=init35,initargs=(libs,)) as pool:
        complete=batch(pool,[(c,n,cfg,12 if n in TRACE_CASES else None,"independent35")
                             for c in candidates.values() for n,cfg in hold.items()],"independent35")
        rerun=batch(pool,[(c,n,cfg,None,"confirmation35") for c in confirms for n,cfg in confirmation.items()],"confirmation35")
    hashes=generate_report(out,complete,candidates)
    confirmation_runs=[r for r,_,_,_ in rerun]
    confirmation_scores=sorted([score35(c,[r for r in confirmation_runs if r["mode"]==c.label]) for c in confirms],key=order)
    write_csv(out/"confirmation.csv",confirmation_runs)
    write_csv(out/"confirmation_scores.csv",confirmation_scores)
    for name,rows in (("search_runs",runs),("coarse_scores",coarse),("training_scores",refined),
                      ("encoder_training_scores",encoder_scores)):
        write_csv(out/f"{name}.csv",rows)
    save_json(out/"manifest.json",{"base_commit":BASE35,"firmware_commit":commit,"track_sha256":hashes,
                "develop":configuration(train),"independent":configuration(hold),"confirmation":configuration(confirmation),"coarse_cases":stage1,
                "profiles":{**c1,**c2,**wheel_search},"mode_candidates":{k:asdict(v) for k,v in candidates.items()},
                "trace_cases":TRACE_CASES,"timeout_ms":32000,"time_penalty_for_failure_ms":32000})
    print(f"{len(runs)} development trials, {len(complete)} independent trials",flush=True)


if __name__=="__main__":
    main()
