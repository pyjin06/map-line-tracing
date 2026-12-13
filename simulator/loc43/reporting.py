"""Generate independent score tables, attribution, and portable replays."""

from dataclasses import replace
from html import escape
import json
from pathlib import Path

from handoff41 import json_out
from report_sim import build_report, table
from simulate import aggregate, write_csv
from track import Track

from .bridge import BASE, ROOT, Model
from .observability import construct, references
from .shadow import MODELS, shadow_trial
from .steering import DIAGNOSTICS, SHADOW
from .study import GATE, batch, digest, lap_score, paired, rank_lap, save_laps, save_shadow
from .trial import ORIGINAL, UPPER, simulate


def possible(score,baseline,couple,strata):
    reasons=[]
    for k in ("normal","valid","sub8","lower_pass","upper_pass"):
        if score[k]<baseline[k]: reasons.append("fewer_"+k)
    for k in ("false_finish","adjacent","departures"):
        if score[k]>baseline[k]: reasons.append("more_"+k)
    if score["violations"]: reasons.append("reversal_guard_violation")
    if strata[0]["normal"]<strata[1]["normal"]: reasons.append("fewer_regular_finishes")
    if (couple["paired_median_ms"] is None or couple["paired_median_ms"]>-GATE["paired_gain_ms"]) and score["normal"]-baseline["normal"]<GATE["extra_normal"]:
        reasons.append("insufficient_gain")
    if (score["active_normal_median_ms"] or 0)<GATE["min_intervention_ms"]: reasons.append("too_little_applied_intervention")
    return reasons


def summaries(out,roster,groups,scores,frozen_hash):
    ref=GATE["reference"]
    strata=[]
    for name,runs in groups.items():
        for s in ("regular","fault","uncalibrated"):
            selection=[r for r in runs if r["stratum"]==s]
            strata.append({"stratum":s,**lap_score(selection),**paired(selection,[r for r in groups[ref] if r["stratum"]==s])})
    write_csv(out/"independent_strata.csv",strata)
    regular={r["mode"]:r for r in strata if r["stratum"]=="regular"}
    reasoning=[]
    for p in roster:
        if p.kind=="reference" or p.oracle_diagnostic:
            continue
        delta=paired(groups[p.name],groups[ref])
        failures=possible(scores[p.name],scores[ref],delta,(regular[p.name],regular[ref]))
        reasoning.append(dict(**delta,decision="retain" if not failures else "reject",criteria="|".join(failures)))
    write_csv(out/"adoption.csv",reasoning)
    json_out(out/"decision.json",dict(base=BASE,frozen_sha256=frozen_hash,criterion=GATE,
         adopted=[r["mode"] for r in reasoning if r["decision"]=="retain"],decisions=reasoning))
    attrs=[]
    for p in roster:
        if p.oracle_diagnostic or p.kind=="estimated":
            evidence=paired(groups[p.name],groups["Oracle40-fast"])
            attrs.append(dict(kind=p.kind,**lap_score(groups[p.name]),**{k:v for k,v in evidence.items() if k!="mode"}))
    write_csv(out/"oracle_state_ablation.csv",attrs)


def replays(pool,out,roster,cases,closed,scores):
    rows=[r for r,*_ in closed]
    groups={p.name:{r["case"]:r for r in rows if r["mode"]==p.name} for p in roster}
    hybrids=[p for p in roster if p.kind in ("brake","lead","gated","fusion","region")]
    best=min(hybrids,key=lambda p:rank_lap(scores[p.name]))
    d=groups["D-rate-trend"]
    oracle=groups["Oracle40-fast"]
    order=list(dict.fromkeys([*(k for k,v in groups[best.name].items() if v["timed_success"] and not d[k]["timed_success"]),
                              *(k for k,v in oracle.items() if v["timed_success"] and not groups["Estimated-Oracle"][k]["timed_success"]),
                              *(k for k,v in d.items() if v["timed_success"])]))[:3]
    order=order or [cases[0].name]
    people=[p for p in roster if p.name in {"U-TURN","D-rate-trend","Oracle40-fast","Estimated-Oracle",best.name}]
    case_map={c.name:c for c in cases}
    samples=batch(pool,simulate,((p,case_map[k],True,False) for k in order for p in people),"closed_replays")
    (out/"traces").mkdir(exist_ok=True)
    episodes=[]
    for row,trace,speeds,_ in samples:
        assert row==groups[row["mode"]][row["case"]]
        rel=f'traces/{row["mode"]}--{row["case"]}.csv'
        write_csv(out/rel,trace)
        episodes.append((row,trace,speeds,rel))
    ag,failures=aggregate(rows,[p.name for p in roster])
    write_csv(out/"aggregate.csv",ag)
    write_csv(out/"failures.csv",failures)
    write_csv(out/"segment_speeds.csv",[s for _,_,speeds,_ in closed for s in speeds])
    build_report(out,ORIGINAL,Track(ORIGINAL),episodes,ag,rows)
    file=out/"report.html"
    doc=file.read_text(encoding="utf-8")
    nav=('<p><a href="README.md">분석과 계측</a> · <a href="pose_report.html">위치·방향 재생</a> · '
         '<a href="oracle_state_ablation.csv">Oracle 상태 교체</a> · <a href="independent_strata.csv">고장 분리 결과</a></p>')
    stats=table(("모드","정상","<10 s","<9 s","<8 s","<7 s","<6 s","실패 포함 평균 ms","개입 중앙 ms"),
                ([r[k] for k in ("mode","normal","sub10","sub9","sub8","sub7","sub6","failure_penalty_ms","active_median_ms")] for r in scores.values()))
    doc=doc.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    doc=doc.replace("</nav>",f"{nav}</nav><section><h2>43-LOCALIZATION 독립 폐쇄 루프</h2>"
                    f"<p>차량 조건 {len(cases)}개 · 실패 비용 32,000ms · 실차 미검증</p>{stats}</section>",1)
    file.write_text(doc,encoding="utf-8",newline="\n")


def pose_reports(pool,out,cases,frozen,shadow):
    fitted=Model(**frozen["model"])
    d=next(p for p in SHADOW if p.name=="D-rate-trend")
    d_runs=[r for r in shadow if r[0]["mode"]==d.name]
    regular=[x for x in d_runs if x[0]["stratum"]=="regular"]
    by_case={r[0]["case"]:next(s for s in r[1] if s["estimator"]==fitted.name) for r in d_runs}
    failures=sorted(by_case.values(),key=lambda r:-r["s_max_px"])
    n_regular=min(regular,key=lambda r:by_case[r[0]["case"]]["s_mae_px"])[0]["case"]
    n_narrow=max((r for r in d_runs if r[0]["geometry"]=="upper25"),key=lambda r:r[0]["progress_percent"])[0]["case"]
    selected=dict.fromkeys((n_regular,failures[0]["case"],n_narrow))
    benchmarks=(fitted,next(m for m in MODELS if m.name=="A-lag-slip"),next(m for m in MODELS if m.name=="D-pf32"),
                next(m for m in MODELS if m.name=="E-compact"))
    replay=batch(pool,shadow_trial,((d,c,benchmarks,True) for c in cases if c.name in selected),"shadow_replays")
    (out/"pose_traces").mkdir(exist_ok=True)
    episodes=[]
    fields=("ms","ir","truth_x","truth_y","truth_s","truth_heading_deg","est_x","est_y","est_s","est_heading_deg",
            "est_lower","est_upper","estimate_ready","flags","truth_yaw_deg_s","est_yaw_deg_s")
    for lap,scores,_,_,data in replay:
        for estimator,rows in data.items():
            name=f'{estimator}--{lap["case"]}'
            path=f"pose_traces/{name}.csv"
            write_csv(out/path,rows)
            # Retain range edges and the worst point when downsampling the HTML.
            stride=max(1,len(rows)//270)
            worst=max(range(len(rows)),key=lambda i:abs(rows[i]["est_s"]-rows[i]["truth_s"]))
            idx=sorted(set([*range(0,len(rows),stride),worst,len(rows)-1]))
            score=next(r for r in scores if r["estimator"]==estimator)
            episodes.append(dict(name=name,csv=path,score=score,frames=[[rows[i][k] for k in fields] for i in idx]))
    source=Path(__file__).with_name("pose_view.html").read_text(encoding="utf-8")
    data=json.dumps(dict(fields=fields,episodes=episodes),separators=(",",":"),ensure_ascii=True).replace("<","\\u003c")
    (out/"pose_report.html").write_text(source.replace("@@POSE@@",data),encoding="utf-8",newline="\n")

    perturb=tuple(replace(m,name=m.name+mark,initial_bias_s=offset,prior_s=width,alternative_s=alternate)
                  for m in (next(m for m in MODELS if m.name=="D-pf32"),next(m for m in MODELS if m.name=="E-landmark"))
                  for mark,offset,width,alternate in (("-wrong-narrow",110,12,0),("-wrong-broad",110,80,0),
                                                       ("-alternate-branch",0,18,1000)))
    stress=batch(pool,shadow_trial,((d,c,perturb,False) for c in cases if c.name in selected),"prior_stress")
    save_shadow(out,"prior_stress",stress)


def compare_independent(pool,out,roster,cases,frozen,frozen_sha,shadow,closed):
    group,scores=save_laps(out,"independent",closed)
    summaries(out,roster,group,scores,frozen_sha)
    construct(out)
    references(out)
    replays(pool,out,roster,cases,closed,scores)
    pose_reports(pool,out,cases,frozen,shadow)
    files=("simulator/loc43/native.c","simulator/loc43/native.h","simulator/loc43/bridge.py","simulator/controller43_loc_host.c",
           "simulator/loc43/steering.py","simulator/loc43/trial.py","simulator/loc43/cases.py",
           "track_model/centerline.csv","track_model/sensor_mask.png","track_model/race_line_mask.png","track_model/finish_mask.png",
           "results/sim36/geometry/upper_only.png")
    json_out(out/"provenance.json",dict(base=BASE,frozen_sha256=frozen_sha,source_sha256={f:digest(ROOT/f) for f in files},
             mock_pwm_shadow_pairs=len(shadow),count=len(closed),controller_ms=1,ground_truth_ms=4,lap_timeout_ms=32000))
