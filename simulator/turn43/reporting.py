"""Score the frozen holdout and render portable, selected replay artifacts."""

from dataclasses import asdict
from html import escape
import json
from pathlib import Path
import re

from handoff41 import json_out, read_csv
from report_sim import build_report, table
from simulate import aggregate, write_csv
from track import Track

from .bridge import BASELINES, Policy, Setup
from .cases import corner_cases, lap_cases
from .lap import BASE, ROOT, one_lap
from .study import (BASELINE, CLOCKS, GATE, TIME_GRID, corner_batch, digest, lap_batch, lap_score,
                    paired, rank_lap, run_batch, save_runs)


def decision(score, base, normal, normal_base, match, gate):
    reasons=[]
    for counter in ("violations", "adjacent", "departures", "false_finish"):
        if score[counter]>base[counter] or (counter=="violations" and score[counter]):
            reasons.append(f"more_{counter}")
    for counter in ("normal", "valid", "lower_pass", "upper_pass", "sub8"):
        if score[counter]<base[counter]:
            reasons.append(f"fewer_{counter}")
    if normal["normal"]<normal_base["normal"]:
        reasons.append("fewer_normal_without_encoder_fault")
    common=match["paired_median_ms"]
    if score["normal"]-base["normal"]<gate["normal_gain"] and (common is None or common>-gate["common_gain_ms"]):
        reasons.append("below_minimum_gain")
    return reasons


def selection(out, roster, grouped, scores, frozen, frozen_sha):
    base=grouped[BASELINE.name]
    strata=[]
    classifications={"regular":lambda r:not r["condition_fault"],
                     "fault_or_uncalibrated":lambda r:r["condition_fault"],
                     "fault_injection":lambda r:r["encoder_injection"]!="none",
                     "uncalibrated":lambda r:not r["encoder_calibrated"]}
    for mode,runs in grouped.items():
        for label,matches in classifications.items():
            rows=[r for r in runs if matches(r)]
            ref=[r for r in base if matches(r)]
            strata.append({"stratum":label,**lap_score(rows),**paired(rows,ref)})
    write_csv(out/"independent_fault_strata.csv",strata)
    regular={r["mode"]:r for r in strata if r["stratum"]=="regular"}
    checks=[]
    for policy in roster:
        if policy.family=="reference":
            continue
        mode=policy.name
        match=paired(grouped[mode],base)
        reasons=decision(scores[mode],scores[BASELINE.name],regular[mode],regular[BASELINE.name],match,frozen["gate"])
        checks.append(dict(**match,accepted=int(not reasons),reasons=";".join(reasons)))
    write_csv(out/"adoption.csv",checks)
    course=paired(grouped["E-course"],grouped["E-local-reference"])
    local={r["case"]:r["pwm_sequence_sha256"] for r in grouped["E-local-reference"]}
    course.update(shortened_limits_flag_ms=scores["E-course"]["coarse_phase_overlay_total_ms"],
                  identical_request_applied_finish_runs=sum(r["pwm_sequence_sha256"]==local[r["case"]] for r in grouped["E-course"]))
    write_csv(out/"course_pair.csv",[course])
    if "F-d-rate-trend-combo" in grouped:
        compare=paired(grouped["F-d-rate-trend-combo"],grouped["D-rate-trend"])
        compare.update(normal_delta=scores["F-d-rate-trend-combo"]["normal"]-scores["D-rate-trend"]["normal"],
                       lower_pass_delta=scores["F-d-rate-trend-combo"]["lower_pass"]-scores["D-rate-trend"]["lower_pass"])
        write_csv(out/"prior_pair.csv",[compare])
    json_out(out/"decision.json",dict(base=BASE,frozen_sha256=frozen_sha,holdout_n=len(base),
             reference=BASELINE.name,adopted=[r["mode"] for r in checks if r["accepted"]],
             gate=frozen["gate"],same_case_pairs=checks,course_pair=course))
    return checks


def clock_chart(out):
    data={r["mode"]:r for r in read_csv(out/"clock_grid_scores.csv")}
    max_n=int(data["U-TURN"]["cases"])
    palette=("#4056a1", "#b35b18", "#087b6c", "#91357b")
    svg=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 780 370" role="img" aria-labelledby="title">',
         '<title id="title">시작 신호와 회전 유지 시간별 개별 코너 통과</title>',
         '<rect width="780" height="370" fill="#fff"/>',
         '<g font-family="system-ui, sans-serif" fill="#203348" font-size="13">',
         '<text x="32" y="32" font-size="21">고정 유지 시간과 개별 코너 통과</text>',
         '<text x="32" y="54">명목 속도 세 가지와 좁은 상단 U턴 · 19개 동일 시작 상태</text>']
    def x(ms):
        return 75+ms*4.3
    def y(n):
        return 294-n*11.4
    for n in (*range(0,max_n,4),max_n):
        svg.extend((f'<path d="M75 {y(n):.1f}H720" stroke="#dde5ec"/>',
                    f'<text x="65" y="{y(n)+4:.1f}" text-anchor="end">{n}/{max_n}</text>'))
    base=y(int(data["U-TURN"]["passed"]))
    svg.append(f'<path d="M75 {base:.1f}H720" stroke="#506174" stroke-dasharray="6 5"/>')
    for ms in TIME_GRID:
        if ms not in (5,15):
            svg.append(f'<text x="{x(ms):.1f}" y="315" text-anchor="middle">{ms}</text>')
    for i,(clock,color) in enumerate(zip(CLOCKS,palette)):
        points=[(x(ms)+(i-1.5)*2,y(int(data[f"A-{clock}-{ms:03}"]["passed"]))) for ms in TIME_GRID]
        poly=" ".join(f"{a:.2f},{b:.2f}" for a,b in points)
        svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="2" points="{poly}"/>')
        for ms,(a,b) in zip(TIME_GRID,points):
            svg.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="3.3" fill="{color}"><title>'
                       f'{clock}, {ms} ms, {data[f"A-{clock}-{ms:03}"]["passed"]}/{max_n}</title></circle>')
        svg.append(f'<text x="{31+i*126}" y="351" fill="{color}">{clock}</text>')
    svg.append('<text x="720" y="334" text-anchor="end">유지 시간 ms</text>')
    svg.append('<text x="545" y="351">점선 U-TURN</text></g></svg>')
    (out/"clock_sweep.svg").write_text("\n".join(svg)+"\n",encoding="utf-8",newline="\n")


def corner_report(pool,out,roster,frozen):
    # Closed-loop corner ranking stays based on all fixtures. These examples
    # expose both signs of the effect with the same pose and sensor preamble.
    all_rows=read_csv(out/"clock_compound.csv")
    original={r["case"]:r for r in all_rows if r["mode"]==BASELINE.name}
    fixed=frozen["corner_leaders"]["A"]
    fixed_rows=[r for r in all_rows if r["mode"]==fixed]
    win=next((r for r in fixed_rows if r["passed"]>original[r["case"]]["passed"]),None)
    loss=next((r for r in fixed_rows if r["passed"]<original[r["case"]]["passed"]),None)
    names={"first_left-offset","upper_u-lag","upper_u-narrow",*(r["case"] for r in (win,loss) if r)}
    fixtures=[c for c in corner_cases(True) if c.name in names]
    people=[p for p in roster if p==BASELINE or p.family in {"B","C","F"}]
    raw_setup=next(r for r in frozen["all_development_setups"] if r["name"]==fixed)
    people=list(dict.fromkeys((*people,Policy(fixed,"A",Setup(**raw_setup["setup"])),
                               next(p for p in roster if p.name=="E-local-reference"))))
    jobs=corner_batch(pool,people,fixtures,"corner_replays",True)
    grid_fixture=next(c for c in corner_cases() if c.name=="first_left-fast")
    overhold=Policy("A-ir-060","A",Setup(**next(r["setup"] for r in frozen["all_development_setups"] if r["name"]=="A-ir-060")))
    jobs.extend(corner_batch(pool,[BASELINE,overhold],[grid_fixture],"long_hold_failure_replay",True))
    clock_chart(out)
    (out/"corner_traces").mkdir(exist_ok=True)
    frame_keys=("ms","x_px","y_px","heading_deg","yaw_deg_s","ir","req_left","req_right","pwm_left","pwm_right",
                "enc_diff_mm_s","signed_heading_error_deg","turn_state","actual_turn_ms","protected_sides",
                "progress_px","enc_trusted")
    episodes=[]
    for row,trace in jobs:
        rel=f'corner_traces/{row["mode"]}--{row["case"]}.csv'
        write_csv(out/rel,trace)
        episodes.append(dict(summary=row,trace=rel,frames=[[r[k] for k in frame_keys] for r in trace]))
    track=Track(ROOT/"track_model")
    source=Path(__file__).with_name("corner_view.html").read_text(encoding="utf-8")
    payload=json.dumps(dict(size=track.size,keys=frame_keys,episodes=episodes),separators=(",",":"),ensure_ascii=True)
    (out/"corner_report.html").write_text(source.replace("@@DATA@@",payload.replace("<","\\u003c")),
                                          encoding="utf-8",newline="\n")


def main_report(pool,out,roster,holdout,runs,scores,checks):
    rows=[r for r,*_ in runs]
    base={r["case"]:r for r in rows if r["mode"]==BASELINE.name}
    best=sorted((p for p in roster if p.family!="reference"),key=lambda p:rank_lap(scores[p.name]))[0]
    rival={r["case"]:r for r in rows if r["mode"]==best.name}
    common=[r for k,r in rival.items() if r["timed_success"] and base[k]["timed_success"]]
    gained=[r for k,r in rival.items() if r["timed_success"] and not base[k]["timed_success"]]
    lost=[r for k,r in rival.items() if not r["timed_success"] and base[k]["timed_success"]]
    upper=[r for r in base.values() if r["failure_segment"]=="upper_u" and not r["timed_success"]]
    common_best=min(common,key=lambda r:r["finish_ms"]-base[r["case"]]["finish_ms"],default=None)
    names=list(dict.fromkeys(r["case"] for r in (common_best,*gained[:1],*lost[:1],*upper[:1]) if r))[:4]
    if not names:
        names=[holdout[0].name]
    shown=list(dict.fromkeys([BASELINE,best,next(p for p in roster if p.name=="D-rate-trend"),
                             next(p for p in roster if p.name=="BC300")]))
    selected={c.name:c for c in holdout}
    examples=run_batch(pool,one_lap,((p,selected[n],"replay",True,p in (BASELINE,best))
                                    for n in names for p in shown),"lap_replays")
    for folder in ("traces","trace_1ms"):
        (out/folder).mkdir(exist_ok=True)
    episodes=[]
    for row,trace,speed,_,dense in examples:
        original=next(r for r in rows if r["mode"]==row["mode"] and r["case"]==row["case"])
        assert row | {"dataset":"independent"}==original, (row["mode"],row["case"],"Replay diverged")
        file=f'{row["mode"]}--{row["case"]}.csv'
        rel=f"traces/{file}"
        write_csv(out/rel,trace)
        if dense:
            write_csv(out/"trace_1ms"/file,dense)
        episodes.append((row,trace,speed,rel))
    ag,failures=aggregate(rows,scores)
    write_csv(out/"aggregate.csv",ag)
    if failures:
        write_csv(out/"failures.csv",failures)
    else:
        (out/"failures.csv").write_text("mode,segment,trials\n",encoding="utf-8",newline="\n")
    track_root=ROOT/"track_model"
    build_report(out,track_root,Track(track_root),episodes,ag,rows)
    dest=out/"report.html"
    rendered=dest.read_text(encoding="utf-8")
    links=(('<a href="README.md">연구 결과와 현장 점검</a> · <a href="corner_report.html">개별 코너 리플레이</a> · '
            '<a href="clock_sweep.svg">유지 시간 그래프</a> · <a href="independent_paired.csv">공통 랩 비교</a> · '
            '<a href="independent_fault_strata.csv">고장 분리 집계</a> · <a href="adoption.csv">채택 기준</a>'))
    verdict="채택 " + (", ".join(r["mode"] for r in checks if r["accepted"]) or "0개")
    scoreboard=table(("모드","정상 계측","<10초","<9초","<8초","<7초","중앙 ms","최단 ms","실패 포함 평균 ms",
                      "인접선","이탈","잘못된 결승","반전 보호 위반"),
        ([s[k] if k!="penalized_ms" else round(s[k],1) for k in
          ("mode","normal","sub10","sub9","sub8","sub7","median_ms","fastest_ms","penalized_ms",
           "adjacent","departures","false_finish","violations")] for s in scores.values()))
    rendered=rendered.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    rendered=re.sub(r"<title>[^<]+</title>","<title>43-TURN 독립 전체 랩 비교</title>",rendered,count=1)
    rendered=re.sub(r"<h1>[^<]+</h1>","<h1>43-TURN 독립 전체 랩 비교</h1>",rendered,count=1)
    rendered=rendered.replace("</nav>",f"<p>{links}</p></nav>",1)
    rendered=rendered.replace("</nav>",f"</nav><section><h2>{escape(verdict)}</h2>"
                              f"<p>후보 동결 후 차량 조건 {len(holdout)}개를 평가했다. 정상 계측 실패는 평균 계산에 32,000ms로 포함했다.</p>"
                              f"<div class=\"table-wrap\">{scoreboard}</div></section>",1)
    dest.write_text(rendered,encoding="utf-8",newline="\n")


def held_out(pool,out):
    path=out/"frozen.json"
    frozen_sha=digest(path)
    frozen=json.loads(path.read_text(encoding="utf-8"))
    holdout=lap_cases("independent")
    development=lap_cases("development")
    assert frozen["base"]==BASE and frozen["gate"]==GATE
    assert len(holdout)>=30 and len(holdout)==GATE["independent_n"]
    assert not {c.vehicle for c in development}&{c.vehicle for c in holdout}
    assert frozen["independent"]==json.loads(json.dumps([asdict(c) for c in holdout]))
    roster=[Policy(r["name"],r["family"],Setup(**r["setup"]),r["use_previous"]) for r in frozen["roster"]]
    assert tuple(roster[:len(BASELINES)])==BASELINES and len({p.name for p in roster})==len(roster)
    paths=["simulator/turn43/steering.h","simulator/controller43_turn_host.c","simulator/turn43/bridge.py",
           "simulator/turn43/lap.py","simulator/turn43/corner.py","simulator/turn43/cases.py",
           "track_model/sensor_mask.png","track_model/race_line_mask.png","track_model/centerline.csv",
           "results/sim36/geometry/upper_only.png"]
    json_out(out/"holdout_provenance.json",dict(base=BASE,frozen_sha256=frozen_sha,
             source_sha256={p:digest(ROOT/p) for p in paths},scorer="existing simulator/experiment.py and simulator/evaluate.py",
             control_tick_ms=1,truth_tick_ms=4,timeout_ms=32000))
    runs=lap_batch(pool,roster,holdout,"independent")
    grouped,scores=save_runs(out,"independent",runs)
    assert all(len(rows)==len(holdout) for rows in grouped.values())
    assert digest(path)==frozen_sha
    write_csv(out/"independent_segments.csv",[s for _,_,_,sectors,_ in runs for s in sectors])
    write_csv(out/"segment_speeds.csv",[s for _,_,speeds,*_ in runs for s in speeds])
    checks=selection(out,roster,grouped,scores,frozen,frozen_sha)
    main_report(pool,out,roster,holdout,runs,scores,checks)
    corner_report(pool,out,roster,frozen)
