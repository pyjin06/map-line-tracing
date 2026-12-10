"""Write linked course traces, state intervals and PWM plots."""

from html import escape

from course_cases import FAULTS, PHASES, U_STAGES
from high_speed_report import annotate_trace, html_table, output_metrics, reversal_events, write_csv
from report import plot


def state_events(mode, case, rows):
    previous = None
    for r in rows:
        state = (r["phase"], r["u_stage"], r["confidence"], r["fault"])
        if state != previous:
            phase, sub, confidence, fault = state
            yield {"case": case, "mode": mode, "ms": r["ms"], "phase": PHASES[phase],
                   "u_stage": U_STAGES[sub], "confidence": confidence, "fault": FAULTS[fault], "ir": r["ir"]}
            previous = state


def label_rows(rows, fixture):
    expanded = [(name, side) for name, start, end, side, _ in fixture.spans for _ in range(start, end)]
    for r, (name, side) in zip(annotate_trace(rows), expanded):
        yield {**r, "segment": name, "expected_side": side, "phase_name": PHASES[r["phase"]],
               "u_stage_name": U_STAGES[r["u_stage"]], "fault_name": FAULTS[r["fault"]]}


def measures(mode, case, rows, fixture, reversals):
    metrics = output_metrics(mode, case, rows, reversals)
    stop = metrics["before_finish_ms"]
    expected = [(end - 1, phase) for _, _, end, _, phase in fixture.spans if phase and end - 1 < stop]
    reached = sum(PHASES[rows[ms]["phase"]] == phase for ms, phase in expected)
    opposite_req = opposite_pwm = wrong_events = 0
    for _, start, end, side, _ in fixture.spans:
        if not side:
            continue
        run_opposite = False
        for row in rows[start:min(end, stop)]:
            wrong = side * (row["req_l"] - row["req_r"]) < 0
            opposite_req += wrong
            wrong_events += wrong and not run_opposite
            opposite_pwm += side * (row["left12"] - row["right12"]) < 0
            run_opposite = wrong
    active = rows[:stop]
    return {**metrics, "checkpoints_hit": reached, "checkpoints_seen": len(expected),
            "phase_misses": len(expected) - reached,
            "fallback_ms": next((r["ms"] for r in active if r["fault"]), None),
            "fallback_count": int(any(r["fault"] for r in active)),
            "fault": FAULTS[active[-1]["fault"]] if active else "OK",
            "wrong_request_runs": wrong_events, "opposite_request_ms": opposite_req,
            "opposite_applied_ms": opposite_pwm, "direction_hint_ms": sum(bool(r["action"] & 1) for r in active),
            "pace_cap_ms": sum(bool(r["action"] & 2) for r in active)}


def phase_plot(path, traces, fixture):
    width, offset, dy = 940, 128, 36
    length = len(fixture.rows)
    colors = ("#68829a", "#3778ab", "#bf6a29", "#427874", "#29765b",
              "#6e54aa", "#ba4167", "#875c39", "#408640", "#b63431")
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1090 410">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="13" fill="#1d334a">',
           '<text x="18" y="28" font-size="18">CoursePhase · input time in ms</text>']
    for idx, (mode, rows) in enumerate(traces):
        y = 60 + idx * dy
        svg.append(f'<text x="10" y="{y+17}">{mode}</text>')
        events = list(state_events(mode, "", rows))
        for event, following in zip(events, events[1:] + [{"ms": length}]):
            phase = PHASES.index(event["phase"])
            x = offset + width * event["ms"] / length
            w = width * (following["ms"] - event["ms"]) / length
            title = f'{event["phase"]} / {event["u_stage"]} @ {event["ms"]} ms'
            svg.append(f'<rect x="{x:.2f}" y="{y}" width="{w:.2f}" height="22" fill="{colors[phase]}">'
                       f'<title>{title}</title></rect>')
        finish = next((r["ms"] for r in rows if r["finish_calls"]), None)
        if finish is not None:
            x = offset + width * finish / length
            svg.append(f'<path d="M{x:.2f},{y-4}v30" stroke="#111827" stroke-width="3"/>')
    for i in range(6):
        ms = i * length // 5
        x = offset + width * ms / length
        svg.append(f'<text x="{x:.2f}" y="290" text-anchor="middle">{ms}</text>')
    for i, phase in enumerate(PHASES):
        x, y = 25 + i % 5 * 212, 324 + i // 5 * 30
        svg.append(f'<rect x="{x}" y="{y}" width="12" height="12" fill="{colors[i]}"/>'
                   f'<text x="{x+17}" y="{y+11}">{phase}</text>')
    svg.append('<text x="25" y="392">Black line: finish call. See state CSV for exact U-stage times.</text></g></svg>')
    path.write_text("\n".join(svg), encoding="utf-8", newline="\n")


def report(output, runs, fixtures):
    graphs = output / "graphs"
    graphs.mkdir(exist_ok=True)
    metrics, transitions, reversals = [], [], []
    sections = []
    for case, fixture in fixtures.items():
        detail = []
        traces = [(mode, cases[case]) for mode, cases in runs.items()]
        for mode, rows in traces:
            folder = output / "traces" / mode
            folder.mkdir(parents=True, exist_ok=True)
            write_csv(folder / f"{case}.csv", label_rows(rows, fixture))
            events = reversal_events(mode, case, rows)
            transitions.extend(state_events(mode, case, rows))
            reversals.extend(events)
            detail.append(measures(mode, case, rows, fixture, events))
        metrics.extend(detail)
        plot(graphs / f"{case}-pwm.svg", case, traces, detail)
        phase_plot(graphs / f"{case}-phase.svg", traces, fixture)
        table = html_table(("모드 / 트레이스", "상태 확인", "범용 복귀 ms", "반대 요청 ms",
                            "반대 적용 ms", "동시 무출력 ms", "결승 ms", "10ms 미충족"),
                           ((f'<a href="traces/{r["mode"]}/{case}.csv">{r["mode"]}</a>',
                             f'{r["checkpoints_hit"]}/{r["checkpoints_seen"]}', r["fallback_ms"],
                             r["opposite_request_ms"], r["opposite_applied_ms"], r["both_zero_ms"],
                             r["finish_ms"] or None, r["unsafe_reversals"]) for r in detail))
        sections.append(f'<section><h2 id="{case}">{escape(case)}</h2>'
                        f'<a href="inputs/{case}.csv">입력 CSV</a>'
                        f'<img src="graphs/{case}-phase.svg" alt="{case} phase graph" loading="lazy">'
                        f'<img src="graphs/{case}-pwm.svg" alt="{case} PWM graph" loading="lazy">{table}</section>')
    write_csv(output / "summary.csv", metrics)
    write_csv(output / "transitions.csv", transitions)
    write_csv(output / "reversals.csv", reversals)
    nav = " · ".join(f'<a href="#{case}">{case}</a>' for case in fixtures)
    html = f"""<!doctype html><html lang="ko"><meta charset="utf-8">
<title>브랜치 30 코스 제어 PC 비교</title>
<style>body{{font:15px system-ui,sans-serif;max-width:1220px;margin:2rem auto;padding:0 1rem}}
img{{display:block;width:100%;height:auto}}table{{border-collapse:collapse;margin:1rem 0 2rem}}
th,td{{padding:.4rem .6rem;border:1px solid #d7dee8}}th{{background:#eff4fa}}</style>
<h1>브랜치 30 코스 제어 PC 비교</h1>
<p>1ms 합성 IR을 같은 순서로 넣었다. 프로필 2에 28 보호를 사용했다.
upper_lookalike에서는 후반까지 관찰하려고 실험용 코스 결승을 선택했다.
반대 조향은 방향이 붙은 입력 구간에서만 PWM 차이의 부호로 집계했다.</p>
<p><a href="summary.csv">요약</a> · <a href="transitions.csv">상태 전이</a> ·
<a href="reversals.csv">방향 전환</a> · <a href="finish.csv">세 결승 방식 비교</a> ·
<a href="settings.csv">모드·속도 검사</a> · <a href="panel.csv">버튼 및 LED</a> ·
<a href="legacy.csv">29번 회귀</a> · <a href="manifest.json">커밋과 파라미터</a></p>
<p>시간은 센서 입력 시간이다. 실제 차량 움직임, 회전 반경, 랩타임은 모델링하지 않았다.</p>
<nav>{nav}</nav>{"".join(sections)}</html>
"""
    (output / "report.html").write_text(html, encoding="utf-8", newline="\n")
