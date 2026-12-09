"""Measure signed steering response and inspect all four mock H-bridge outputs."""

import csv
from pathlib import Path

from high_speed_cases import SWEEPS, cues_for
from report import plot, summarize

REVERSAL_OFF_MS = 10
PWM_PAIRS = (("left12", "req_l"), ("left34", "req_l"), ("right12", "req_r"), ("right34", "req_r"))
TIMELINES = ("deviation", "corner", "sharp", "s_bend", "adjacent", "lost", "rapid_inner",
             "center_then_opposite", "s_series", "direct_pwm")


def reversal_events(mode, case, rows):
    events = []
    for channel, request_key in PWM_PAIRS:
        previous = None
        for row in rows:
            applied = row[channel]
            if applied == 0:
                continue
            if previous is not None:
                zero_ms = row["ms"] - previous["ms"] - 1
                reversing = previous[channel] * applied < 0
                if reversing or zero_ms:
                    events.append({
                        "mode": mode, "case": case, "channel": channel, "ms": row["ms"],
                        "event": "reverse" if reversing else "resume_same",
                        "previous_ms": previous["ms"], "previous_pwm": previous[channel],
                        "applied_pwm": applied, "requested_pwm": row[request_key],
                        "zero_ms": zero_ms, "violation": int(reversing and zero_ms < REVERSAL_OFF_MS),
                    })
            previous = row
    return sorted(events, key=lambda event: (event["ms"], event["channel"]))


def annotate_trace(rows):
    for row in rows:
        yield {
            **row,
            **{f"gap_{pair}": row[request] - row[pair] for pair, request in PWM_PAIRS},
            "req_right_minus_left": row["req_r"] - row["req_l"],
            "applied_right_minus_left_12": row["right12"] - row["left12"],
            "applied_right_minus_left_34": row["right34"] - row["left34"],
        }


def first_delay(values, predicate):
    return next((ms for ms, value in enumerate(values) if predicate(value)), None)


def response_metrics(mode, case, rows, cue):
    window = rows[cue.start:cue.start + cue.duration]
    inner, outer = ("left", "right") if cue.side == "L" else ("right", "left")
    req_in, req_out = f"req_{inner[0]}", f"req_{outer[0]}"
    app_in, app_out = f"{inner}12", f"{outer}12"
    requested_diff = [r[req_out] - r[req_in] for r in window]
    applied_diff = [r[app_out] - r[app_in] for r in window]
    return {
        "mode": mode, "case": case, "side": cue.side, "kind": cue.kind, "ir": cue.raw,
        "start_ms": cue.start, "duration_ms": cue.duration,
        "req_response_delay_ms": first_delay(requested_diff, lambda pwm: pwm > 0),
        "applied_response_delay_ms": first_delay(applied_diff, lambda pwm: pwm > 0),
        "req_reverse_delay_ms": first_delay([r[req_in] for r in window], lambda pwm: pwm < 0),
        "applied_reverse_delay_ms": first_delay([r[app_in] for r in window], lambda pwm: pwm < 0),
        "req_delta_onset": requested_diff[0], "applied_delta_onset": applied_diff[0],
        "req_delta_peak": max(requested_diff), "applied_delta_peak": max(applied_diff),
        "req_delta_mean": round(sum(requested_diff) / len(window), 1),
        "applied_delta_mean": round(sum(applied_diff) / len(window), 1),
        "req_delta_abs_mean": round(sum(map(abs, requested_diff)) / len(window), 1),
        "applied_delta_abs_mean": round(sum(map(abs, applied_diff)) / len(window), 1),
        "opposite_delta_ms": sum(pwm < 0 for pwm in applied_diff),
        "inner_zero_ms": sum(r[app_in] == 0 for r in window),
        "mean_abs_delta_gap": round(sum(abs(a - b) for a, b in zip(requested_diff, applied_diff)) /
                                    len(window), 1),
        "mean_signed_delta_gap": round((sum(requested_diff) - sum(applied_diff)) / len(window), 1),
    }


def output_metrics(mode, case, rows, events):
    gaps = [row[request] - row[pair] for row in rows for pair, request in PWM_PAIRS]
    req_delta = [row["req_r"] - row["req_l"] for row in rows]
    app_delta = [row["right12"] - row["left12"] for row in rows]
    return {
        **summarize(mode, case, rows),
        "peak_req_delta": max(map(abs, req_delta)),
        "peak_applied_delta": max(map(abs, app_delta)),
        "req_right_minus_left_mean": round(sum(req_delta) / len(rows), 1),
        "applied_right_minus_left_mean": round(sum(app_delta) / len(rows), 1),
        "req_right_minus_left_abs_mean": round(sum(map(abs, req_delta)) / len(rows), 1),
        "applied_right_minus_left_abs_mean": round(sum(map(abs, app_delta)) / len(rows), 1),
        "mean_signed_pwm_gap": round(sum(gaps) / len(gaps), 1),
        "mean_abs_pwm_gap": round(sum(map(abs, gaps)) / len(gaps), 1),
        "same_direction_resumes": sum(event["event"] == "resume_same" for event in events),
        "min_reversal_zero_ms": min((event["zero_ms"] for event in events if event["event"] == "reverse"),
                                    default=None),
        "unsafe_reversals": sum(event["violation"] for event in events),
    }


def write_csv(path, rows):
    rows = list(rows)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def sweep_plot(path, modes, sweep_results):
    colors = {None: "#ebedf0", 10: "#2178ac", 12: "#288867", 14: "#ad732d", 16: "#8b528d"}
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1100 455">',
        '<style>text{font:13px sans-serif;fill:#162739}.title{font:bold 19px sans-serif}</style>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<text x="18" y="26" class="title">First applied reverse by pulse duration</text>',
        '<text x="18" y="48">Each cell is one pulse length. Color shows delay from sensor onset.</text>',
    ]
    for index, (delay, color) in enumerate(colors.items()):
        x = 18 + 113 * index
        label = f"{delay} ms" if delay is not None else "no reverse"
        svg.append(f'<rect x="{x}" y="59" width="13" height="13" fill="{color}"/>')
        svg.append(f'<text x="{x + 18}" y="70">{label}</text>')
    for index, case in enumerate(SWEEPS):
        x, y = 55 + (index % 2) * 540, 108 + (index // 2) * 170
        svg.append(f'<text x="{x}" y="{y - 10}">{case.removeprefix("sweep_").replace("_", " ")}</text>')
        for i, mode in enumerate(modes):
            sy = y + i * 19
            svg.append(f'<text x="{x - 8}" y="{sy + 13}" text-anchor="end">{mode}</text>')
            for duration in range(1, 51):
                delay = sweep_results[mode, case, duration]["applied_reverse_delay_ms"]
                sx = x + (duration - 1) * 9
                color = colors.get(delay, "#1f2937")
                label = f"{mode} · pulse {duration} ms · applied reverse: "
                label += f"{delay} ms" if delay is not None else "none during pulse"
                svg.append(f'<rect x="{sx}" y="{sy}" width="8.5" height="17" fill="{color}">'
                           f'<title>{label}</title></rect>')
        for duration in (1, 10, 20, 30, 40, 50):
            sx = x + (duration - 1) * 9
            svg.append(f'<text x="{sx + 4}" y="{y + 130}" text-anchor="middle">{duration}</text>')
        svg.append(f'<text x="{x + 170}" y="{y + 148}">Input pulse duration (ms)</text>')
    svg.append("</svg>")
    path.write_text("\n".join(svg), encoding="utf-8")


def html_table(headers, rows):
    heading = "".join(f"<th>{value}</th>" for value in headers)
    cells = "".join("<tr>" + "".join(f"<td>{'—' if value is None else value}</td>" for value in row)
                    + "</tr>" for row in rows)
    return f"<table><thead><tr>{heading}</tr></thead><tbody>{cells}</tbody></table>"


def generate_report(output: Path, runs, steering, direct, finish, audits, *, settings_verified=False):
    graphs = output / "graphs"
    graphs.mkdir(exist_ok=True)
    cues = {name: cues_for(inputs) for name, inputs in steering.items()}
    responses = [response_metrics(mode, name, data[name], cue)
                 for mode, data in runs.items() for name, intervals in cues.items() for cue in intervals]
    sweeps = {(row["mode"], row["case"], row["duration_ms"]): row
              for row in responses if row["case"] in SWEEPS}
    sweep_plot(graphs / "sweep.svg", runs, sweeps)
    write_csv(output / "response.csv", responses)
    write_csv(output / "reversals.csv", (e for events in audits.values() for e in events))

    opposite_ms = {}
    for row in responses:
        pair = row["mode"], row["case"]
        opposite_ms[pair] = opposite_ms.get(pair, 0) + row["opposite_delta_ms"]
    summary = [{**output_metrics(mode, name, data[name], audits[mode, name]),
                "opposite_delta_ms": opposite_ms.get((mode, name))}
               for mode, data in runs.items() for name in (*steering, *direct)]
    write_csv(output / "summary.csv", summary)

    finish_rows = []
    for name in finish:
        for mode, data in runs.items():
            rows = data[name]
            first_call = next((r["ms"] for r in rows if r["finish_calls"]), None)
            finish_rows.append({"case": name, "mode": mode, "finish_ms": first_call,
                                "finish_calls": rows[-1]["finish_calls"]})
    write_csv(output / "finish.csv", finish_rows)

    key_rows = []
    for mode in runs:
        inner = sweeps[mode, "sweep_inner_left", 20]
        outer = sweeps[mode, "sweep_outer_left", 20]
        single = sweeps[mode, "sweep_inner_left", 1]
        min_width = next((d for d in range(1, 51) if
                          sweeps[mode, "sweep_inner_left", d]["applied_reverse_delay_ms"] is not None), None)
        sensor_violations = sum(e["violation"] for name in steering for e in audits[mode, name])
        direct_violations = sum(e["violation"] for name in direct for e in audits[mode, name])
        key_rows.append((mode, single["req_delta_onset"], single["applied_delta_onset"], min_width,
                         inner["applied_response_delay_ms"], inner["req_reverse_delay_ms"],
                         inner["applied_reverse_delay_ms"], outer["req_reverse_delay_ms"],
                         outer["applied_reverse_delay_ms"], sensor_violations, direct_violations))
    key_table = html_table(("후보", "1ms 안쪽 Δ 요청", "1ms 안쪽 Δ 적용", "안쪽 역회전 최소 편차 길이 (ms)",
                            "20ms 안쪽 첫 Δ 적용 (ms)", "20ms 안쪽 역회전 요청 (ms)",
                            "20ms 안쪽 역회전 적용 (ms)", "20ms 바깥 역회전 요청 (ms)",
                            "20ms 바깥 역회전 적용 (ms)", "안전 위반 (센서)", "안전 위반 (직접 PWM)"), key_rows)

    trace_sections = []
    for name in TIMELINES:
        start_ms = 192 if name not in direct else 0
        trace_rows = [(mode, data[name][start_ms:]) for mode, data in runs.items()]
        case_summary = [row for row in summary if row["case"] == name]
        plot(graphs / f"{name}.svg", name, trace_rows, case_summary,
             direct=name in direct, start_ms=start_ms)
        table_rows = [
            (f'<a href="traces/{row["mode"]}/{name}.csv">{row["mode"]}</a>',
             row["left_zero_ms"], row["right_zero_ms"], row["both_zero_ms"],
             row["peak_req_delta"], row["peak_applied_delta"], row["opposite_delta_ms"],
             row["mean_abs_pwm_gap"],
             row["unsafe_reversals"]) for row in case_summary
        ]
        table = html_table(("후보 / CSV", "왼쪽 무출력 ms", "오른쪽 무출력 ms", "동시 무출력 ms",
                            "최대 |요청 Δ|", "최대 |적용 Δ|", "반대 조향 ms", "PWM 차이 평균",
                            "10ms 미충족"), table_rows)
        trace_sections.append(f'<section><h2 id="{name}">{name}</h2>'
                              f'<img loading="lazy" src="graphs/{name}.svg" alt="{name} PWM">'
                              f'{table}</section>')
    finish_table = html_table(("입력", "후보", "최초 호출 ms", "호출 횟수"),
                              ((r["case"], r["mode"], r["finish_ms"], r["finish_calls"]) for r in finish_rows))
    links = " · ".join(f'<a href="#{name}">{name}</a>' for name in TIMELINES)
    settings_links = (
        '<p><a href="settings.csv">통합 펌웨어 72개 설정 검증</a> · '
        '<a href="panel_trace.csv">버튼과 LED 검증 트레이스</a> · '
        '<a href="finish_variants.csv">22 판정과 28 보호 비교</a></p>'
        if settings_verified else ""
    )
    html = f"""<!doctype html><html lang="ko"><meta charset="utf-8">
<title>22번 보라 고속 조향 PC 비교</title>
<style>body{{font:15px system-ui,sans-serif;max-width:1240px;margin:2rem auto;padding:0 1rem}}
img{{display:block;width:100%;height:auto}}table{{border-collapse:collapse;margin:1rem 0 2rem}}
th,td{{padding:.4rem .6rem;border:1px solid #d7dee8}}th{{background:#eff4fa}}nav{{margin:1rem 0}}</style>
<h1>22번 보라 고속 조향 PC 비교</h1>
<p>A는 기준, B는 반전 보호다. C는 안쪽 센서만 감속하고, D2/D4/D6은 최초 감속 뒤 각각
2/4/6ms 동안 지속된 편차에 역회전을 요청한다. B+가 붙은 후보는 B의 반전 보호를 사용한다.
모두 동일한 1ms 간격 입력으로 실행했다.</p>
<p>Δ는 바깥쪽 PWM − 안쪽 PWM이다. 첫 Δ 적용에는 안쪽 채널의 무출력도 포함된다.
역회전은 안쪽 적용값이 음수가 된 시점으로 따로 집계한다. —는 편차가 유지된 구간 안에서
발생하지 않았음을 뜻한다. 안전 위반은 네 모터 채널 쌍을 각각 센다.
방향 전환 CSV의 resume_same은 기존 방향으로 돌아온 경우이고, reverse는 실제 반대 방향이다.</p>
<p><a href="summary.csv">시나리오 요약</a> · <a href="response.csv">편차별 반응 CSV</a> ·
<a href="reversals.csv">방향 전환 판정 CSV</a> · <a href="finish.csv">결승 CSV</a> ·
<a href="manifest.json">커밋 및 설정</a></p>
{settings_links}
{key_table}
<img src="graphs/sweep.svg" alt="1~50ms 편차 길이별 실제 역회전 적용 지연">
<nav>{links} · <a href="#finish">독립 결승 검증</a></nav>
{"".join(trace_sections)}
<section><h2 id="finish">독립 결승 검증</h2>
<p>동일한 22번 결승 로직을 실행했다. 결승 입력에서 나온 수치는 위의 조향 비교에 포함하지 않았다.</p>
{finish_table}</section>
<p>PWM은 모의 타이머 레지스터 값이다. 그래프의 시간은 입력 시퀀스의 시간이므로
실제 차의 이동, 회전각, 완주 시간을 예측하지 않는다.</p>
</html>
"""
    (output / "report.html").write_text(html, encoding="utf-8")
