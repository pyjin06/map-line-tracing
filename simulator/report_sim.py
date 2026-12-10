"""Build an offline, dependency-free HTML replay and a static summary chart."""

from html import escape
import json
import os
from pathlib import Path
from urllib.parse import quote

FRAME_FIELDS = ("ms", "x_px", "y_px", "heading_deg", "v_left_m_s", "v_right_m_s", "ir",
                "req_left", "req_right", "pwm_left", "pwm_right", "phase", "u_stage", "action",
                "centerline_error_px", "progress_px", "segment",
                *(f"s{i}_{axis}_px" for i in range(1, 5) for axis in ("x", "y")))


def table(headers, rows):
    def tag(value, element):
        return f"<{element}>{escape('—' if value is None else str(value))}</{element}>"
    return ("<table><thead><tr>" + "".join(tag(k, "th") for k in headers) + "</tr></thead><tbody>" +
            "".join("<tr>" + "".join(tag(value, "td") for value in row) + "</tr>" for row in rows) +
            "</tbody></table>")


def summary_svg(out, aggregate):
    h = 135 + 31 * len(aggregate)
    rows = [f'<svg xmlns="http://www.w3.org/2000/svg" width="920" height="{h}" viewBox="0 0 920 {h}">',
            '<rect width="100%" height="100%" fill="white"/>',
            '<g font-family="sans-serif" fill="#213649" font-size="14">',
            '<text x="20" y="30" font-size="21">Closed-loop controller comparison</text>',
            '<text x="20" y="55">Blue: median ordered progress · Green: valid simulation laps / scenarios</text>']
    for idx, row in enumerate(aggregate):
        y = 75 + idx * 31
        progress, success = row["median_progress_percent"], 100 * row["valid_lap_rate"]
        rows += [f'<text x="20" y="{y+13}">{escape(row["mode"])}</text>',
                 f'<rect x="198" y="{y}" width="620" height="20" fill="#edf2f4"/>',
                 f'<rect x="198" y="{y}" width="{6.2*progress:.2f}" height="9" fill="#2b6cb0"/>',
                 f'<rect x="198" y="{y+11}" width="{6.2*success:.2f}" height="9" fill="#2b835c"/>',
                 f'<text x="830" y="{y+14}">{progress:.1f}%</text>']
    rows += ['<text x="198" y="'+str(h-24)+'">0%</text>',
             '<text x="817" y="'+str(h-24)+'" text-anchor="end">100%</text>', '</g></svg>']
    (out / "comparison.svg").write_text("\n".join(rows), encoding="utf-8", newline="\n")


def build_report(out, track_root, track, episodes, aggregates, summaries):
    summary_svg(out, aggregates)
    asset = Path(os.path.relpath(track_root / "sensor_mask.png", out)).as_posix()
    replay = out / "replay"
    replay.mkdir(exist_ok=True)
    payload = {"size": track.size, "episodes": []}
    for summary, data, speeds, path in episodes:
        key = Path(path).stem
        script = replay / f"{key}.js"
        encoded = json.dumps([[r[field] for field in FRAME_FIELDS] for r in data], separators=(",", ":"))
        script.write_text(f"globalThis.sim31Frames[{json.dumps(key)}]={encoded};\n",
                          encoding="utf-8", newline="\n")
        payload["episodes"].append({"summary": summary, "speed_rows": speeds, "csv": path,
                                    "key": key, "script": f"replay/{script.name}"})
    aggregate = table(
        ("모드", "시나리오", "유효 완주", "정상 계측", "하단 U", "상단 U", "조기 호출",
         "중앙 진행률 %", "완주 최소 / 중앙 / 최대 ms", "10ms 위반"),
        ([r[k] for k in ("mode", "trials", "valid_lap", "timed_success", "lower_u_pass",
                         "upper_u_pass", "early_finish", "median_progress_percent")] +
         [" / ".join(str(r[k]) if r[k] is not None else "—"
                     for k in ("lap_min_ms", "lap_median_ms", "lap_max_ms")), r["reversal_violations"]]
         for r in aggregates),
    )
    outcomes = table(("모드", "조건", "진행 %", "유효 완주", "결승 판정", "첫 실패 구간", "종료 이유"),
                     ([r[k] for k in ("mode", "case", "progress_percent", "valid_lap",
                                      "finish_class", "failure_segment", "end_reason")] for r in summaries))
    traces = " · ".join(f'<a href="{quote(rel)}">{escape(summary["mode"] + " / " + summary["case"])}</a>'
                        for summary, _, _, rel in episodes)
    html = Path(__file__).with_name("viewer.html").read_text(encoding="utf-8")
    fields = {
        "MASK": quote(asset), "SIZE": f"0 0 {track.size[0]} {track.size[1]}",
        "PAYLOAD": json.dumps(payload, separators=(",", ":"), ensure_ascii=True).replace("<", "\\u003c"),
        "AGGREGATE": aggregate, "OUTCOMES": outcomes, "TRACES": traces,
    }
    for key, value in fields.items():
        html = html.replace(f"@@{key}@@", value)
    (out / "report.html").write_text(html, encoding="utf-8", newline="\n")
