"""Write CSV summaries and standalone SVG plots without runtime dependencies."""

import csv
from html import escape


def reversals(values):
    signs = [1 if value > 0 else -1 for value in values if value]
    return sum(a != b for a, b in zip(signs, signs[1:]))


def zero_spans(zero_flags):
    spans = []
    start = None
    for ms, zero in enumerate([*zero_flags, False]):
        if zero and start is None:
            start = ms
        elif not zero and start is not None:
            spans.append((start, ms))
            start = None
    return spans


def summarize(label, name, rows):
    finish = next((row["ms"] for row in rows if row["finish_calls"]), None)
    active = rows if finish is None else rows[:finish]
    metrics = {
        "case": name, "mode": label, "samples_ms": len(rows),
        "before_finish_ms": len(active), "finish": int(finish is not None),
        "finish_ms": "" if finish is None else finish, "finish_calls": rows[-1]["finish_calls"],
    }
    for side, channels in (("left", ("req_l", "left12", "left34")),
                           ("right", ("req_r", "right12", "right34"))):
        request, first, second = channels
        metrics[f"{side}_req_reversals"] = reversals([r[request] for r in active])
        for pair in (first, second):
            metrics[f"{pair}_reversals"] = reversals([r[pair] for r in active])
            metrics[f"{pair}_inhibited_ms"] = sum(r[request] != 0 and r[pair] == 0 for r in active)
    for side, pairs in (("left", ("left12", "left34")), ("right", ("right12", "right34")),
                        ("both", ("left12", "left34", "right12", "right34"))):
        spans = zero_spans(all(r[pair] == 0 for pair in pairs) for r in active)
        metrics[f"{side}_zero_ms"] = sum(end - start for start, end in spans)
        metrics[f"{side}_max_zero_ms"] = max((end - start for start, end in spans), default=0)
        metrics[f"{side}_zero_spans"] = " ".join(f"[{start},{end})" for start, end in spans)
    return metrics


def step_path(values, start_x, width, y_of):
    path = [f"M{start_x},{y_of(values[0]):.2f}"]
    for i, (old, new) in enumerate(zip(values, values[1:]), 1):
        if old != new:
            path.append(f"H{start_x + width * i / len(values):.3f}V{y_of(new):.2f}")
    path.append(f"H{start_x + width}")
    return "".join(path)


def plot(path, name, traces, metrics, *, direct=False, start_ms=0):
    left, right, width = 124, 690, 500
    count = len(traces[0][1])
    height = 134 + 76 * len(traces)
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1220 {height}">',
        '<style>text{font:13px sans-serif;fill:#142437}.title{font:bold 19px sans-serif}'
        '.grid{stroke:#d7dee8}.series{fill:none;stroke-width:2}.req{stroke:#5a5a5a;stroke-dasharray:5 4}'
        '.pwm{stroke:#1767ac}.rear{stroke:#129387;stroke-dasharray:2 3}'
        '.finish{stroke:#c53b3b;stroke-width:2}.ir{stroke:#6655ab}</style>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<text x="18" y="24" class="title">' + escape(name) + '</text>',
        '<text x="18" y="46">Dashed gray: requested PWM | Blue: applied PWM (channels 1/2) '
        '| Green: applied PWM (channels 3/4, when different) | Red: finish call</text>',
        '<text x="124" y="67">Left PWM</text><text x="690" y="67">Right PWM</text>',
        '<text x="18" y="91">IR mask 0–15</text>',
    ]
    if not direct and name != "direct_pwm":
        for x in (left, right):
            ir_path = step_path([r["ir"] for r in traces[0][1]], x, width, lambda v: 104 - v * 1.8)
            svg.append(f'<path class="series ir" d="{ir_path}"/>')
    for index, ((label, rows), metric) in enumerate(zip(traces, metrics)):
        mid = 142 + index * 76
        finish = metric["finish_ms"]
        svg.append(f'<text x="18" y="{mid - 7}">{escape(label)}</text>')
        svg.append(f'<text x="18" y="{mid + 11}">' +
                   (f'finish {finish} ms' if finish != "" else 'no finish') + '</text>')
        for x, request, front, rear in ((left, "req_l", "left12", "left34"),
                                       (right, "req_r", "right12", "right34")):
            def y_of(value):
                return mid - value * 27 / 399
            for value in (-399, 0, 399):
                y = y_of(value)
                svg.append(f'<path class="grid" d="M{x},{y}h{width}"/>')
                svg.append(f'<text x="{x + width + 4}" y="{y + 4}">{value}</text>')
            values = [row[front] for row in rows]
            rear_values = [row[rear] for row in rows]
            for cls, series in (("pwm", values), ("req", [row[request] for row in rows]),
                                ("rear", rear_values if rear_values != values else None)):
                if series is not None:
                    data = step_path(series, x, width, y_of)
                    svg.append(f'<path class="series {cls}" d="{data}"/>')
            if finish != "":
                fx = x + width * (finish - start_ms) / count
                svg.append(f'<path class="finish" d="M{fx:.2f},{mid - 29}v58"/>')
    for x in (left, right):
        for tick in range(6):
            ms = count * tick // 5
            position = x + width * ms / count
            svg.append(f'<text x="{position:.2f}" y="{height - 14}" '
                       f'text-anchor="middle">{ms + start_ms} ms</text>')
    svg.append("</svg>")
    path.write_text("\n".join(svg), encoding="utf-8")


def generate_report(output, runs):
    graphs = output / "graphs"
    graphs.mkdir(exist_ok=True)
    metrics = []
    sections = []
    for name in next(iter(runs.values())):
        traces = [(label, data[name]) for label, data in runs.items()]
        summary = [summarize(label, name, rows) for label, rows in traces]
        metrics.extend(summary)
        plot(graphs / f"{name}.svg", name, traces, summary)
        section = [f'<section><h2 id="{name}">{name}</h2>',
                   f'<img loading="lazy" src="graphs/{name}.svg" alt="{name} PWM comparison">',
                   '<table><thead><tr><th>Mode / trace CSV</th><th>Finish at (ms)</th>'
                   '<th>Zero ms (L/R/both)</th><th>Longest zero ms (L/R/both)</th>'
                   '<th>Requested reversals (L/R)</th><th>Applied 1/2 reversals (L/R)</th>'
                   '</tr></thead><tbody>']
        for row in summary:
            label = row["mode"]
            zeros = " / ".join(str(row[f"{side}_zero_ms"]) for side in ("left", "right", "both"))
            longest = " / ".join(str(row[f"{side}_max_zero_ms"]) for side in ("left", "right", "both"))
            finish = row["finish_ms"] if row["finish"] else "—"
            section.append(
                f'<tr><td><a href="traces/{label}/{name}.csv">{label}</a></td><td>{finish}</td>'
                f'<td>{zeros}</td><td>{longest}</td>'
                f'<td>{row["left_req_reversals"]} / {row["right_req_reversals"]}</td>'
                f'<td>{row["left12_reversals"]} / {row["right12_reversals"]}</td></tr>'
            )
        section.append("</tbody></table></section>")
        sections.extend(section)
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    links = " · ".join(f'<a href="#{name}">{name}</a>' for name in next(iter(runs.values())))
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">
<title>Line tracing control replay</title>
<style>body{{font:15px system-ui,sans-serif;max-width:1240px;margin:2rem auto;padding:0 1rem}}
img{{display:block;width:100%;height:auto}}table{{border-collapse:collapse;margin-bottom:2rem}}
th,td{{padding:.4rem .7rem;border:1px solid #d7dee8}}th{{background:#eff4fa}}</style>
<h1>Line tracing control replay</h1>
<p>Scripted inputs at 1 ms intervals. Plots show firmware decisions and mock PWM registers.
These values do not predict vehicle motion or lap times. Metrics exclude finish and subsequent ticks.</p>
<p><a href="summary.csv">Summary CSV</a> · <a href="manifest.json">Branch commits and modes</a></p>
<nav>{links}</nav>
{"".join(sections)}
</html>
"""
    (output / "report.html").write_text(html, encoding="utf-8")
