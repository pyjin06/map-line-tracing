"""Add branch-32 evidence to the common standalone playback viewer."""

import argparse
from pathlib import Path


def extend(out):
    target = out / "report.html"
    html = target.read_text(encoding="utf-8")
    html = html.replace("31번 폐쇄 루프 주행 비교", "32번 조향 탐색 · 독립 검증")
    if 'id="study32"' not in html:
        block = """<section id="study32">
<h2>탐색과 독립 검증</h2>
<p>후보는 탐색 결과로 먼저 고정했다. 아래 리플레이와 표는 그 뒤의 복합 조건이다.</p>
<p><a href="frozen_selection.json">고정 후보와 파라미터</a> ·
<a href="search_runs.csv">전체 탐색</a> · <a href="training_scores.csv">탐색 집계</a> ·
<a href="holdout_scores.csv">독립 검증 집계</a> ·
<a href="corner_diagnostics.csv">코너 오인식·누락</a> ·
<a href="horizon.csv">18초와 32초</a> · <a href="pareto.csv">Pareto CSV</a></p>
<img class="chart" src="pareto.svg" alt="독립 검증 유효 계측률과 랩타임 Pareto 비교">
</section>"""
        html = html.replace('<section id="replay">', block + '\n<section id="replay">')
    target.write_text(html, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    extend(parser.parse_args().output)
