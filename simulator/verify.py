"""Verify C replay parity, the optics/plant boundary, and the independent lap judge."""

import argparse
import csv
from html.parser import HTMLParser
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
from urllib.parse import unquote, urlsplit

from controller import ROOT, Controller, build_libraries
from evaluate import Evaluation, ReversalAudit
from experiment import NOMINAL, run_trial
from track import Track
from vehicle import Vehicle


def parity(libs, mode, relative):
    with (ROOT / relative).open(newline="", encoding="utf-8") as f, Controller(libs, mode) as controller:
        for r in csv.DictReader(f):
            sample = controller.step(int(r["ms"]), int(r["ir"]))
            actual = (sample.req_left, sample.req_right, sample.left12, sample.left34,
                      sample.right12, sample.right34, sample.finish)
            expected = tuple(int(r[key]) for key in ("req_l", "req_r", "left12", "left34",
                                                       "right12", "right34", "finish_calls"))
            assert actual == expected, (mode, r["ms"], actual, expected)
            if "phase_name" in r:
                assert (sample.phase, sample.u_stage, sample.action) == tuple(
                    int(r[k]) for k in ("phase", "u_stage", "action"))


def verify_lap_judge(track):
    ev = Evaluation(track)
    line = track.line
    for i in range(len(line.s)):
        xy = float(line.x[i]), float(line.y[i])
        theta = math.atan2(line.dy[i], line.dx[i])
        ev.observe(i * 2, xy, (), theta, 1)
    ev.observe(len(line.s) * 2, (track.start.x, track.start.y), (), track.start.heading_rad, 1, True)
    assert ev.valid_lap and ev.call_class == "on_finish", (ev.lap_at, ev.progress, ev.first_departure)

    # Identical finish pixels are not proof that a lap occurred.
    early = Evaluation(track)
    early.observe(0, (track.start.x, track.start.y), (), track.start.heading_rad, 1, True)
    assert early.call_class == "early" and not early.valid_lap
    # Jump directly onto the neighboring, distant segment, then back across
    # the stripe. Circular nearest-point matching alone would accept this.
    i = int(len(line.s) * .68)
    near_other_line = float(line.x[i]), float(line.y[i])
    for ms in range(5, 85, 5):
        early.observe(ms, near_other_line, (), track.start.heading_rad, 1)
    assert early.first_wrong and early.checkpoints == 0
    early.observe(90, (track.start.x, track.start.y), (), track.start.heading_rad, 1)
    assert early.lap_at is None


def verify_plant(track):
    straight = Vehicle(NOMINAL, track.start)
    ir, reference, probes = straight.infrared(track.sensor, 0)
    assert ir == 15 and track.finish.hit(*reference)
    assert not track.sensor.hit(-100, 0)
    assert probes[0][0] > probes[-1][0], "X2 must be on the left when starting down"
    for _ in range(50):
        straight.step(399, 399)
    assert straight.y > track.start.y - straight.fore and abs(straight.h - math.pi / 2) < 1e-10
    turning = Vehicle(NOMINAL, track.start)
    for _ in range(50):
        turning.step(399, -399)
    assert turning.h > track.start.heading_rad and turning.vl > 0 > turning.vr
    turning.step(0, 0)
    assert turning.vl > 0 and turning.vr < 0, "PWM zero must coast, not zero the velocity"
    assert NOMINAL.m_per_px(track.start) == .024 / track.start.tape_px
    audit = ReversalAudit()
    audit.remember(0, (399,) * 4)
    audit.remember(1, (0,) * 4)
    audit.remember(2, (399,) * 4)
    audit.remember(3, (-399,) * 4)
    assert audit.violations == 4 and audit.minimum == 0


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.paths = []
        self.anchors = set()

    def handle_starttag(self, tag, attributes):
        for key, value in attributes:
            if key == "id":
                self.anchors.add(value)
            elif (tag, key) in (("img", "src"), ("image", "href"), ("a", "href")):
                self.paths.append(value)


def verify_report(directory):
    html = (directory / "report.html").read_text(encoding="utf-8")
    parser = Links()
    parser.feed(html)
    for path in parser.paths:
        url = urlsplit(path)
        assert not url.netloc and not url.scheme and not url.path.startswith(("/", "\\")), path
        if url.path:
            assert (directory / unquote(url.path)).is_file(), path
        else:
            assert url.fragment in parser.anchors, path
    data = json.loads(re.search(r'<script id="data" type="application/json">(.*?)</script>', html, re.S)[1])
    for episode in data["episodes"]:
        assert (directory / episode["csv"]).is_file()
        script = (directory / episode["script"]).read_text(encoding="utf-8")
        prefix = f"globalThis.sim31Frames[{json.dumps(episode['key'])}]="
        assert script.startswith(prefix) and script.endswith(";\n"), episode["script"]
        points = json.loads(script[len(prefix):-2])
        assert len(points) > 1 and all(len(row) == 25 for row in points)
        assert all(a[0] < b[0] for a, b in zip(points, points[1:]))
    node = shutil.which("node")
    if node:
        js = re.search(r"<script>\s*(.*?)</script>", html, re.S)[1]
        subprocess.run([node, "--check", "-"], input=js, text=True, check=True)
    print(f"{len(parser.paths)} relative report links, {len(data['episodes'])} playback traces"
          + (", JavaScript syntax checked" if node else ""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, help="only verify a generated report")
    args = parser.parse_args()
    if args.report:
        verify_report(args.report)
        return
    libs = build_libraries(ROOT / "tests/out/sim31/verify")
    for mode, path in (
        ("22-purple", "results/monday/combined/traces/A/s_bend.csv"),
        ("29-B", "results/monday/integrated/traces/B/finish.csv"),
        ("29-BD2", "results/monday/integrated/traces/B+D2/sweep_inner_left.csv"),
        ("30-upper-u-guard", "results/course/traces/UPPER-U/normal.csv"),
    ):
        parity(libs, mode, path)
    with Controller(libs, "05-map") as ctrl:
        assert ctrl.step(0, 6).left12 == 290
    with Controller(libs, "22-purple") as ctrl:
        assert ctrl.step(0, 6).req_left == 399
        assert ctrl.step(0, 4).req_left == -399, "raw-change path must run within the same tick"
    track = Track(ROOT / "track_model")
    verify_plant(track)
    verify_lap_judge(track)
    first = run_trial(libs, "29-BC", "nominal", NOMINAL, track)[0]
    second = run_trial(libs, "29-BC", "nominal", NOMINAL, track, trace_ms=12)[0]
    assert first == second, "trace recording or C process state changed outcome"
    print("C replay parity, same-tick IR change, vehicle, ordered lap, false-finish/shortcut and reset checks passed")


if __name__ == "__main__":
    main()
