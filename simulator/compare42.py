"""Branch 42 experiments on the frozen branch 41 evaluator and vehicle."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import os
from pathlib import Path
from statistics import median
import subprocess

from analyze42 import archive_analysis
from calibration36.geometry import Optics, read
from compare41 import paired, score
from controller import COMMITS, ROOT, TESTS, compiler, extract
from controller35 import build35
from controller41 import BASE41, build41
from experiment import run_trial
from experiment35 import optics35
from handoff41 import json_out, read_csv
from map_speed41 import Profile41
from simulate import write_csv
from study41 import datasets
from track import Track
from trial42 import Design, Trial42

OUT = ROOT / "results/sim42"
WORK = ROOT / "tests/out/sim42"
BASE = "2f935f72039115a69dad670d268b1f09231440f7"
ORACLE = Design("Oracle40-fast", "A", "full")
BASELINES = tuple(Design(name) for name in ("U-TURN", "ENC-L", "BC300", "ADAPTIVE", "FORWARD_PD-22"))
ABLATIONS = (ORACLE, *(Design("A-" + x, "A", x) for x in
                       ("no-preview", "weak-preview", "no-yaw-feedback", "no-speed-feedback", "archived-cap", "tiered")))


def build22(output):
    output.mkdir(parents=True, exist_ok=True)
    extract(COMMITS["22"], output, "FIELD_FORWARD_PD")
    tool, env = compiler()
    adapter = Path(__file__).with_name("controller_host.c")
    target = output / ("controller.dll" if os.name == "nt" else "controller.so")
    if Path(tool).stem.lower() == "cl":
        command = [tool, "/nologo", "/LD", "/O2", "/std:c11", "/utf-8", f"/I{output}", f"/I{TESTS}", str(adapter), f"/Fe:{target}"]
    else:
        command = [tool, "-shared", "-fPIC", "-O2", "-std=gnu11", f"-I{output}", f"-I{TESTS}", str(adapter), "-o", str(target)]
    subprocess.run(command, cwd=output, env=env, check=True)
    return {"22-pd": target}


def initialize(libraries):
    global LIBS, TRACK, PROFILE, NARROW
    LIBS = libraries
    TRACK = Track(ROOT / "track_model")
    PROFILE = Profile41(TRACK)
    NARROW = Optics(read(ROOT / "results/sim36/geometry/upper_only.png", TRACK.size))


def one(job):
    design, case, (vehicle, wheels, shape), dataset, detail = job
    trial = Trial42(design, wheels, case, PROFILE, TRACK, LIBS)
    sensor = {"original": TRACK.sensor, "upper25": NARROW}.get(shape)
    if sensor is None:
        sensor = optics35(TRACK, vehicle)
    with trial.resources:
        result, trace, _ = run_trial(LIBS, design.name, case, vehicle, TRACK, candidate=design.candidate, encoder=trial,
                                     trace_ms=16 if detail else None, optics_mask=sensor, observe_pose=trial.motion_sample)
    row = dict(dataset=dataset, family=design.family, geometry=shape, error="exact", **result,
               **trial.metrics(result["end_ms"]), **trial.metrics42())
    if row["reversal_violations"]:
        raise RuntimeError(f"Reversal audit failed for {design.name} {case}")
    return row, trace, trial.sector_rows(dataset)


def batch(pool, modes, cases, label, detail=False):
    jobs = [(m, c, params, label, detail) for m in modes for c, params in cases.items()]
    print(f"{label}: {len(jobs)} trials", flush=True)
    output = []
    for i, run in enumerate(pool.map(one, jobs, chunksize=1), 1):
        output.append(run)
        if i % 40 == 0 or i == len(jobs):
            print(f"{label}: {i}/{len(jobs)}", flush=True)
    return output


def group(runs):
    groups = defaultdict(list)
    for row, _, _ in runs:
        groups[row["mode"]].append(row)
    return groups


def score42(rows):
    base = score(rows)
    fields = ("corner_center_turn_ms", "negative_applied_ms", "negative_requested_ms", "ir_zero_ms",
              "applied_sign_flips_within55ms", "request_differential_total_variation",
              "encoder_assist_ms42", "encoder_fallback_ms42", "first_left_px42", "first_left_m_s42")
    for key in fields:
        values = [r[key] for r in rows if r[key] is not None]
        base[f"median_{key}"] = median(values) if values else None
    base["center_with_turn_pct"] = round(100 * sum(r["corner_center_turn_ms"] for r in rows) /
                                        max(1., sum(r["corner_center_ms"] for r in rows)), 3)
    return base


def save(out, name, rows, reference="U-TURN"):
    groups = group(rows)
    scores = {k: score42(v) for k, v in groups.items()}
    base = scores[reference]
    write_csv(out / f"{name}.csv", [r for r, _, _ in rows])
    write_csv(out / f"{name}_scores.csv", list(scores.values()))
    write_csv(out / f"{name}_segments.csv", [s for _, _, segments in rows for s in segments])
    write_csv(out / f"{name}_paired.csv", [paired(v, groups[reference], base, scores[k]) for k, v in groups.items()])
    return groups, scores


def run_ablation(out, jobs, libraries):
    _, archived_41 = datasets()
    with ProcessPoolExecutor(max_workers=jobs, initializer=initialize, initargs=(libraries,)) as pool:
        runs = batch(pool, (BASELINES[0], *ABLATIONS), archived_41, "ablation_archive41")
    groups, _ = save(out, "ablation", runs, ORACLE.name)
    old = {(r["mode"], r["case"]): r for r in read_csv(ROOT / "results/sim41/independent.csv")}
    regression = []
    for mode in (BASELINES[0], ORACLE):
        for row in groups[mode.name]:
            before = old[mode.name, row["case"]]
            for name in ("finish_ms", "lap_ms", "reversal_count", "reversal_violations", "first_wrong_ms", "first_departure_ms", "end_ms"):
                expected = float(before[name]) if before[name] else None
                if row[name] != expected:
                    raise AssertionError((mode, row["case"], name, row[name], expected))
            regression.append(dict(mode=mode.name, case=row["case"], fields_equal=7))
    write_csv(out / "archive_closed_loop_parity.csv", regression)
    json_out(out / "archive_analysis.json", dict(base=BASE, **archive_analysis(out), closed_loop_parity=len(regression),
              caveat="No speed feedback removes only the longitudinal gain; speed still enters lookahead, steering dynamics and slip compensation."))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=9)
    parser.add_argument("--stage", choices=("ablation", "live", "fault-audit"), required=True)
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    libraries = {**build35(WORK / "archived", BASE41), **build41(WORK / "oracle")}
    if args.stage == "ablation":
        run_ablation(out, args.jobs, libraries)
    elif args.stage == "live":
        from study42 import run_live
        run_live(out, args.jobs, libraries, build22(WORK / "legacy22"))
    else:
        from study42 import fault_audit
        fault_audit(out, args.jobs, libraries)


if __name__ == "__main__":
    main()
