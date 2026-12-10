"""Run comparable closed-loop trials and emit portable CSV/HTML evidence."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
import json
import os
from pathlib import Path
from statistics import median

from controller import COMMITS, MODES, ROOT, build_libraries
from experiment import NOMINAL, cases, config_table, run_trial
from track import Track, ZONES

DEFAULT_TRACK = ROOT / "track_model"


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def initialize(track_root, libraries):
    global worker_track, worker_libraries
    worker_track = Track(track_root)
    worker_libraries = libraries


def trial(args):
    mode, case, config, trace = args
    return run_trial(worker_libraries, mode, case, config, worker_track, trace_ms=trace)


def aggregate(summaries, modes):
    aggregate_rows, failures = [], []
    for mode in modes:
        selected = [r for r in summaries if r["mode"] == mode]
        lap_times = sorted(r["lap_ms"] for r in selected if r["valid_lap"])
        n = len(selected)
        counts = {key: sum(r[key] for r in selected) for key in
                  ("ordered_lap", "valid_lap", "timed_success", "lower_u_pass", "upper_u_pass",
                   "early_finish", "missed_finish", "reversal_violations")}
        aggregate_rows.append({
            "mode": mode, "trials": n, **counts, "median_progress_percent": median(
                r["progress_percent"] for r in selected),
            "valid_lap_rate": round(counts["valid_lap"] / n, 4),
            "lap_min_ms": lap_times[0] if lap_times else None,
            "lap_median_ms": median(lap_times) if lap_times else None,
            "lap_max_ms": lap_times[-1] if lap_times else None,
        })
        by_region = Counter(r["failure_segment"] for r in selected if r["failure_segment"])
        failures.extend({"mode": mode, "segment": region, "trials": count}
                        for region, count in sorted(by_region.items()))
    return aggregate_rows, failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--track", type=Path, default=DEFAULT_TRACK)
    parser.add_argument("--config", type=Path, help="JSON overrides for the nominal vehicle")
    parser.add_argument("--tape-width-mm", type=float, help="physical tape width for nominal scale")
    parser.add_argument("--output", type=Path, default=ROOT / "tests/out/sim31/run")
    parser.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    parser.add_argument("--cases", nargs="+", choices=tuple(cases(NOMINAL)))
    parser.add_argument("--trace-cases", nargs="+", default=["nominal", "weak_turn", "noisy"],
                        choices=tuple(cases(NOMINAL)))
    parser.add_argument("--all-traces", action="store_true", help="save a trace for every simulated trial")
    parser.add_argument("--trace-ms", type=int, default=10)
    parser.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 1))
    args = parser.parse_args()
    if args.trace_ms < 1 or args.jobs < 1:
        parser.error("trace interval and worker count must be positive")
    overrides = json.loads(args.config.read_text(encoding="utf-8")) if args.config else {}
    if args.tape_width_mm is not None:
        overrides["tape_width_mm"] = args.tape_width_mm
    variants = cases(replace(NOMINAL, **overrides))
    chosen = list(dict.fromkeys(args.cases or variants))
    modes = list(dict.fromkeys(args.modes))
    trace_cases = set(chosen) if args.all_traces else (set(args.trace_cases) & set(chosen) or {chosen[0]})
    configs = {case: variants[case] for case in chosen}
    for config in configs.values():
        config.validate()
    track_path = args.track.resolve()
    track = Track(track_path)
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "traces").mkdir(exist_ok=True)
    libs = build_libraries(ROOT / "tests/out/sim31/build")
    tasks = [(mode, case, configs[case], args.trace_ms if case in trace_cases else None)
             for mode in modes for case in chosen]
    summaries, segment_speeds, episodes = [], [], []
    with ProcessPoolExecutor(max_workers=args.jobs, initializer=initialize, initargs=(track_path, libs)) as pool:
        for index, (summary, trace_rows, speeds) in enumerate(pool.map(trial, tasks, chunksize=2), 1):
            summaries.append(summary)
            segment_speeds.extend(speeds)
            if trace_rows:
                rel = f'traces/{summary["mode"]}--{summary["case"]}.csv'
                write_csv(out / rel, trace_rows)
                episodes.append((summary, trace_rows, speeds, rel))
            if index % len(chosen) == 0:
                print(f'{index}/{len(tasks)} finished through {summary["mode"]}', flush=True)
    aggregates, failures = aggregate(summaries, modes)
    write_csv(out / "summary.csv", summaries)
    write_csv(out / "aggregate.csv", aggregates)
    write_csv(out / "segment_speeds.csv", segment_speeds)
    if failures:
        write_csv(out / "failures.csv", failures)
    else:
        (out / "failures.csv").write_text("mode,segment,trials\n", encoding="utf-8", newline="\n")
    manifest = {
        "firmware_commits": COMMITS, "controller_modes": {name: MODES[name] for name in modes},
        "track_sha256": track.hashes, "track_size_px": track.size, "centerline_length_px": track.line.length,
        "track_start": track.meta["coordinate_system"], "zones_px": ZONES,
        "configs": config_table(configs), "trace_every_ms": args.trace_ms,
        "truth_sample_ms": 4, "run_count": len(tasks),
        "nominal_scale_formula": "tape_width_mm / 1000 / track.json nominal_tape_width_px * size_factor",
        "separate_nominal_sensor_width_knobs": ["sensor_coverage", "sensor_radius_mm"],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8", newline="\n")
    from report_sim import build_report
    build_report(out, track_path, track, episodes, aggregates, summaries)
    print(out / "report.html")


if __name__ == "__main__":
    main()
