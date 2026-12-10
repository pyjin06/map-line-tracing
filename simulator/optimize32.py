"""Stage C-controller tuning, seal the selection, then run untouched scenarios."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict, replace
import hashlib
import json
import math
import os
from pathlib import Path
from statistics import mean, median

from controller import COMMITS, ROOT
from controller32 import build32, legacy
from experiment import NOMINAL, cases as original_cases, run_trial
from report_sim import build_report
from simulate import aggregate, write_csv
from study32 import CAP, INNER, coarse, configurations, refine
from track import Track

HORIZON = 32000
BASE = "c937453ed3b2b2423c4f4e53ce74d476f94d4e11"
SOURCE_FILES = ("Inc/steering32.h", "simulator/controller32.py", "simulator/controller32_host.c",
                "simulator/study32.py", "simulator/vehicle.py", "simulator/experiment.py")
TUNING_FIELDS = ("strategy", "cap", "inner", "middle", "edge", "confirm_ms",
                 "course_evidence", "old_straight", "old_curve")


def describe(candidate):
    return {**asdict(candidate), "parameters": dict(zip(TUNING_FIELDS, candidate.tuning or ()))}


def initialize(libraries):
    global WORK_LIBS, WORK_TRACK
    WORK_LIBS = libraries
    WORK_TRACK = Track(ROOT / "track_model")


def job(task):
    c, name, config, trace, split = task
    result, rows, speeds = run_trial(WORK_LIBS, c.label, name, config, WORK_TRACK,
                                    trace_ms=trace, candidate=c)
    return {"split": split, "family": c.family, **result}, rows, speeds


def batch(pool, todo, display):
    print(f"{display}: {len(todo)} trials", flush=True)
    results = []
    for i, row in enumerate(pool.map(job, todo, chunksize=2), 1):
        results.append(row)
        if i % 60 == 0 or i == len(todo):
            print(f"{display}: {i}/{len(todo)}", flush=True)
    return results


def scores(candidate, rows, *, nominal_case="nominal"):
    finish_times = [r["lap_ms"] for r in rows if r["timed_success"]]
    wrong = sum(r["wrong_line"] for r in rows)
    hazards = sum(r["reversal_violations"] for r in rows)
    success = len(finish_times)
    stressed_success = sum(r["timed_success"] for r in rows if r["case"] != nominal_case)
    penalty = mean(r["lap_ms"] if r["timed_success"] else HORIZON for r in rows)
    return dict(candidate=candidate.label, family=candidate.family, runs=len(rows), safe=int(hazards == 0),
                violations=hazards, timed_success=success, valid_lap=sum(r["valid_lap"] for r in rows),
                wrong_line=wrong, stressed_success=stressed_success,
                fastest_time_ms=min(finish_times) if finish_times else None,
                median_time_ms=median(finish_times) if finish_times else None,
                penalty_mean_ms=round(penalty, 2),
                median_progress=median(r["progress_percent"] for r in rows),
                lower_pass=sum(r["lower_u_pass"] for r in rows), upper_pass=sum(r["upper_u_pass"] for r in rows),
                upper_or_lower_intervention=round(sum(r["u_intervention_ms"] or 0 for r in rows), 1))


def rank(score):
    return (-score["safe"], -score["timed_success"], -score["valid_lap"], score["wrong_line"],
            -score["stressed_success"], -score["median_progress"], score["penalty_mean_ms"],
            score["median_time_ms"] or math.inf, score["candidate"])


def different(a, b):
    if a.family != b.family:
        return True
    if a.family == "05-safe":
        return max(abs(a.tuning[7] - b.tuning[7]), abs(a.tuning[8] - b.tuning[8])) >= 25
    if a.family == "map" and (a.selection[1], a.tuning[6]) != (b.selection[1], b.tuning[6]):
        return True
    return (abs(a.tuning[1] - b.tuning[1]) >= 30 or abs(a.tuning[2] - b.tuning[2]) >= 45 or
            a.tuning[3:6] != b.tuning[3:6])


def choose(rows, candidates):
    admissible = [r for r in rows if r["safe"] and candidates[r["candidate"]].family != "reference"]
    admissible.sort(key=rank)
    chosen = []

    def pick(role, options):
        for r in options:
            c = candidates[r["candidate"]]
            if all(different(c, prior) for _, prior in chosen):
                chosen.append((role, c))
                return

    pick("stability", admissible)
    threshold = max(2, admissible[0]["timed_success"] - 2)
    quick = [r for r in admissible if r["timed_success"] >= threshold and not r["wrong_line"]]
    pick("speed", sorted(quick, key=lambda r: (r["median_time_ms"], r["penalty_mean_ms"], *rank(r))))
    pick("balanced", sorted([r for r in admissible if r["timed_success"] >= max(1, threshold-1)],
                            key=lambda r: (r["penalty_mean_ms"], *rank(r))))
    maps = [r for r in admissible if r["family"] == "map" and r["upper_or_lower_intervention"] > 0]
    pick("u_turn", sorted(maps, key=lambda r: (-r["upper_pass"], *rank(r))))
    if len(chosen) < 3:
        pick("alternate", admissible)
    return chosen


def pareto(rows):
    valid = [r for r in rows if r["safe"] and r["median_time_ms"] is not None]
    return [a for a in valid if not any(
        b["timed_success"] >= a["timed_success"] and b["median_time_ms"] <= a["median_time_ms"] and
        (b["timed_success"] > a["timed_success"] or b["median_time_ms"] < a["median_time_ms"])
        for b in valid)]


def pareto_plot(path, scores_by_mode):
    valid = [r for r in scores_by_mode if r["safe"] and r["median_time_ms"] is not None]
    if not valid:
        return
    front = {r["candidate"] for r in pareto(scores_by_mode)}
    lo = min(r["median_time_ms"] for r in valid) / 1000 - .35
    hi = max(r["median_time_ms"] for r in valid) / 1000 + .35
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 490">',
           '<rect width="900" height="490" fill="white"/>',
           '<g font-family="sans-serif" font-size="14" fill="#162e48">',
           '<text x="24" y="28" font-size="21">Holdout · legitimate completion rate and simulated time</text>',
           '<text x="24" y="52">Color marks nondominated settings. Failed trials are counted on the x-axis.</text>',
           '<path d="M86 82 V405 H845" fill="none" stroke="#819caa"/>']
    for tick in range(6):
        x = 86 + tick * 759 / 5
        secs = lo + tick * (hi-lo) / 5
        y = 405 - tick * 320 / 5
        svg += [f'<text x="{x}" y="428" text-anchor="middle">{tick * 20}%</text>',
                f'<text x="70" y="{y+4}" text-anchor="end">{secs:.1f}s</text>']
    for r in valid:
        x = 86 + 759 * r["timed_success"] / r["runs"]
        y = 405 - 320 * ((r["median_time_ms"] / 1000 - lo) / (hi-lo))
        selected = r["candidate"] in front
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{7 if selected else 4}" '
                   f'fill="{"#168564" if selected else "#788b9d"}"><title>{r["candidate"]}</title></circle>')
        if selected:
            svg.append(f'<text x="{x+9:.2f}" y="{y-9:.2f}">{r["candidate"]}</text>')
    svg += ['<text x="440" y="467" text-anchor="middle">Timed valid laps / all runs</text>', '</g></svg>']
    path.write_text("\n".join(svg), encoding="utf-8", newline="\n")


def save_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "tests/out/sim32/results")
    parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    args = parser.parse_args()
    training, holdout = configurations()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "traces").mkdir(exist_ok=True)
    libs = build32(ROOT / "tests/out/sim32/build")
    c1 = coarse()
    search, evaluated = [], {}
    first = tuple(training)[:4]
    track_dir = ROOT / "track_model"
    track = Track(track_dir)
    with ProcessPoolExecutor(max_workers=args.jobs, initializer=initialize, initargs=(libs,)) as pool:
        for row, _, _ in batch(pool, [(c, n, training[n], None, "coarse") for c in c1 for n in first], "stage 1"):
            search.append(row)
            evaluated[row["mode"], row["case"]] = row
        s1 = {c.label: scores(c, [evaluated[c.label, n] for n in first]) for c in c1}
        order = sorted(c1, key=lambda c: rank(s1[c.label]))
        refined = refine(order)
        for row, _, _ in batch(pool, [(c, n, config, None, "refine") for c in refined.values()
                                      for n, config in training.items() if (c.label,n) not in evaluated], "stage 2"):
            search.append(row)
            evaluated[row["mode"], row["case"]] = row
        train_scores = sorted([scores(c, [evaluated[c.label, n] for n in training])
                               for c in refined.values()], key=rank)
        picks = choose(train_scores, refined)
        save_json(out / "frozen_selection.json", [{"role": role, **describe(c)} for role, c in picks])
        print("Frozen: " + ", ".join(c.label for _, c in picks), flush=True)

        refs = [legacy(name) for name in ("05-map", "29-B", "29-BC", "29-BD6", "30-upper-u")]
        ablations = [c for c in refined.values() if c.family == "map" and "bc-270-399" in c.label]
        strict_safe = refined["05-safe-355-330"]
        validated = {c.label: c for c in [*refs, strict_safe, *ablations, *(c for _, c in picks)]}
        hold_results = batch(pool, [(c, n, config,
                                     15 if n in ("hold_fast_narrow", "hold_noise_compound") else None, "holdout")
                                    for c in validated.values() for n, config in holdout.items()], "isolated validation")

        old_configs = original_cases(NOMINAL)
        extension = batch(pool, [(c, n, replace(cfg, max_ms=HORIZON), None, "extended31")
                                 for c in refs for n, cfg in old_configs.items()], "31 horizon comparison")

    held = [r for r, _, _ in hold_results]
    hold_scores = sorted([scores(c, [r for r in held if r["mode"] == c.label])
                          for c in validated.values()], key=rank)
    archive = {}
    with (ROOT / "results/sim31/summary.csv").open(newline="", encoding="utf-8") as file:
        archive.update(((r["mode"], r["case"]), r) for r in csv.DictReader(file))
    horizon = []
    for r, _, _ in extension:
        old = archive[r["mode"], r["case"]]
        horizon.append({"mode": r["mode"], "case": r["case"],
                        **{f"{key}_18s": old[key] for key in ("end_reason", "progress_percent", "timed_success", "lap_ms")},
                        **{f"{key}_32s": r[key] for key in ("end_reason", "progress_percent", "timed_success", "lap_ms")}})

    episodes, segments = [], []
    for summary, trace, speed in hold_results:
        segments.extend(speed)
        if trace:
            rel = f'traces/{summary["mode"]}--{summary["case"]}.csv'
            write_csv(out / rel, trace)
            episodes.append((summary, trace, speed, rel))
    combined, failures = aggregate(held, validated)
    write_csv(out / "summary.csv", held)
    write_csv(out / "aggregate.csv", combined)
    write_csv(out / "failures.csv", failures)
    write_csv(out / "segment_speeds.csv", segments)
    write_csv(out / "coarse_scores.csv", [s1[c.label] for c in order])
    write_csv(out / "training_scores.csv", train_scores)
    write_csv(out / "holdout_scores.csv", hold_scores)
    write_csv(out / "search_runs.csv", search)
    write_csv(out / "horizon.csv", horizon)
    write_csv(out / "extended31_runs.csv", [r for r, _, _ in extension])
    fronts = [{"split": split, **r} for split, scoreset in (("train", train_scores), ("holdout", hold_scores))
              for r in pareto(scoreset)]
    write_csv(out / "pareto.csv", fronts)
    diagnostics = [{k: r[k] for k in ("split", "mode", "case", "course_seen", "course_false", "course_missed",
                                      "course_fallback_ms", "course_fallback_s_px", "u_intervention_ms", "upper_u_pass")}
                   for r in (*search, *held) if r["course_seen"] is not None]
    write_csv(out / "corner_diagnostics.csv", diagnostics)
    save_json(out / "manifest.json", {
        "base_commit": BASE, "firmware_refs": COMMITS, "track_sha256": track.hashes,
        "source_sha256": {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in SOURCE_FILES},
        "search_inner_pwm": INNER, "search_forward_pwm": CAP, "coarse_cases": first,
        "train": {n: asdict(c) for n, c in training.items()}, "holdout": {n: asdict(c) for n, c in holdout.items()},
        "legacy_extended": {n: asdict(replace(c, max_ms=HORIZON)) for n, c in old_configs.items()},
        "candidates": {c.label: describe(c) for c in [*c1, *refined.values()]},
        "evaluation": {"limit_ms": HORIZON, "penalty_ms_for_unsuccessful_trial": HORIZON,
                       "candidate_freeze_before_holdout": True,
                       "corner_windows_px": [[600,1440],[1380,1940],[2340,2760],[2700,3100],[3040,3800]]},
    })
    pareto_plot(out / "pareto.svg", hold_scores)
    build_report(out, track_dir, track, episodes, combined, held)
    from report32 import extend
    extend(out)
    print(f"{len(search)} search, {len(held)} holdout, {len(extension)} horizon trials")


if __name__ == "__main__":
    main()
