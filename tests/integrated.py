"""Compile and verify the actual field firmware control and button code on the PC."""

import argparse
import csv
import hashlib
import json

from field_checks import SPEEDS, TRIM_PWM, setting_args, verify_grid, verify_panel
from high_speed import BASE_COMMIT, COMBINED_MODES, verify_polarity, verify_sweeps
from high_speed_cases import fixtures
from high_speed_report import annotate_trace, generate_report, reversal_events, write_csv
from run import OUTPUT, build, check_equal, compiler, git, replay, source_bytes

FIRMWARE_PATHS = ("Src/main.c", "Inc/field_trial.h", "Inc/fast_drive.h", "Inc/finish_approach.h",
                  "Inc/race_timer.h", "Src/stm32f1xx_it.c")
MODES = tuple(COMBINED_MODES)


def same_as_candidate(rows, reference):
    with reference.open(encoding="utf-8", newline="") as file:
        reader = csv.DictReader(file)
        fields = [key for key in reader.fieldnames if not key.startswith("gap_") and
                  "minus_left" not in key]
        return [{key: r[key] for key in fields} for r in rows] == [
            {key: int(r[key]) for key in fields} for r in reader
        ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit", help="read the integrated firmware from this Git commit")
    args = parser.parse_args()
    commit = git("rev-parse", "--verify", args.commit).decode().strip() if args.commit else None
    output = OUTPUT / "integrated"
    reference = OUTPUT / "combined" / "traces"
    if not reference.is_dir():
        parser.error("Run python tests/high_speed.py --combined first.")

    exe = build(commit, "trial", None, compiler(), output=output)
    steering, direct, finish, expected_pwm = fixtures()
    inputs = {**steering, **direct, **finish}
    runs, audits = {}, {}
    for index, mode in enumerate(MODES):
        data = {name: replay(exe, rows, direct=name in direct, host_args=setting_args(index))
                for name, rows in inputs.items()}
        for name, rows in data.items():
            check_equal(same_as_candidate(rows, reference / mode / f"{name}.csv"), True,
                        f"{mode}/{name} matches validated candidate sample-for-sample")
            audits[mode, name] = reversal_events(mode, name, rows)
        verify_sweeps(mode, data, steering)
        events = [event for case in data for event in audits[mode, case]]
        verify_polarity(mode, data, events, expected_pwm)
        folder = output / "traces" / mode
        folder.mkdir(parents=True, exist_ok=True)
        for name, rows in data.items():
            write_csv(folder / f"{name}.csv", annotate_trace(rows))
        runs[mode] = data
        print(f"{mode:>4}  {len(data)} cases match the candidate", flush=True)

    grid, finish_variants = verify_grid(exe, MODES, finish)
    print(f"{len(grid)} firmware settings / {len(finish_variants)} independent finish tests", flush=True)
    panel, checkpoints = verify_panel(exe)
    print(f"Panel: {checkpoints} checkpoints plus run lock and next-run settings")
    write_csv(output / "settings.csv", grid)
    write_csv(output / "finish_variants.csv", finish_variants)
    write_csv(output / "panel_trace.csv", panel)
    manifest = {
        "firmware_commit": commit, "baseline_commit": BASE_COMMIT,
        "firmware_sha256": {path: hashlib.sha256(source_bytes(commit, path)).hexdigest() for path in FIRMWARE_PATHS},
        "modes": MODES, "forward_pwm": SPEEDS, "firm_corner_trim_pwm": TRIM_PWM,
        "firm_corner_ir_masks": [1, 3, 8, 12], "max_reverse_pwm": -399, "soft_inner_pwm": 270,
        "direction_protection_ms": 10, "sample_ms": 1,
        "default": {"mode": "B", "forward_pwm": 399, "corner_trim": False, "finish_guard": False},
        "comparison_config": {"forward_pwm": 399, "corner_trim": False, "finish_guard": False},
        "setting_checks": len(grid), "finish_checks": len(finish_variants), "panel_checkpoints": checkpoints,
    }
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    generate_report(output, runs, steering, direct, finish, audits, settings_verified=True)
    print(output / "report.html")


if __name__ == "__main__":
    main()
