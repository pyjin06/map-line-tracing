"""Compare independent high-speed candidates against the original 22-purple controller."""

import argparse
import json
import re

from high_speed_cases import SWEEPS, cues_for, fixtures
from high_speed_report import annotate_trace, generate_report, response_metrics, reversal_events, write_csv
from run import OUTPUT, build, check_baseline, check_equal, compiler, replay

BASE_COMMIT = "7dd9d85a533ad26548dd66abe4e808ff6eca6a6b"
OUTPUT_DIR = OUTPUT / "high_speed"
D_THRESHOLDS = {"D2": 2, "D4": 4, "D6": 6}
MODES = {"A": "Original 22 purple", "B": "Keep last powered direction and enforce 10 ms off",
         "C": "Single inner sensor uses +270", **{
             mode: f"+270 immediately; reverse after {delay} ms on the same inner sensor"
             for mode, delay in D_THRESHOLDS.items()
         }}
COMBINED_MODES = {mode: MODES[mode] for mode in ("A", "B")}
COMBINED_MODES.update({f"B+{mode}": f"{MODES['B']}; {description}"
                       for mode, description in MODES.items() if mode not in COMBINED_MODES})


def steering_mode(mode):
    return mode.removeprefix("B+")


def uses_b(mode):
    return mode == "B" or mode.startswith("B+")


def replace_function(code, name, replacement):
    pattern = rf"^static (?:int|void) {name}\([^\n]*\) \{{.*?^\}}"
    patched, count = re.subn(pattern, lambda match: replacement(match[0]), code, flags=re.M | re.S)
    check_equal(count, 1, f"one {name} definition in the original controller")
    return patched


def modify_control(mode, code):
    if uses_b(mode):
        code = replace_function(code, "safe_side", lambda _: '#include "experiments/safe_side.h"')
    steering = steering_mode(mode)
    if steering in ("A", "B"):
        return code
    delay = D_THRESHOLDS.get(steering, 0)

    def inject_inner_pwm(function):
        old = "if (side) steer(side,-PWM_MAX,PWM_MAX);"
        check_equal(function.count(old), 1, "22 purple steering endpoint")
        new = "int inner = experiment_inner_pwm(raw, now);\n    if (side) steer(side,inner,PWM_MAX);"
        header = f'#define INNER_REVERSE_AFTER_MS {delay}U\n#include "experiments/inner_sensor.h"\n'
        return header + function.replace(old, new)

    return replace_function(code, "max_response_follow", inject_inner_pwm)


def verify_requests(mode, data, baseline, direct, protected=None):
    if mode == "A":
        check_baseline(data)
        return
    for name, rows in data.items():
        inner_mask = 0
        since = 0
        for row, original in zip(rows, baseline[name]):
            ms, raw = row["ms"], row["ir"]
            expected = (original["req_l"], original["req_r"])
            # Finish stops the run in all variants. Check the unmodified
            # stop request even if a future finish fixture ends on an inner hit.
            steering = steering_mode(mode)
            if steering != "B" and name not in direct and not row["finish_calls"] and raw in (2, 4):
                if raw != inner_mask:
                    since = ms
                inner_mask = raw
                soft = steering == "C" or ms - since < D_THRESHOLDS[steering]
                inner = 270 if soft else -399
                expected = (inner, 399) if raw == 4 else (399, inner)
            else:
                inner_mask = 0
            check_equal((row["req_l"], row["req_r"]), expected, f"{mode}/{name} request at {ms} ms")
            check_equal(row["finish_calls"], original["finish_calls"], f"{mode}/{name} finish at {ms} ms")
            check_equal(row["drive_calls"], original["drive_calls"], f"{mode}/{name} drive calls at {ms} ms")
        if mode != "B" and name in direct:
            reference = protected if uses_b(mode) else baseline
            check_equal(rows == reference[name], True, f"{mode}/{name} unchanged motor protection")


def verify_sweeps(mode, data, steering):
    variant = steering_mode(mode)
    for case in SWEEPS:
        cues = cues_for(steering[case])
        check_equal([cue.duration for cue in cues], list(range(1, 51)), f"{case} sweep fixture")
        for cue in cues:
            response = response_metrics(mode, case, data[case], cue)
            threshold = 0 if cue.kind == "outer" else D_THRESHOLDS.get(variant, 0)
            may_reverse = cue.kind == "outer" or variant != "C"
            request = threshold if may_reverse and cue.duration > threshold else None
            apply = threshold + 10 if may_reverse and cue.duration > threshold + 10 else None
            expected = (0, 0, request, apply)
            delays = ("req_response_delay_ms", "applied_response_delay_ms",
                      "req_reverse_delay_ms", "applied_reverse_delay_ms")
            check_equal(tuple(response[key] for key in delays), expected,
                        f"{mode}/{case}/{cue.duration} ms response")


def verify_polarity(mode, data, events, expected_pwm):
    if uses_b(mode):
        bad = [event for event in events if event["violation"]]
        check_equal(bad, [], "B reversal safety")
        for ms, (left, right) in expected_pwm.items():
            row = data["direct_safety"][ms]
            values = tuple(row[key] for key in ("left12", "left34", "right12", "right34"))
            check_equal(values, (left, left, right, right), f"B direct safety at {ms} ms")
    else:
        example = [event["zero_ms"] for event in events if event["case"] == "direct_pwm" and
                   event["ms"] == 22 and event["channel"] in ("left12", "left34")]
        check_equal(example, [2, 2], f"{mode} inherited short reversal after explicit zero")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--combined", action="store_true", help="compare B+C and B+D against A and B")
    args = parser.parse_args()
    modes = COMBINED_MODES if args.combined else MODES
    output = OUTPUT / "combined" if args.combined else OUTPUT_DIR
    steering, direct, finish, expected_pwm = fixtures()
    toolchain = compiler()
    all_inputs = {**steering, **direct, **finish}
    runs = {}
    audits = {}
    for mode in modes:
        transform = None if mode == "A" else lambda body, mode=mode: modify_control(mode, body)
        executable = build(BASE_COMMIT, mode, "FIELD_MAX_21", toolchain, output=output,
                           control_transform=transform)
        data = {name: replay(executable, rows, direct=name in direct) for name, rows in all_inputs.items()}
        verify_requests(mode, data, runs.get("A"), direct, runs.get("B"))
        verify_sweeps(mode, data, steering)
        events = []
        for name, rows in data.items():
            # Finish fixtures independently verify the baseline finish detector.
            if name not in finish:
                audit = reversal_events(mode, name, rows)
                audits[mode, name] = audit
                events.extend(audit)
        verify_polarity(mode, data, events, expected_pwm)
        folder = output / "traces" / mode
        folder.mkdir(parents=True, exist_ok=True)
        for name, rows in data.items():
            write_csv(folder / f"{name}.csv", annotate_trace(rows))
        runs[mode] = data
        print(f"{mode:>2}  {len(data)} cases, {sum(e['violation'] for e in events)} "
              "short-dead-time channel reversals", flush=True)

    manifest = {
        "base_branch": "pyj-exp/22-drive-lab", "base_commit": BASE_COMMIT,
        "firmware_mode": "FIELD_MAX_21", "sample_ms": 1,
        "candidates": modes, "soft_inner_pwm": 270, "outer_pwm": 399, "reversal_off_ms": 10,
        "sensor_cases": list(steering), "direct_pwm_cases": list(direct), "finish_cases": list(finish),
    }
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    generate_report(output, runs, steering, direct, finish, audits)
    print(output / "report.html")


if __name__ == "__main__":
    main()
