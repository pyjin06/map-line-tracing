"""Replay the actual branch-30 firmware and publish labeled course evidence."""

import argparse
import csv
import json
import re

from course_cases import FAULTS, PHASES, course_fixtures
from course_report import report
from field_checks import setting_args
from high_speed_cases import fixtures
from high_speed_report import reversal_events, write_csv
from publish_results import verify_report
from run import CORE, OUTPUT, build, check_equal, compiler, git, replay, source_bytes

BASE = "186c98724643eaa2ba54e6e96419d62c69db219c"
MODES = ("BASE", "MAP-DIR", "MAP-SPEED", "UPPER-U", "BOTH-U", "MAP-COMBINED")
FINISH = ("22", "28", "COURSE")
PROFILES = ((399, 399, 399), (385, 370, 340), (385, 340, 370))
REQUEST = ("req_l", "req_r")
PWM = ("left12", "left34", "right12", "right34")
PARITY = (*REQUEST, *PWM, "drive_calls", "finish_calls")


def values(row, fields):
    return tuple(row[k] for k in fields)


def first_finish(rows):
    return next((r["ms"] for r in rows if r["finish_calls"]), None)


def safe(mode, case, rows):
    events = reversal_events(mode, case, rows)
    check_equal(sum(e["violation"] for e in events), 0, f"{mode}/{case}: 10ms reversal")


def verify_legacy(exe):
    steering, direct, finish, _ = fixtures()
    historical = CORE / "results/monday/integrated/traces/B"
    comparisons = []
    def archived(case):
        with (historical / f"{case}.csv").open(newline="", encoding="utf-8") as file:
            return [tuple(int(row[key]) for key in PARITY) for row in csv.DictReader(file)]

    for case, inputs in {**steering, **direct, **finish}.items():
        rows = replay(exe, inputs, direct=case in direct, host_args=setting_args(0))
        check_equal([values(r, PARITY) for r in rows] == archived(case), True, f"29 B parity {case}")
        safe("BASE", case, rows)
        comparisons.append({"case": case, "samples": len(rows), "base_matches_29_b": 1})
    for mode, label in enumerate(MODES[1:], 1):
        for case, inputs in direct.items():
            rows = replay(exe, inputs, direct=True, host_args=setting_args(mode))
            check_equal([values(r, PARITY) for r in rows] == archived(case), True, f"{label} direct parity")
            safe(label, case, rows)
    return comparisons


def verify_course(runs, cases):
    base = runs["BASE"]
    for mode, data in runs.items():
        for case, rows in data.items():
            for name, start, end, _, phase in cases[case].spans:
                if phase and (first_finish(rows) is None or end <= first_finish(rows)):
                    check_equal(PHASES[rows[end - 1]["phase"]], phase, f"{mode}/{case}/{name} checkpoint")
            for row, original in zip(rows, base[case]):
                check_equal(values(row, ("phase", "u_stage", "confidence", "fault", "finish_calls")),
                            values(original, ("phase", "u_stage", "confidence", "fault", "finish_calls")),
                            f"{mode}/{case}: independent observer and finish")
                if row["fault"] or row["ir"] in (1, 2, 3, 4, 7, 8, 12, 14):
                    left, right = values(row, REQUEST)
                    if row["fault"]:
                        check_equal((left, right), values(original, REQUEST), "fallback requests 29 B")
                        check_equal(row["action"], 0, "fallback disables intervention")
                    else:
                        side = lambda a, b: (a > b) - (a < b)
                        check_equal(side(left, right), side(*values(original, REQUEST)), "clear IR wins")
            safe(mode, case, rows)
        for raw, corrupt in zip(data["normal"], data["encoder_bad"]):
            keys = [key for key in raw if not key.startswith("enc")]
            check_equal(values(raw, keys), values(corrupt, keys), "unused encoder cannot change command or phase")
        for case in ("normal", "faster", "slower"):
            phases = [r["phase"] for i, r in enumerate(data[case])
                      if i == 0 or data[case][i - 1]["phase"] != r["phase"]]
            check_equal(phases, list(range(9)), f"{mode}/{case} complete phase order")

    normal = cases["normal"]
    for block, mode, pwm in (("lower_right", "UPPER-U", 399), ("lower_right", "BOTH-U", 370),
                             ("upper_right", "UPPER-U", 340), ("upper_right", "BOTH-U", 340)):
        _, end = normal.find(block)
        check_equal(values(runs[mode]["normal"][end - 1], REQUEST), (pwm, -399), f"{mode}/{block} cap")
    begin, _ = normal.find("upper_center_blip")
    check_equal(runs["UPPER-U"]["normal"][begin]["u_stage"], 3, "single center only reacquires")
    begin, _ = normal.find("upper_right")
    check_equal(values(runs["UPPER-U"]["normal"][begin], REQUEST), (340, -399),
                "entry cap survives weak-to-firm right IR")
    begin, end = normal.find("upper_center")
    check_equal(values(runs["UPPER-U"]["normal"][begin], REQUEST), (340, 340), "center reacquire cap")
    check_equal(values(runs["UPPER-U"]["normal"][end - 1], REQUEST), (399, 399), "stable center release cap")
    start, _ = normal.find("upper_split_9")
    check_equal(values(base["normal"][start], REQUEST), (-399, 399), "base follows previous neighbor")
    check_equal(values(runs["MAP-DIR"]["normal"][start], REQUEST), (399, -399), "map recovers right")
    start, _ = normal.find("upper_approach")
    check_equal(values(runs["MAP-SPEED"]["normal"][start + 12], REQUEST), (340, 340), "pre-entry cap")
    check_equal(values(base["normal"][start + 12], REQUEST), (399, 399), "reactive reference")
    start, _ = cases["quick_exit"].find("top_left")
    check_equal(values(runs["UPPER-U"]["quick_exit"][start], REQUEST), (-399, 399),
                "specific U releases immediately on clean left")
    gap, _ = cases["long_gap"].find("upper_gap")
    first_fault = next(r["ms"] for r in runs["BOTH-U"]["long_gap"] if r["fault"])
    assert gap < first_fault < gap + 100
    check_equal(runs["BASE"]["wrong_first_turn"][-1]["fault"], 1, "wrong order reason")
    check_equal(runs["BASE"]["stalled_phase"][-1]["fault"], 3, "watchdog reason")


def verify_settings(exe, old, cases):
    finish_rows, settings_rows = [], []
    guard_inputs = ("normal", "incidental_black", "upper_lookalike", "missed_lower", "unrecognized_finish")
    for mode, label in enumerate(MODES):
        for profile, (ordinary, lower, upper) in enumerate(PROFILES):
            rows = replay(exe, cases["normal"].rows, host_args=setting_args(mode, profile, guard=1))
            safe(label, f"profile {profile + 1}", rows)
            def command(section):
                _, end = cases["normal"].find(section)
                return values(rows[end - 1], REQUEST)
            check_equal(command("lower_right"),
                        ((lower if mode in (2, 4, 5) else 399), -399), "lower cap by profile")
            check_equal(command("upper_right"),
                        ((upper if mode in (2, 3, 4, 5) else 399), -399), "upper cap by profile")
            check_equal(command("bottom_left"), (-399, ordinary if mode in (2, 5) else 399), "general cap")
            check_equal(command("home"), (399, 399), "straight full cap")
            settings_rows.append(dict(mode=label, profile=profile+1, ordinary=command("bottom_left")[1],
                                      lower=command("lower_right")[0], upper=command("upper_right")[0], straight=399))
        for case in guard_inputs:
            fixture = cases[case]
            for rule in range(3):
                rows = replay(exe, fixture.rows, host_args=setting_args(mode, 1, guard=rule))
                at_finish, _ = fixture.find("finish_stripe")
                expected = at_finish + (2 if rule else 0)
                if case == "incidental_black" and not rule:
                    expected = fixture.find("upper_false_black")[0]
                if case == "upper_lookalike" and rule < 2:
                    expected = fixture.find("upper_false_black")[0] + (2 if rule else 0)
                if case == "unrecognized_finish" and rule == 2:
                    expected = None
                check_equal(first_finish(rows), expected, f"{label}/{case}/{FINISH[rule]} finish")
                check_equal(rows[-1]["finish_calls"], int(expected is not None), "finish latches once")
                if expected is not None:
                    check_equal({values(r, PWM) for r in rows[expected:]}, {(0, 0, 0, 0)}, "finish stop")
                if mode == 0 and rule < 2:
                    reference = replay(old, fixture.rows, host_args=setting_args(1, guard=rule))
                    check_equal([values(r, PARITY) for r in rows], [values(r, PARITY) for r in reference],
                                "29 legacy finish and drive exact")
                safe(label, f"{case}/{FINISH[rule]}", rows)
                finish_rows.append(dict(mode=label, case=case, rule=FINISH[rule], finish_ms=expected,
                                        calls=rows[-1]["finish_calls"]))
    return settings_rows, finish_rows


def verify_panel(exe):
    rows, checks = [], []
    def hold(count, key=0, running=0):
        start = len(rows)
        rows.extend([(6, 0, 0, 0, 0, running, key)] * count)
        return start
    def press(key, length, expected, led=None):
        hold(length, key)
        start = hold(41) + 40
        checks.append((start, expected, led))
        return start
    hold(65)
    for mode in range(len(MODES)):
        press(1, 55, ((mode + 1) % 6, 1, 0), (8, 24, 12, 16, 28, 20)[mode])
    for profile in (2, 0, 1):
        start = press(2, 55, (0, profile, 0), 20)
        hold(1700)
        for i, phase in enumerate((1000, 1240, 1480)):
            checks.append((start + phase, (0, profile, 0), 28 if i <= profile else 0))
    for rule, color in ((1, 8), (2, 20), (0, 4)):
        start = press(2, 810, (0, 1, rule), 20)
        hold(2050)
        checks.append((start + 2000, (0, 1, rule), color))
    press(1, 900, (0, 1, 0))  # no-op
    press(3, 900, (0, 1, 0))  # ignore chord
    first = hold(810, 2, 1)
    hold(70, 2)
    hold(55)
    last = len(rows)
    press(1, 55, (1, 1, 0), 8)
    next_run = hold(60, running=1)
    data = replay(exe, rows, panel=True)
    fields = ("mode", "profile", "finish_rule")
    for ms, config, led in checks:
        check_equal(values(data[ms], fields), config, f"panel at {ms}")
        if led is not None:
            check_equal(data[ms]["led"], led, f"LED at {ms}")
    check_equal({values(r, fields) for r in data[first:last]}, {(0, 1, 0)}, "race input lock")
    check_equal(values(data[next_run], ("run_mode", "run_profile", "run_finish_rule")), (1, 1, 0), "next-run latch")
    return [{**r, "running_input": s[5], "key_mask": s[6]} for r, s in zip(data, rows)], len(checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit", help="firmware source commit")
    parser.add_argument("--publish", action="store_true", help="write to the tracked results/course folder")
    args = parser.parse_args()
    if args.publish and not args.commit:
        parser.error("--publish requires --commit")
    commit = git("rev-parse", "--verify", args.commit).decode().strip() if args.commit else None
    out = CORE / "results/course" if args.publish else OUTPUT / "course"
    out.mkdir(parents=True, exist_ok=True)
    tools = compiler()
    exe = build(commit, "course30", None, tools, output=OUTPUT)
    old = build(BASE, "baseline29", None, tools, output=OUTPUT)
    legacy = verify_legacy(exe)
    cases = course_fixtures()
    runs = {label: {
        case: replay(exe, fixture.rows, host_args=setting_args(mode, 1, guard=2 if case == "upper_lookalike" else 1))
        for case, fixture in cases.items()
    } for mode, label in enumerate(MODES)}
    verify_course(runs, cases)
    print(f"{len(MODES)} modes × {len(cases)} course fixtures, plus {len(legacy)} legacy BASE comparisons", flush=True)
    settings, finishes = verify_settings(exe, old, cases)
    panel, panel_checks = verify_panel(exe)
    print(f"{len(settings)} pace checks, {len(finishes)} finish checks, {panel_checks} panel checkpoints", flush=True)
    for filename, data in (("settings", settings), ("finish", finishes), ("legacy", legacy), ("panel", panel)):
        write_csv(out / f"{filename}.csv", data)
    inputs = out / "inputs"
    inputs.mkdir(exist_ok=True)
    for name, fixture in cases.items():
        write_csv(inputs / f"{name}.csv", (
            dict(ms=ms, ir=fixture.rows[ms][0], enc2=fixture.rows[ms][1], enc3=fixture.rows[ms][2],
                 enc4=fixture.rows[ms][3], enc5=fixture.rows[ms][4], segment=label, expected_side=side,
                 checkpoint=checkpoint if ms + 1 == end else "")
            for label, start, end, side, checkpoint in fixture.spans for ms in range(start, end)
        ))
    const = source_bytes(commit, "Inc/course_control.h").decode()
    millis = {key: int(number) for key, number in re.findall(r"([A-Z_]+_MS)\s*=\s*(\d+)", const)}
    manifest = {"reference": BASE, "firmware_commit": commit, "sample_ms": 1, "modes": MODES,
                "phases": PHASES, "faults": FAULTS, "finish_rules": FINISH, "profiles": PROFILES,
                "profiles_order": ["ordinary", "lower_u", "upper_u"], "timing_ms": millis,
                "default": {"mode": "BASE", "profile": 2, "finish": "22"},
                "report": {"profile": 2, "finish": "28", "upper_lookalike_finish": "COURSE"},
                "action_bits": {"1": "right_hint", "2": "reduced_PWM", "4": "approach", "8": "reacquire"},
                "encoder_policy": "ignored", "reverse_pwm": -399, "reversal_off_ms": 10}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8", newline="\n")
    report(out, runs, cases)
    if args.publish:
        build_log = (OUTPUT / "firmware30/build.log").read_text(encoding="utf-8")
        assert "Build completed:" in build_log and not re.search(r"\b[A-Z]:[\\/]", build_log, re.I)
        assert f"Core source commit: {commit}" in build_log, "firmware build does not match replay commit"
        (out / "build.log").write_text(build_log, encoding="utf-8", newline="\n")
        for graph in out.glob("graphs/*.svg"):
            graph.write_text(graph.read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
    print(f"{verify_report(out)} relative report links verified: {out / 'report.html'}")


if __name__ == "__main__":
    main()
