"""Replay the integrated STM32 control with mock HAL and compare frozen references."""

import argparse
import ctypes as ct
import hashlib
import json
from pathlib import Path

from controller import ROOT, Controller
from controller32 import Candidate, build32, legacy
from controller33 import build33, live, tuned
from course_cases import course_fixtures
from evaluate import ReversalAudit
from field_checks import FINISH_TIMES
from high_speed_cases import fixtures, sensor_rows
from run import git, source, source_bytes
from safe05_source import SAFE05_MAIN, generate_safe05
from simulate import write_csv
from study33 import DEFAULT

MODES = ("SAFE05", "BC300", "BC399", "TREND", "MAP-U", "ADAPTIVE")
PWM = ("left12", "left34", "right12", "right34")
OUTPUT = ("req_left", "req_right", *PWM, "finish")
COURSE = ("phase", "u_stage", "action", "fault")


def fields(sample, keys):
    return tuple(getattr(sample, key) for key in keys)


def open_mode(libs, candidate):
    return Controller(libs, candidate.label, selection=candidate.selection, tuning=candidate.tuning)


def parity(libs, inputs, adaptive):
    frozen = json.loads((ROOT / "results/sim32/frozen_selection.json").read_text(encoding="utf-8"))
    refs = {"stability": "SAFE05", "balanced": "BC300", "speed": "TREND", "u_turn": "MAP-U"}
    references = {refs[f["role"]]: Candidate(f["label"], f["family"], tuple(f["selection"]), tuple(f["tuning"]))
                  for f in frozen if f["role"] in refs}
    references.update(BC399=legacy("29-BC"), ADAPTIVE=tuned("ADAPTIVE frozen tuner", adaptive))
    for label in MODES:
        for name, rows in inputs.items():
            audit = ReversalAudit()
            keys = (*OUTPUT, *COURSE) if label == "MAP-U" else OUTPUT
            with open_mode(libs, live(label)) as actual, open_mode(libs, references[label]) as expected:
                for ms, (raw, *_) in enumerate(rows):
                    a, b = actual.step(ms, raw), expected.step(ms, raw)
                    assert fields(a, keys) == fields(b, keys), (label, name, ms, raw, fields(a, keys), fields(b, keys))
                    if label == "ADAPTIVE" and raw in (2, 4) and not a.finish:
                        inner, outer = (a.req_left, a.req_right) if raw == 4 else (a.req_right, a.req_left)
                        assert 0 < inner < outer, (name, ms, inner, outer)
                    audit.remember(ms, fields(a, PWM))
            assert not audit.violations, (label, name, audit.minimum)
            yield dict(mode=label, reference=references[label].label, case=name, samples=len(rows),
                       unequal=0, reversals=audit.count, minimum_off_ms=audit.minimum, violations=audit.violations)


def direct_safety(libs, cases, expected):
    for label in MODES:
        for name, commands in cases.items():
            audit = ReversalAudit()
            with open_mode(libs, live(label)) as ctrl:
                drive = ctrl.library.sim_test_drive
                drive.argtypes = (ct.c_uint32, ct.c_int, ct.c_int, ct.POINTER(ct.c_int))
                drive.restype = None
                output = (ct.c_int * 5)()
                for ms, (left, right) in enumerate(commands):
                    drive(ms, left, right, output)
                    assert output[4] == 0, (label, name, ms)
                    audit.remember(ms, output[:4])
                    if name == "direct_safety" and ms in expected:
                        l, r = expected[ms]
                        assert tuple(output[:4]) == (l, l, r, r), (label, ms, output[:4], expected[ms])
            assert not audit.violations and audit.minimum == 10, (label, name, audit.minimum)
            yield dict(mode=label, case=name, commands=len(commands), reversals=audit.count,
                       minimum_off_ms=audit.minimum, violations=audit.violations)


def with_departure_witness(course):
    rows = course.rows.copy()
    start, end = course.find("bottom_left")
    rows[start:start + 8] = [(4, *r[1:]) for r in rows[start:min(end, start + 8)]]
    return rows


def finish_checks(libs, finish, course):
    early_only = "unrecognized_finish"
    finish = {**finish, early_only: course[early_only].rows,
              "interrupted_stripe": sensor_rows([(24, 15), (176, 6), (1, 15), (6, 6), (8, 15), (20, 6)])}
    for mode in MODES:
        for case, rows in finish.items():
            for rule in range(3):
                expected = (210, 212, None)[rule] if case == early_only else (
                    None if rule == 2 else FINISH_TIMES[case][rule])
                first = None
                with open_mode(libs, live(mode, rule)) as ctrl:
                    for ms, (raw, *_) in enumerate(rows):
                        sample = ctrl.step(ms, raw)
                        if sample.finish:
                            if first is None:
                                first = ms
                                assert raw == 15 and sample.diag_finish, (mode, case, rule, ms)
                            assert sample.finish == 1 and fields(sample, PWM) == (0, 0, 0, 0)
                assert first == expected, (mode, case, rule, expected, first)
                yield dict(mode=mode, case=case, rule=("22", "28", "COURSE")[rule], first_ms=first,
                           expected_ms=expected, calls=int(first is not None))

    for name in ("normal", "upper_lookalike", "long_gap"):
        course_case = course[name]
        rows = with_departure_witness(course_case)
        for rule in range(3):
            expected = course_case.find("finish_stripe")[0] + (2 if rule else 0)
            if name == "upper_lookalike" and rule < 2:
                expected = course_case.find("upper_false_black")[0] + (2 if rule else 0)
            first = None
            with open_mode(libs, live("MAP-U", rule)) as ctrl:
                for ms, (raw, *_) in enumerate(rows):
                    sample = ctrl.step(ms, raw)
                    if sample.finish and first is None:
                        first = ms
                        assert raw == 15 and (rule != 2 or sample.phase in (8, 9))
                    if sample.finish:
                        assert sample.finish == 1 and fields(sample, PWM) == (0, 0, 0, 0)
                assert sample.upper_seen and sample.upper_used, (name, rule)
            assert first == expected, (name, rule, expected, first)
            yield dict(mode="MAP-U", case=f"course_{name}_witness", rule=("22", "28", "COURSE")[rule],
                       first_ms=first, expected_ms=expected, calls=1)


def panel_checks(libs, mode):
    colors = (8, 20, 12, 16, 24)
    tick, checkpoints = 0, []
    with open_mode(libs, live(mode)) as ctrl:
        def hold(duration, key=0, running=0, ir=6):
            nonlocal tick
            for _ in range(duration):
                ctrl.panel_step(tick, ir, key, running)
                tick += 1

        def check(name, **expected):
            for field, value in expected.items():
                assert getattr(ctrl.sample, field) == value, (mode, name, field, value, getattr(ctrl.sample, field))
            columns = ("selected", "finish_rule", "run_mode", "run_rule", "page", "led", "max_ratio", "prolonged_loss", "diag_finish")
            checkpoints.append(dict(mode=mode, checkpoint=name, ms=tick - 1,
                                    **dict(zip(columns, fields(ctrl.sample, columns)))))

        def tap(key, duration=65):
            hold(duration, key)
            hold(44)

        hold(100, 3)
        hold(65)
        check("boot releases held buttons", selected=0, finish_rule=0, page=0, led=28 if mode == "SAFE05" else 8)
        hold(12, 1)
        hold(45)
        check("key bounce ignored", selected=0)
        for i in range(1, 6):
            tap(1)
            check(f"mode tap {i}", selected=0 if mode == "SAFE05" else i % 5, led=28 if mode == "SAFE05" else colors[i % 5])
        tap(3, 850)
        check("chord ignored", selected=0, finish_rule=0)
        for page in (1, 2, 3, 0):
            tap(2)
            check(f"display page {page}", page=page, finish_rule=0)
        for rule in (1, 2, 0):
            tap(2, 850)
            check(f"finish select {rule}", page=0, finish_rule=rule)
            hold(1110)
            check(f"finish color {rule}", led=(4, 8, 20)[rule])
        hold(1000, 1, 1)
        check("running ignores held mode", selected=0, run_mode=0, finish_rule=0,
              max_ratio=83 if mode == "SAFE05" else 100)
        hold(280, 2, 1, ir=0)
        check("running ignores finish and observes line loss", finish_rule=0, run_rule=0, prolonged_loss=1)
        hold(20, 2, 1, ir=15)
        check("latched finish and diagnostics", diag_finish=1, finish=1, prolonged_loss=1)
        hold(100, 2)
        hold(65)
        check("discard key held through stop", selected=0, finish_rule=0, page=0, diag_finish=1)
        for page, header in ((1, 16), (2, 24), (3, 12), (0, 28 if mode == "SAFE05" else 8)):
            tap(2)
            check(f"post-run display page {page}", page=page, led=header, diag_finish=1)
        tap(1)
        tap(2, 850)
        hold(3, running=1)
        check("next run latches changes and resets diagnostics", run_mode=0 if mode == "SAFE05" else 1,
              run_rule=1, prolonged_loss=0, diag_finish=0)
    return checkpoints


def adaptive_checks(libs):
    profiles = [tuned(f"factor-{p}", {**DEFAULT, "policy": p}) for p in range(4)]
    signal = [6] * 90 + [4, 2] * 3 + [6] * 540 + [0] * 185
    commands = []
    for profile in profiles:
        with open_mode(libs, profile) as ctrl:
            commands.append([fields(ctrl.step(ms, raw), OUTPUT[:2]) for ms, raw in enumerate(signal)])
    assert commands[0][0] == (399, 399) and commands[1][54] == (300, 300)
    assert 300 < commands[1][70][0] < 399
    assert commands[2][96][0] < 399 and commands[3][96][0] < 300
    assert all(c[620] == (399, 399) and c[-1] == (0, 0) for c in commands)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit", help="replay the same archived source as the ARM build")
    parser.add_argument("--output", type=Path, default=ROOT / "results/sim33")
    args = parser.parse_args()
    commit = git("rev-parse", f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    adaptive = json.loads((out / "frozen_adaptive.json").read_text(encoding="utf-8"))["parameters"]
    guard = source(commit, "tests/experiments/safe_side.h")
    assert source(commit, SAFE05_MAIN) == generate_safe05(guard), "SAFE05 must match generated 05 source"
    build = ROOT / "tests/out/sim33/verification"
    libs = {**build32(build / "reference"), **build33(build / "field", commit, tuner=True)}
    steering, commands, finish, expected = fixtures()
    course = course_fixtures()
    cases = {**steering, **finish, **{f"course_{name}": f.rows for name, f in course.items()},
             "course_normal_witness": with_departure_witness(course["normal"])}
    outputs = list(parity(libs, cases, adaptive))
    reversals = list(direct_safety(libs, commands, expected))
    finishes = list(finish_checks(libs, finish, course))
    panel = panel_checks(libs, "BC300") + panel_checks(libs, "SAFE05")
    adaptive_checks(libs)
    for name, rows in (("pwm_parity", outputs), ("direct_safety", reversals), ("finish", finishes), ("panel", panel)):
        write_csv(out / f"{name}.csv", rows)
    evidence = dict(source_commit=commit, field_sha256=hashlib.sha256(source_bytes(commit, "Src/main.c")).hexdigest(),
                    safe05_sha256=hashlib.sha256(source_bytes(commit, SAFE05_MAIN)).hexdigest(),
                    pwm_comparisons=len(outputs), compared_samples=sum(r["samples"] for r in outputs),
                    direct_safety_comparisons=len(reversals), finish_checks=len(finishes),
                    panel_checkpoints=len(panel), adaptive_component_checks=True)
    (out / "verification.json").write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(evidence, indent=2))


if __name__ == "__main__":
    main()
