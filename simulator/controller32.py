"""Compile 32 steering over 30's real drive path, or 05 with a scoped safety change."""

from dataclasses import dataclass
import os
from pathlib import Path
import re
import subprocess

from controller import COMMITS, MODES, ROOT, TESTS, build_libraries, compiler, extract


@dataclass(frozen=True)
class Candidate:
    label: str
    family: str
    selection: tuple
    tuning: tuple | None = None


def legacy(label):
    return Candidate(label, "reference", MODES[label])


def new(label, strategy=0, cap=399, inner=270, middle=0, edge=-399, wait=8, evidence=0, cmap=0):
    family = "map" if cmap else ("BC", "tiers", "trend")[strategy]
    return Candidate(label, family, ("32", cmap, 1, 0),
                     (strategy, cap, inner, middle, edge, wait, evidence, 355, 330))


def old_safe(straight=355, curve=330):
    return Candidate(f"05-safe-{straight}-{curve}", "05-safe", ("05-safe", 0, 0, 0),
                     (0, 399, 270, 0, -399, 8, 0, straight, curve))


def replace_one(text, old, new_text):
    if text.count(old) != 1:
        raise ValueError(f"Expected one source hook: {old}")
    return text.replace(old, new_text)


def build32(output):
    libs = build_libraries(output)
    tool, env = compiler()
    adapter = Path(__file__).with_name("controller32_host.c")
    for name, branch in (("32", "30"), ("05-safe", "05")):
        folder = (output / name).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        extract(COMMITS[branch], folder, None if branch == "30" else "0")
        generated = folder / "firmware.inc"
        code = generated.read_text(encoding="utf-8")
        if branch == "05":
            safe, count = re.subn(r"^static int safe_side\([^\n]*\) \{.*?^\}",
                                  '#include "experiments/safe_side.h"', code, flags=re.M | re.S)
            if count != 1:
                raise ValueError("05 protection hook changed")
            code = safe
            for define, value in (("#define MAIN_STRAIGHT_PWM 355", "(sim05_straight)"),
                                  ("#define RIGHT_STRAIGHT_PWM 340", "(sim05_straight-15)"),
                                  ("#define FAST_PWM 325", "(sim05_straight-30)"),
                                  ("#define CURVE_PWM 330", "(sim05_curve)")):
                code = replace_one(code, define, define.rsplit(" ", 1)[0] + " " + value)
        else:
            # Hook only the observer and steering request in branch 30;
            # actual GPIO, race-timer, and B reversal protection stay intact.
            code = replace_one(code, '#include "course_control.h"', """
#include "course_control.h"
#include "steering32.h"
static Tuning32 sim32_params;
static Steering32 sim32_state;
static CourseEvidence32 sim32_evidence;
""")
            code = replace_one(code, "steering = (FastSteering){0};",
                               "steering = (FastSteering){0}; sim32_state = (Steering32){0}; "
                               "sim32_evidence = (CourseEvidence32){0};")
            code = replace_one(code, "course_update(&course, raw, now);",
                               "observe32(&course, &sim32_evidence, &sim32_params, raw, now);")
            code = replace_one(code, "fast_steering(&steering, &baseline, raw, now)",
                               "steer32(&sim32_state, &steering, &sim32_params, raw, now)")
            code = replace_one(code, "drive(command.left, command.right);",
                               "command = cap32(command, sim32_params.cap); drive(command.left, command.right);")
        generated.write_text(code, encoding="utf-8")
        target = folder / ("controller.dll" if os.name == "nt" else "controller.so")
        if Path(tool).stem.lower() == "cl":
            flag = ["/DSIM_05"] if branch == "05" else []
            cmd = [tool, "/nologo", "/LD", "/O2", "/std:c11", "/utf-8", *flag,
                   *(f"/I{p}" for p in (folder, TESTS, ROOT / "Inc")), str(adapter), f"/Fe:{target}"]
        else:
            flag = ["-DSIM_05"] if branch == "05" else []
            cmd = [tool, "-shared", "-fPIC", "-O2", "-std=gnu11", *flag,
                   *(f"-I{p}" for p in (folder, TESTS, ROOT / "Inc")), str(adapter), "-o", str(target)]
        subprocess.run(cmd, cwd=folder, env=env, check=True)
        libs[name] = target
    return libs
