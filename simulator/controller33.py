"""Build the actual branch-33 C main (desktop mock HAL only) and SAFE05 source."""

import os
from pathlib import Path
import subprocess

from controller import TESTS, compiler, extract
from controller32 import Candidate
from safe05_source import SAFE05_MAIN
from run import source, source_bytes

FIELDS = ("high", "low", "inner", "stable_ms", "ramp_step", "ramp_ms", "penalty", "hold_ms",
          "middle", "edge", "policy")


def live(name, finish=0):
    modes = ("BC300", "BC399", "TREND", "MAP-U", "ADAPTIVE")
    return Candidate(name, "field", ("33-safe", 0, 0, finish) if name=="SAFE05"
                     else ("33", modes.index(name), 0, finish))


def tuned(label, params, finish=0):
    return Candidate(label, "adaptive", ("33-tune", 4, 0, finish), tuple(params[key] for key in FIELDS))


def build33(output, commit=None, *, tuner=False):
    tool, env = compiler()
    adapter = Path(__file__).with_name("controller33_host.c")
    libs = {}
    for label in (("33", "33-safe", "33-tune") if tuner else ("33", "33-safe")):
        folder = (output / label).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        override = source(commit, SAFE05_MAIN) if label == "33-safe" else None
        extract(commit, folder, "0" if override else None, main_override=override)
        # Nested headers come from the same source revision, also when replaying an older checkout.
        for header in ("diag33.h", "adaptive33.h", "steering32.h", "tuning33.h", "course_control.h",
                       "course_trial.h", "finish_approach.h", "fast_drive.h", "field_trial.h"):
            (folder / header).write_bytes(source_bytes(commit, f"Inc/{header}"))
        target = folder / ("controller.dll" if os.name=="nt" else "controller.so")
        if Path(tool).stem.lower()=="cl":
            flags = ["/DOPTIMIZE33"] if label=="33-tune" else []
            command = [tool, "/nologo", "/LD", "/O2", "/std:c11", "/utf-8",
                       *flags, f"/I{folder}", f"/I{TESTS}", str(adapter), f"/Fe:{target}"]
        else:
            flags = ["-DOPTIMIZE33"] if label=="33-tune" else []
            command = [tool, "-shared", "-fPIC", "-O2", "-std=gnu11", *flags,
                       f"-I{folder}", f"-I{TESTS}", str(adapter), "-o", str(target)]
        subprocess.run(command, cwd=folder, env=env, check=True)
        libs[label]=target
    return libs
