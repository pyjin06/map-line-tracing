"""Build and call the pinned C firmware through the existing mock HAL."""

import ctypes as ct
import _ctypes
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))
from run import compiler, extract, TESTS

COMMITS = {
    "05": "8f7618ec5cc85b5eb7de6b7bba9a8c96677b579d",
    "22": "7dd9d85a533ad26548dd66abe4e808ff6eca6a6b",
    "29": "186c98724643eaa2ba54e6e96419d62c69db219c",
    "30": "992e998b049c37ba87ce98b48799267e52a1e09f",
}
# generation, mode, profile index, finish rule. Rule 0 is 22, 1 is 28, 2 is COURSE.
MODES = {
    "05-map": ("05", 0, 0, 0), "22-purple": ("22", 0, 0, 0),
    "29-B": ("29", 1, 0, 0), "29-BC": ("29", 2, 0, 0),
    "29-BD2": ("29", 3, 0, 0), "29-BD4": ("29", 4, 0, 0), "29-BD6": ("29", 5, 0, 0),
    "30-base": ("30", 0, 1, 0), "30-map-dir": ("30", 1, 1, 0),
    "30-map-speed": ("30", 2, 1, 0), "30-upper-u": ("30", 3, 1, 0),
    "30-both-u": ("30", 4, 1, 0), "30-combined": ("30", 5, 1, 0),
    "30-upper-u-guard": ("30", 3, 1, 1), "30-upper-u-course": ("30", 3, 1, 2),
}


class Sample(ct.Structure):
    _fields_ = [(name, ct.c_int) for name in (
        "req_left", "req_right", "left12", "left34", "right12", "right34",
        "finish", "phase", "u_stage", "action", "fault", "invalid_pwm",
        "selected", "finish_rule", "run_mode", "run_rule", "led", "page", "last_phase",
        "upper_seen", "upper_used", "diag_fault", "max_ratio", "prolonged_loss", "diag_finish",
    )]


def build_libraries(output):
    tool, env = compiler()
    paths = {}
    adapter = Path(__file__).with_name("controller_host.c")
    for branch, commit in COMMITS.items():
        folder = (output / branch).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        mode = {"05": "0", "22": "FIELD_MAX_21"}.get(branch)
        extract(commit, folder, mode)
        target = folder / ("controller.dll" if os.name == "nt" else "controller.so")
        if Path(tool).stem.lower() == "cl":
            flag = ["/DSIM_05"] if branch == "05" else []
            command = [tool, "/nologo", "/LD", "/O2", "/std:c11", "/utf-8",
                       f"/I{folder}", f"/I{TESTS}", *flag, str(adapter), f"/Fe:{target}"]
        else:
            flag = ["-DSIM_05"] if branch == "05" else []
            command = [tool, "-shared", "-fPIC", "-O2", "-std=gnu11",
                       "-I", str(folder), "-I", str(TESTS), *flag, str(adapter), "-o", str(target)]
        subprocess.run(command, cwd=folder, env=env, check=True)
        paths[branch] = target
    return paths


class Controller:
    def __init__(self, libraries, label, *, selection=None, tuning=None):
        branch, self.mode, self.profile, self.finish_rule = MODES[label] if selection is None else selection
        self.path = libraries[branch]
        self.tuning = tuning

    def __enter__(self):
        self.library = ct.CDLL(str(self.path))
        if self.tuning is not None:
            configure = self.library.sim_configure
            configure.argtypes = (ct.POINTER(ct.c_int),)
            configure.restype = None
            configure((ct.c_int * len(self.tuning))(*self.tuning))
        start = self.library.sim_start
        start.argtypes = (ct.c_int, ct.c_uint, ct.c_uint)
        start.restype = None
        start(self.mode, self.profile, self.finish_rule)
        self.step_c = self.library.sim_step
        self.step_c.argtypes = (ct.c_uint32, ct.c_uint, ct.POINTER(Sample))
        self.step_c.restype = None
        self.panel_c = self.library.sim_panel_step
        self.panel_c.argtypes = (ct.c_uint32, ct.c_uint, ct.c_uint, ct.c_int, ct.POINTER(Sample))
        self.panel_c.restype = None
        self.sample = Sample()
        self.pointer = ct.byref(self.sample)
        return self

    def step(self, tick, ir):
        self.step_c(tick, ir, self.pointer)
        if self.sample.invalid_pwm:
            raise RuntimeError(f"Invalid H-bridge output at HAL tick {tick}")
        return self.sample

    def panel_step(self, tick, ir, keys, running):
        self.panel_c(tick, ir, keys, running, self.pointer)
        if self.sample.invalid_pwm:
            raise RuntimeError(f"Invalid H-bridge output at HAL tick {tick}")
        return self.sample

    def __exit__(self, *_):
        # Firmware state is static. Close the DLL before the next trial so
        # its state and the mock registers both start at their boot values.
        handle = self.library._handle
        del self.step_c, self.panel_c, self.library
        if os.name == "nt":
            _ctypes.FreeLibrary(handle)
        else:
            _ctypes.dlclose(handle)
