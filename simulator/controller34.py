"""Build and drive the archived branch-34 STM32 C loop with mock inputs."""

import ctypes as ct
import os
from pathlib import Path
import subprocess

from controller import Controller, Sample, TESTS, compiler, extract
from controller32 import Candidate
from controller33 import live
from run import source_bytes

MODES34 = ("BC300", "BC399", "TREND", "MAP-U", "ADAPTIVE", "AC", "ABC", "ENC")
FIELDS34 = ("base", "features", "brake_cap", "lead_ms", "entry_mm", "exit_mm", "window_percent")
ENC34_HEADERS = ("field33.h", "diag33.h", "adaptive33.h", "steering32.h", "tuning33.h", "tuning34.h",
                 "encoder34.h", "course34.h", "course_control.h", "course_trial.h", "finish_approach.h",
                 "fast_drive.h", "field_trial.h")


def board(name, finish=0):
    if name == "SAFE05":
        return live(name, finish)
    return Candidate(name, "field", ("34", MODES34.index(name), 0, finish))


def prototype(name, parameters):
    return Candidate(name, "encoder", ("34-tune", MODES34.index("ENC"), 0, 0),
                     tuple(parameters[key] for key in FIELDS34))


def uses_encoder(candidate):
    return candidate.selection[0] in ("34", "34-tune") and candidate.selection[1] == MODES34.index("ENC")


def build34(output, commit=None, *, tuner=False, telemetry=False):
    return build_controller(output,commit,"34",ENC34_HEADERS,tuner=tuner,
                            adapter_name="controller35_host.c" if telemetry else "controller34_host.c")


def build_controller(output, commit, generation, headers, *, tuner, adapter_name, main_override=None):
    tool, env = compiler()
    adapter = Path(__file__).with_name(adapter_name)
    libs = {}
    tuned=f"{generation}-tune"
    for label in ((generation,tuned) if tuner else (generation,)):
        folder = (output / label).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        extract(commit, folder, None, main_override=main_override)
        extra_sources = []
        if '#include "telemetry37.h"' in (folder / "firmware.inc").read_text(encoding="utf-8"):
            trace_source = folder / "telemetry37.c"
            trace_source.write_bytes(source_bytes(commit, "Src/telemetry37.c"))
            extra_sources.append(str(trace_source))
        for header in headers:
            (folder/header).write_bytes(source_bytes(commit, f"Inc/{header}"))
        target = folder / ("controller.dll" if os.name == "nt" else "controller.so")
        if Path(tool).stem.lower() == "cl":
            define = [f"/DOPTIMIZE{generation}"] if label==tuned else []
            command = [tool, "/nologo", "/LD", "/O2", "/std:c11", "/utf-8", *define,
                       f"/I{folder}", f"/I{TESTS}", str(adapter), *extra_sources, f"/Fe:{target}"]
        else:
            define = [f"-DOPTIMIZE{generation}"] if label==tuned else []
            command = [tool, "-shared", "-fPIC", "-O2", "-std=gnu11", *define,
                       f"-I{folder}", f"-I{TESTS}", str(adapter), *extra_sources, "-o", str(target)]
        subprocess.run(command, cwd=folder, env=env, check=True)
        libs[label] = target
    return libs


class EncoderSample(Sample):
    _fields_ = [(key, ct.c_int) for key in (
        "healthy", "reason", "last_fault", "faults", "lost", "recoveries", "uncertainty_mm", "calibrated",
        "distance_mm", "turn_mm", "estimate_mm", "velocity", "yaw", "left_mm", "right_mm",
        "speed0", "speed1", "speed2", "speed3", "count0", "count1", "count2", "count3",
        "bench_active", "bench_rejected", "bench0", "bench1", "bench2", "bench3",
    )]


class Controller34(Controller):
    def __init__(self, libraries, label, *, selection, tuning=None):
        super().__init__(libraries, label, selection=selection)
        self.encoder_tuning = tuning

    def __enter__(self):
        super().__enter__()
        if self.encoder_tuning is not None:
            config = self.library.sim_configure34
            config.argtypes = (ct.POINTER(ct.c_int),)
            config.restype = None
            config((ct.c_int * len(self.encoder_tuning))(*self.encoder_tuning))
        self.encoder_c = self.library.sim_encoder_step
        self.encoder_c.argtypes = (ct.c_uint32, ct.c_uint, ct.c_uint, ct.c_int,
                                   ct.POINTER(ct.c_uint16), ct.POINTER(EncoderSample))
        self.encoder_c.restype = None
        self.sample = EncoderSample()
        self.pointer = ct.byref(self.sample)
        self.wheels = (ct.c_uint16 * 4)()
        return self

    def input(self, tick, ir, counts, *, keys=0, running=True):
        self.wheels[:] = counts
        self.encoder_c(tick, ir, keys, int(running), self.wheels, self.pointer)
        if self.sample.invalid_pwm:
            raise RuntimeError(f"Invalid H-bridge output at HAL tick {tick}")
        return self.sample

    def __exit__(self, *err):
        del self.encoder_c
        super().__exit__(*err)


def simulate_meter(controller, initial, totals):
    """Use the real button and meter capture with four synthetic counter streams."""
    signs = (1, -1, 1, -1)
    origin = tuple((r - sign * d) & 65535 for r, d, sign in zip(initial, totals, signs))

    def idle(tick, value, keys=0):
        return controller.input(tick, 6, value, running=False, keys=keys)

    for tick, keys in ((0,0),(50,0),(65,1),(110,1),(910,0),(955,0)):
        idle(tick, origin, keys)
    if not controller.sample.bench_active:
        raise ValueError("Encoder meter capture did not open")
    for index in range(1, 81):
        value = tuple((r + sign * (d * index // 80)) & 65535 for r,d,sign in zip(origin,totals,signs))
        idle(955 + index*8, value)
    for tick, keys in ((1610,1),(1655,1),(2460,0),(2505,0)):
        idle(tick, initial, keys)
    return 2515
