"""Build the experiment around the 37 main loop and 35 C motor path."""

import ctypes as ct

from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35
from controller32 import Candidate
from run import source


BASE = "67624e1a8a0c8349dec1a05f0d173497dd1d212b"
FIELDS = ("high", "low", "middle", "confirm_ms", "recovery_pwm", "first", "start_limit", "start_cap", "trend")
BASE_PROFILE = dict(zip(FIELDS, (350, 325, -150, 12, 0, 0, 0, 0, 0)))
ENCODER_START = 3


def experiment(name, family, parameters):
    return Candidate(name, family, ("38", MODES35.index("U-TURN"), 0, 0),
                     tuple(parameters[k] for k in FIELDS))


def build38(output):
    main = source(BASE, "Src/main.c")
    # Integrate only in the mock build until the independent qualification.
    # Each substitution is checked so CubeMX changes cannot silently omit it.
    substitutions = {
        '#include "telemetry37.h"': '#include "telemetry37.h"\n#include "corner38.h"',
        "static uint32_t run_started_at;": (
            "static uint32_t run_started_at;\nstatic Corner38 entry38;\nstatic Tune38 tune38;"
        ),
        "    local35=(Local35){0};": "    local35=(Local35){0};\n    entry38=(Corner38){0};",
        "if (encoder_mode35(run_settings.mode)) {":
            "if (encoder_mode35(run_settings.mode) || tune38.first==ODOM38) {",
        "command=hybrid35(&local35,&adaptive_state,&hybrid_profile35,raw,now,&race_action35);": (
            "command=corner38(&entry38,&local35,&adaptive_state,&hybrid_profile35,&tune38,"
            "&wheel34,calibrated34(&calibration34),raw,now,run_started_at,&race_action35);"
        ),
    }
    for old, new in substitutions.items():
        expected = 2 if old.startswith("if (encoder_mode35") else 1
        if main.count(old) != expected:
            raise ValueError(f"Expected {expected} main-loop integration sites for {old}")
        main = main.replace(old, new)
    headers = (*ENC34_HEADERS, "field34.h", "steering35.h", "tuning35.h")
    return build_controller(output, None, "38", headers, tuner=False,
                            adapter_name="controller38_host.c", main_override=main)


class Controller38(Controller35):
    def __init__(self, libraries, label, *, selection, tuning):
        super().__init__(libraries, label, selection=selection)
        self.corner_tuning = tuning

    def __enter__(self):
        super().__enter__()
        form = self.library.sim_configure38
        form.argtypes = (ct.POINTER(ct.c_int),)
        form.restype = None
        form((ct.c_int * len(self.corner_tuning))(*self.corner_tuning))
        self.entry_action = self.library.sim_entry38
        self.entry_action.restype = ct.c_uint
        return self

    def calibrate(self, counts):
        calibrate = self.library.sim_calibrate38
        calibrate.argtypes = (ct.POINTER(ct.c_int32),)
        if not calibrate((ct.c_int32*4)(*counts)):
            raise ValueError("Invalid simulated 1m encoder calibration")

    def __exit__(self, *exc):
        del self.entry_action
        super().__exit__(*exc)
