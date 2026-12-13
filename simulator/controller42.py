"""C adapter whose only run-time inputs are HAL tick, IR and raw wheel counters."""

import ctypes as ct

from controller32 import Candidate
from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35, RaceSample35
from controller41 import BASE41
from run import source


FIELDS = ("method", "kp", "kd", "floor", "confirm_ms", "hold_kind", "hold_ms", "hold_peak", "decay_pct", "encoder")
DEFAULT = dict(zip(FIELDS, (0, 10, 4, 60, 8, 0, 60, 100, 100, 0)))


def params42(**overrides):
    params = DEFAULT | overrides
    if set(params) != set(FIELDS) or params["hold_ms"] <= 0 or params["decay_pct"] not in range(101):
        raise ValueError(f"Invalid 42 setup {overrides}")
    return tuple(params[k] for k in FIELDS)


def candidate42(name, tuning):
    return Candidate(name, "steering42", ("42", MODES35.index("U-TURN"), 0, 0), tuning)


def build42(output):
    main = source(BASE41, "Src/main.c")
    keys = {
        "        start_run(now);": "        start_run(now);\n        live42=(Steering42){0};\n        flags42=0;",
        "if (encoder_mode35(run_settings.mode)) {": "if (encoder_mode35(run_settings.mode) || (setup42.encoder && run_settings.mode==F35_U)) {",
        "        drive(command.left, command.right);": """        if (run_settings.mode==F35_U)
            command=steering42(&live42,&setup42,command,&local35,&wheel34,
                               calibrated34(&calibration34),raw,now,&flags42);
        drive(command.left, command.right);""",
    }
    for key, replacement in keys.items():
        if main.count(key) != (2 if key.startswith("if (encoder_mode") else 1):
            raise RuntimeError(f"Mismatch inserting 42 host hook {key}")
        main = main.replace(key, replacement)
    headers = (*ENC34_HEADERS, "field34.h", "steering35.h", "tuning35.h")
    return build_controller(output, BASE41, "42", headers, tuner=False,
                            adapter_name="controller42_host.c", main_override=main)


class Controller42(Controller35):
    def __enter__(self):
        super().__enter__()
        config = self.library.sim_configure42
        config.argtypes = (ct.POINTER(ct.c_int),)
        config.restype = None
        config((ct.c_int * len(FIELDS))(*self.encoder_tuning42))
        self.encoder_c = self.library.sim_live_step42
        self.encoder_c.argtypes = (ct.c_uint32, ct.c_uint, ct.c_uint, ct.c_int,
                                   ct.POINTER(ct.c_uint16), ct.POINTER(RaceSample35))
        self.encoder_c.restype = None
        self.steer_flags = self.library.sim_steer_flags42
        self.steer_flags.restype = ct.c_uint
        return self

    def __init__(self, libraries, label, *, selection, tuning):
        super().__init__(libraries, label, selection=selection, tuning=None)
        self.encoder_tuning42 = tuning

    def calibrate(self, counts):
        calibration = self.library.sim_calibrate42
        calibration.argtypes = (ct.POINTER(ct.c_int32),)
        calibration.restype = ct.c_int
        if not calibration((ct.c_int32 * 4)(*counts)):
            raise ValueError("The simulated 1 m encoder calibration was rejected")

    def __exit__(self, *args):
        del self.steer_flags
        super().__exit__(*args)
