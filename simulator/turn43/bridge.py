"""Compile the candidate overlay with the unmodified 37 drive and finish C."""

import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache

from controller32 import Candidate
from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, RaceSample35, MODES35
from controller41 import BASE41
from controller42 import params42
from run import source
from study42 import designs


IR, REQUEST, APPLIED, ENCODER = range(4)
LOST, CENTER, OPPOSITE, ALL, SPLIT = (1,2,4,8,16)
NO_BREAK, PERSIST, STRONG, SEQUENCE = range(4)
TIME, DISTANCE, RATE_WINDOW, JOINT, ANTICIPATE = range(5)
CAPTURE, REVERSE, TAPER, FORWARD_FIRST, RATE, READ, RELEASE = range(7)


@dataclass(frozen=True)
class Setup:
    start: int = APPLIED
    hold_ms: int = 0
    mask: int = LOST | CENTER | OPPOSITE
    break_rule: int = STRONG
    opposite_ms: int = 14
    release: int = TIME
    distance_mm: int = 0
    state_machine: int = 0
    confirm_ms: int = 4
    center_ms: int = 12
    maximum_ms: int = 160
    profile: int = CAPTURE
    course: int = 0


class NativeSetup(ct.Structure):
    _fields_=[(name,ct.c_int) for name in Setup.__dataclass_fields__]


class TurnSample(RaceSample35):
    _fields_=[(name,ct.c_int) for name in ("turn_state","turn_side","turn_flags","true_applied_ms",
                                          "commit_diff_mm","commit_target_mm","est_phase","est_phase_trusted",
                                          "baseline_req_left","baseline_req_right","prior_flags")]


@dataclass(frozen=True)
class Policy:
    name: str
    family: str = "reference"
    setup: Setup = Setup()
    use_previous: str = ""

    @property
    def board(self):
        return self.name if self.family=="reference" and self.name in MODES35 else "U-TURN"

    @property
    def candidate(self):
        return Candidate(self.name,"turn43",("turn43",MODES35.index(self.board),0,0))


@lru_cache(maxsize=None)
def previous(name):
    if not name:
        return params42()
    return next(p.tuning for p in designs() if p.name==name)


BASELINES=tuple(Policy(n,use_previous=n if n in ("B-decay100","D-rate-trend") else "")
                for n in ("BC300","U-TURN","ENC-L","ADAPTIVE","D-rate-trend","B-decay100"))


def build(output):
    main=source(BASE41,"Src/main.c")
    keys={
        "        start_run(now);":"        start_run(now);\n        reset_turn43(&turn_state43);\n        course_reset34(&turn_course43,now);\n        live42=(Steering42){0};",
        "if (encoder_mode35(run_settings.mode)) {":"if (encoder_mode35(run_settings.mode) || observe_turn_counters43) {",
        "        drive(command.left, command.right);": """        if (run_settings.mode==F35_U) {
            bool calibrated=calibrated34(&calibration34);
            command=steering42(&live42,&setup42,command,&local35,&wheel34,calibrated,raw,now,&flags42);
            if (tuning43.course) course_read34(&turn_course43,&encoder_profile34,&wheel34,calibrated,raw,now);
            command=overlay_turn43(command,raw,now,&wheel34,calibrated,requested_left,requested_right,
                                   applied_left34,applied_right34);
        } else before_turn43=command;
        drive(command.left, command.right);""",
    }
    for key,replacement in keys.items():
        assert main.count(key)==(2 if key.startswith("if (encoder_mode") else 1),key
        main=main.replace(key,replacement)
    return build_controller(output,BASE41,"turn43",(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h"),
                            tuner=False,adapter_name="controller43_turn_host.c",main_override=main)


def function(lib,name,args,result=None):
    fn=getattr(lib,name)
    fn.argtypes=args
    fn.restype=result
    return fn


class ControllerTurn(Controller35):
    def __enter__(self):
        super().__enter__()
        self.encoder_c=function(self.library,"sim_turn_step43",(ct.c_uint32,ct.c_uint,ct.c_uint,ct.c_int,
                                 ct.POINTER(ct.c_uint16),ct.POINTER(TurnSample)))
        self.setup=function(self.library,"sim_turn_setup43",(ct.POINTER(NativeSetup),ct.c_int))
        self.prior=function(self.library,"sim_configure42",(ct.POINTER(ct.c_int),))
        self.calibrate_c=function(self.library,"sim_calibrate42",(ct.POINTER(ct.c_int32),),ct.c_int)
        self.sample=TurnSample()
        self.pointer=ct.byref(self.sample)
        return self

    def configure(self,policy):
        self.setup(ct.byref(NativeSetup(*(getattr(policy.setup,f) for f in Setup.__dataclass_fields__))),1)
        tuning=previous(policy.use_previous)
        self.prior((ct.c_int*len(tuning))(*tuning))

    def calibrate(self,counts):
        if not self.calibrate_c((ct.c_int32*4)(*counts)):
            raise RuntimeError("1m test calibration outside archived encoder bounds")

    def __exit__(self,*args):
        for name in ("setup","prior","calibrate_c"):
            delattr(self,name)
        super().__exit__(*args)
