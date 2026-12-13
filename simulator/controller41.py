"""Inject test-only speed / encoder hooks into an archived Mock HAL build."""

import ctypes as ct

from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35
from controller32 import Candidate
from run import source


BASE41 = "039fb791c6db50da17d9bd0d667920b8052934ef"


def map_candidate(name):
    return Candidate(name,"map_speed",("41",MODES35.index("U-TURN"),0,0))


def build41(output):
    main=source(BASE41,"Src/main.c")
    original="command=hybrid35(&local35,&adaptive_state,&hybrid_profile35,raw,now,&race_action35);"
    replacements={
        original: """{
            Hybrid35 local_profile41=hybrid_profile35;
            if (map41.middle>=-399 && map41.middle<=0) local_profile41.pace.middle=map41.middle;
            command=hybrid35(&local35,&adaptive_state,&local_profile41,raw,now,&race_action35);
        }""",
        "        drive(command.left, command.right);":
            "        command=map_drive41(command,raw,now,race_action35);\n        drive(command.left, command.right);",
        # Only this host variant samples wheel counters in U-TURN.
        "if (encoder_mode35(run_settings.mode)) {":
            "if (encoder_mode35(run_settings.mode) || run_settings.mode==F35_U) {",
    }
    for key,value in replacements.items():
        if main.count(key)!=(2 if key.startswith("if (encoder_mode") else 1):
            raise RuntimeError(f"Mock HAL hook no longer matches {key}")
        main=main.replace(key,value)
    headers=(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h")
    return build_controller(output,BASE41,"41",headers,tuner=False,
                            adapter_name="controller41_host.c",main_override=main)


class Controller41(Controller35):
    def __enter__(self):
        super().__enter__()
        self.limit=self.library.sim_map41
        self.limit.argtypes=(ct.c_int,ct.c_int,ct.c_int)
        self.limit.restype=None
        self.action=self.library.sim_map_action41
        self.action.restype=ct.c_uint
        self.read_odometry=self.library.sim_odom41
        self.read_odometry.argtypes=(ct.POINTER(ct.c_int32),)
        self.read_odometry.restype=None
        self.positions=(ct.c_int32*2)()
        self.oracle=self.library.sim_oracle41
        self.oracle.argtypes=(ct.c_int,ct.c_int,ct.c_int)
        self.oracle.restype=None
        self.oracle(0,0,0)
        self.limit(-1,0,-1000)
        return self

    def calibrate(self, counts):
        calibrate=self.library.sim_calibrate41
        calibrate.argtypes=(ct.POINTER(ct.c_int32),)
        if not calibrate((ct.c_int32*4)(*counts)):
            raise ValueError("1m synthetic calibration was rejected")

    def odometry(self):
        self.read_odometry(self.positions)
        return tuple(self.positions)

    def __exit__(self,*exc):
        del self.limit,self.action,self.read_odometry,self.oracle
        super().__exit__(*exc)
