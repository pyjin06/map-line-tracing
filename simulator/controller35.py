"""Expose control state from the same archived STM32 main loop used on track."""

import ctypes as ct

from controller32 import Candidate
from controller33 import FIELDS, live
from controller34 import Controller34, EncoderSample, MODES34, ENC34_HEADERS, build_controller

BASE35 = "ca20796cf6abae6cf958711afc3e20845f63cc9e"
SAFE35 = "bf7346ef65538b499980b0e4562d0c0b97b1d5c1"
MODES35 = (*MODES34,"U-TURN","ENC-L")
FIELD_MENU35 = ("BC300","ABC","AC","U-TURN","ENC-L","ENC","ADAPTIVE","BC399")
FIELDS35 = (*FIELDS,"features","confirm_ms","hold_ms_h","entry_ms","turn_ms","exit_ms","recovery_ms",
            "speed_mm_s","release_mm")


def board35(name, finish=0):
    if name=="SAFE05":
        return live(name,finish)
    return Candidate(name,"field",("35",MODES35.index(name),0,finish))


def tuned35(name,p,*,finish=0):
    mode="ENC-L" if p["features"]&4 else "U-TURN"
    selection=("35-tune",MODES35.index(mode),0,finish)
    return Candidate(name,"hybrid",selection,tuple(p[key] for key in FIELDS35))


def build35(output,commit=None,*,tuner=False):
    headers=(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h")
    return build_controller(output,commit,"35",headers,tuner=tuner,adapter_name="controller35_host.c")


class RaceSample35(EncoderSample):
    _fields_=[(name,ct.c_int) for name in (
        "history", "stable_cap", "center_ms", "local_state", "local_side", "local_action", "local_entries",
        "hold_ms", "brake_ms", "assist_ms", "local_ms", "race_page", "map_anchor_mm", "odom_anchor_mm",
    )]


class Controller35(Controller34):
    def __init__(self,libraries,label,*,selection,tuning=None):
        self.hybrid_tuning=tuning if selection[0] in ("35-tune","35-twin") else None
        super().__init__(libraries,label,selection=selection,tuning=None if self.hybrid_tuning else tuning)

    def __enter__(self):
        super().__enter__()
        if self.hybrid_tuning is not None:
            config=self.library.sim_configure35
            config.argtypes=(ct.POINTER(ct.c_int),)
            config.restype=None
            config((ct.c_int*len(self.hybrid_tuning))(*self.hybrid_tuning))
        self.encoder_c=self.library.sim_race_step
        self.encoder_c.argtypes=(ct.c_uint32,ct.c_uint,ct.c_uint,ct.c_int,
                                 ct.POINTER(ct.c_uint16),ct.POINTER(RaceSample35))
        self.encoder_c.restype=None
        self.sample=RaceSample35()
        self.pointer=ct.byref(self.sample)
        return self
