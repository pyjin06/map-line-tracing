"""Mock HAL bridge for the original 37 drive / finish and live-input features."""

import ctypes as ct

import numpy as np

from controller32 import Candidate
from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35
from controller41 import BASE41
from run import source

FRAMES, FIELDS, LOCAL = 32, 29, 25
MODES = {"pair":0,"arc":1,"residual":2,"mixed":3}


class Layer(ct.Structure):
    _fields_=[("inputs",ct.c_uint16),("outputs",ct.c_uint16),("bits",ct.c_uint8),
              ("multiplier_q24",ct.c_int32),("weights",ct.c_void_p),("bias",ct.POINTER(ct.c_int64))]


class Network(ct.Structure):
    _fields_=[("inputs",ct.c_uint16),("layers",ct.c_uint16),("feature_indices",ct.POINTER(ct.c_uint16)),
              ("layer",ct.POINTER(Layer))]


def candidate(name):
    return Candidate(name,"learning43",("43-ai",MODES35.index("U-TURN"),0,0))


def build(output):
    original=source(BASE41,"Src/main.c")
    count_hook="if (encoder_mode35(run_settings.mode)) {"
    drive_hook="        drive(command.left, command.right);"
    assert original.count(count_hook)==2 and original.count(drive_hook)==1
    loop=original.replace(count_hook,"if (encoder_mode35(run_settings.mode) || run_settings.mode==F35_U) {")
    loop=loop.replace(drive_hook,"        if (run_settings.mode==F35_U)\n"
                      "            command=overlay43(command,raw,calibrated34(&calibration34),&wheel34);\n"+drive_hook)
    return build_controller(output,BASE41,"43-ai",(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h"),
                            tuner=False,adapter_name="controller43_ai_host.c",main_override=loop)


def function(lib,name,args,result=None):
    f=getattr(lib,name)
    f.argtypes=args
    f.restype=result
    return f


class ControllerAI(Controller35):
    def __enter__(self):
        super().__enter__()
        lib=self.library
        integer=ct.c_int
        self.select=function(lib,"sim_ai_select",(integer,)*4)
        self.calibrate_c=function(lib,"sim_ai_calibrate",(ct.POINTER(ct.c_int32),),integer)
        self.configure_model=function(lib,"sim_ai_model",(ct.POINTER(Network),))
        self.record_c=function(lib,"sim_ai_record",(ct.c_uint32,ct.c_uint,integer,ct.POINTER(ct.c_int8)))
        self.command_c=function(lib,"sim_ai_command",(integer,)*4)
        self.feedback_c=function(lib,"sim_ai_feedback",(ct.POINTER(ct.c_int32),),ct.c_uint)
        self.test_c=function(lib,"sim_ai_test",(ct.POINTER(Network),ct.POINTER(ct.c_int8),ct.POINTER(ct.c_int16)),integer)
        self.restart=function(lib,"sim_ai_restart",())
        self.ram=function(lib,"sim_ai_ram",(),ct.c_uint)
        self.records=(ct.c_int8*(FRAMES*FIELDS))()
        self.view=np.ctypeslib.as_array(self.records).reshape(FRAMES,FIELDS)
        self.feedback=(ct.c_int32*4)()
        return self

    def calibrate(self,counts):
        return bool(self.calibrate_c((ct.c_int32*4)(*counts)))

    def record(self,tick,ir,due,read):
        self.record_c(tick,ir,int(due),self.records if read else None)
        return self.view if read else None

    def set_command(self,values,*,teacher=False):
        if values is None:
            self.command_c(0,0,0,0)
        else:
            self.command_c(1,int(values[0]),int(values[1]),int(teacher))

    def result(self):
        flags=self.feedback_c(self.feedback)
        return flags,tuple(self.feedback)

    def __exit__(self,*err):
        for name in ("select","calibrate_c","configure_model","record_c","command_c","feedback_c","test_c","restart","ram"):
            delattr(self,name)
        super().__exit__(*err)
