"""Build and use the same host estimator for replay and closed-loop trials."""

import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import os
import subprocess

import numpy as np

from controller import ROOT
from controller32 import Candidate
from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35, RaceSample35
from controller41 import BASE41
from controller42 import params42
from map_speed41 import curvature, gaussian_periodic
from run import compiler, source


BASE="c859833327046270965f92d7eddd61b7e9df1abc"
WORK=ROOT/"tests/out/loc43"
OUT=ROOT/"results/loc43"
DR, DAMPED, MATCH, SIGMA, PARTICLE, ROUTE=range(6)
OK, BAD_ENCODER, AMBIGUOUS, MISMATCH, JUMP, OFF, ORDER, RESAMPLED, LANDMARK=(1<<i for i in range(9))


@dataclass(frozen=True)
class Model:
    name: str
    method: int
    period: int=16
    count: int=0
    history: int=1
    landmarks: int=0
    compact: int=0
    mpp: float=.00075
    track_width: float=.105
    turn_eff: float=.74
    slip: float=.20
    yaw_tau: float=.018
    front: float=.048
    pitch: float=.015
    radius: float=.0022
    prior_s: float=12.
    initial_bias_s: float=0.
    initial_e: float=0.
    initial_h: float=0.
    alternative_s: float=0.
    miss_limit: float=.44
    seed: int=432078


class Config(ct.Structure):
    _fields_=[(k,ct.c_int) for k in ("method","period","count","history","landmarks","compact")]+[
        (k,ct.c_float) for k in ("mpp","track_width","turn_eff","slip","yaw_tau","front","pitch","radius",
                                 "initial_s","initial_e","initial_h","prior_s","seed_phase","miss_limit")]+[("seed",ct.c_uint32)]


class Frame(ct.Structure):
    _fields_=[("ms",ct.c_uint32),("counters",ct.c_uint16*4),
              *((k,ct.c_int16) for k in ("req_left","req_right","pwm_left","pwm_right")),
              ("ir",ct.c_uint8),("padding",ct.c_uint8*3)]


class Fix(ct.Structure):
    _fields_=[("ms",ct.c_uint32),("flags",ct.c_uint32),*((k,ct.c_float) for k in (
              "s","e","h","x","y","yaw","v","diff","left","right","sigma_s","sigma_e","sigma_h","lower","upper",
              "confidence","mismatch","ess","alternative","odo_s")),
              *((k,ct.c_uint32) for k in ("updates","probes","draws","faults","resamples","landmarks"))]


class Map(ct.Structure):
    _fields_=[("line",ct.c_void_p),("rows",ct.c_void_p),("runs",ct.c_void_p),("landmarks",ct.c_void_p),
              ("directions",ct.c_void_p),*((k,ct.c_int) for k in ("width","height","nodes","marks")),
              ("length",ct.c_float),("step",ct.c_float),("tape_width",ct.c_float)]


MARKS=((668,-1),(1045,-1),(1570,1),(2180,1),(2440,-1),(2805,1),(3260,-1),(3545,-1))


class PackedMap:
    def __init__(self,track):
        line=track.line
        count=round(line.length/8)
        step=line.length/count
        s=np.arange(count)*step
        xy=np.column_stack([np.interp(s,np.append(line.s,line.length),np.append(a,a[0])) for a in (line.x,line.y)])
        smoothed=gaussian_periodic(xy,1.4)
        tangent=np.roll(smoothed,-2,axis=0)-np.roll(smoothed,2,axis=0)
        self.line=np.rint(np.column_stack((xy*10,np.arctan2(tangent[:,1],tangent[:,0])*10000,
                                          curvature(xy,16.,step)*100000))).astype(np.int16).copy(order="C")
        data=np.frombuffer(track.sensor.data,dtype=np.uint8).reshape(track.size[::-1])==255
        offsets=[0]
        runs=[]
        for row in data:
            runs.extend(np.flatnonzero(np.diff(np.r_[False,row,False])).tolist())
            offsets.append(len(runs))
        if len(runs)>=65536:
            raise ValueError("Mask does not fit 16-bit span offsets")
        self.rows=np.array(offsets,np.uint16)
        self.runs=np.array(runs,np.uint16)
        self.landmarks=np.array([a for a,_ in MARKS],np.float32)
        self.signs=np.array([s for _,s in MARKS],np.int8)
        self.cmap=Map(*[a.ctypes.data for a in (self.line,self.rows,self.runs,self.landmarks,self.signs)],*track.size,
                      count,len(MARKS),line.length,step,track.start.tape_px)

    def sizes(self):
        path=self.line.nbytes+self.landmarks.nbytes+self.signs.nbytes
        rle=self.rows.nbytes+self.runs.nbytes
        return dict(nodes=len(self.line),row_span_indices=len(self.runs),path_only_bytes=path,mask_span_bytes=rle,
                    full_with_mask_bytes=path+rle,uncompressed_mask_bytes=self.cmap.width*self.cmap.height,
                    one_bit_mask_bytes=(self.cmap.width*self.cmap.height+7)//8)


def native_cfg(p):
    return Config(p.method,p.period,p.count,p.history,p.landmarks,p.compact,p.mpp,p.track_width,p.turn_eff,p.slip,p.yaw_tau,
                  p.front,p.pitch,p.radius,-p.front/p.mpp+p.initial_bias_s,p.initial_e,p.initial_h,p.prior_s,
                  p.alternative_s,p.miss_limit,p.seed)


def function(dll,name,args,result=None):
    fn=getattr(dll,name)
    fn.argtypes=args
    fn.restype=result
    return fn


@lru_cache(maxsize=2)
def native(path):
    dll=ct.CDLL(str(path))
    function(dll,"loc43_bytes",(ct.c_uint,),ct.c_size_t)
    function(dll,"loc43_init",(ct.c_void_p,ct.POINTER(Map),ct.POINTER(Config),ct.POINTER(ct.c_int32)),ct.c_int)
    function(dll,"loc43_step",(ct.c_void_p,ct.POINTER(Frame),ct.POINTER(Fix)),ct.c_int)
    function(dll,"loc43_batch",(ct.c_void_p,ct.c_void_p,ct.c_size_t,ct.c_void_p),ct.c_size_t)
    return dll


FRAME_TYPE=np.dtype(Frame)
FIX_TYPE=np.dtype(Fix)


class Estimator:
    def __init__(self,lib,track_map,model,meter):
        self.lib=native(lib)
        self.track_map=track_map
        self.model=model
        self.memory=ct.create_string_buffer(self.lib.loc43_bytes(model.count))
        calibration=(ct.c_int32*4)(*meter) if meter is not None else None
        if not self.lib.loc43_init(self.memory,ct.byref(track_map.cmap),ct.byref(native_cfg(model)),calibration):
            raise ValueError((model,"Invalid estimator inputs"))
        self.frame=Frame()
        self.fix=Fix()

    def step(self,tick,ir,counts,last):
        x=self.frame
        x.ms,x.ir=tick,ir
        x.counters[:]=counts
        x.req_left,x.req_right,x.pwm_left,x.pwm_right=last
        return bool(self.lib.loc43_step(self.memory,ct.byref(x),ct.byref(self.fix)))

    def batch(self,frames):
        out=np.empty(len(frames)//self.model.period+2,dtype=FIX_TYPE)
        frames=np.ascontiguousarray(frames,dtype=FRAME_TYPE)
        n=self.lib.loc43_batch(self.memory,frames.ctypes.data,len(frames),out.ctypes.data)
        return out[:n]


def build_estimator(path):
    path.mkdir(parents=True,exist_ok=True)
    compiler_path,env=compiler()
    src=Path(__file__).with_name("native.c")
    if Path(compiler_path).stem.lower()=="cl":
        target=path/"estimator.dll"
        cmd=[compiler_path,"/nologo","/LD","/O2","/std:c11",f"/I{ROOT/'Inc'}",str(src),f"/Fe:{target}"]
    else:
        target=path/("estimator.dll" if os.name=="nt" else "estimator.so")
        cmd=[compiler_path,"-shared","-fPIC","-O3","-std=c11",f"-I{ROOT/'Inc'}",str(src),"-lm","-o",str(target)]
    subprocess.run(cmd,cwd=path,env=env,check=True)
    return target


def build_host(path):
    main=source(BASE41,"Src/main.c")
    hooks={
        "        start_run(now);":"        start_run(now);\n        course_reset34(&shadow_course43,now);\n        live42=(Steering42){0};\n        flags42=change43=0;",
        "if (encoder_mode35(run_settings.mode)) {":"if (encoder_mode35(run_settings.mode) || watch43 || (setup42.encoder && run_settings.mode==F35_U)) {",
        "        drive(command.left, command.right);":"""        bool loc_calibrated=calibrated34(&calibration34);
        if (watch43) course_read34(&shadow_course43,&encoder_profile34,&wheel34,loc_calibrated,raw,now);
        if (run_settings.mode==F35_U) command=steering42(&live42,&setup42,command,&local35,&wheel34,loc_calibrated,raw,now,&flags42);
        command=assist43(command,raw);
        drive(command.left, command.right);""",
    }
    for k,v in hooks.items():
        assert main.count(k)==(2 if k.startswith("if (encoder_mode") else 1),k
        main=main.replace(k,v)
    return build_controller(path,BASE41,"loc43",(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h"),
                            tuner=False,adapter_name="controller43_loc_host.c",main_override=main)


class LocRaceSample(RaceSample35):
    _fields_=[(k,ct.c_int) for k in ("old_s_mm","uncertainty_mm","raw_mm","old_phase","old_lost","trusted","changed")]


class ControllerLoc(Controller35):
    def __enter__(self):
        super().__enter__()
        self.encoder_c=function(self.library,"sim_loc_step43",(ct.c_uint32,ct.c_uint,ct.c_uint,ct.c_int,
                                ct.POINTER(ct.c_uint16),ct.POINTER(LocRaceSample)))
        self.config=function(self.library,"sim_loc_config43",(ct.POINTER(ct.c_int),ct.c_int))
        self.calibration=function(self.library,"sim_loc_calibrate43",(ct.POINTER(ct.c_int32),),ct.c_int)
        self.override=function(self.library,"sim_loc_override43",(ct.c_int,)*6)
        self.sample=LocRaceSample()
        self.pointer=ct.byref(self.sample)
        return self

    def configure(self,with_trend,observe=True):
        params=params42(encoder=2 if with_trend else 0)
        self.config((ct.c_int*len(params))(*params),int(observe))

    def calibrate(self,meter):
        if not self.calibration((ct.c_int32*4)(*meter)):
            raise ValueError("Invalid 1m calibration in observation fixture")

    def __exit__(self,*args):
        del self.config,self.calibration,self.override
        super().__exit__(*args)


def candidate(name,board):
    return Candidate(name,"localization",("loc43",MODES35.index(board),0,0))
