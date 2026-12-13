"""Pinned C policies and a shared 37 motor/finish execution route."""

import ctypes as ct
from dataclasses import dataclass,replace
import json
from pathlib import Path
import subprocess

from calibration36 import legacy as legacy36
from controller import COMMITS, ROOT, TESTS, build_libraries, compiler
from controller32 import Candidate
from controller33 import build33
from controller34 import ENC34_HEADERS, build_controller
from controller35 import Controller35, MODES35, RaceSample35, SAFE35
from controller38 import BASE_PROFILE, FIELDS as ENTRY_FIELDS
from controller41 import BASE41
from controller42 import params42
from run import git, source
from study42 import designs


BASE="c859833327046270965f92d7eddd61b7e9df1abc"
TURN="aa18c22f5e6decd6395bc8f8fe24cd25c04bfd97"
WORK=ROOT/"tests/out/revival43"
OUT=ROOT/"results/revival43"
PD,FORWARD,APPROACH,EXIT,COURSE=range(1,6)
ENTRY_OFF=tuple(BASE_PROFILE[k] for k in ENTRY_FIELDS)+(0,)
EXPERIMENT_OFF=(0,8,0,0,0,0,0,0,0,0,0)
TURN_FIELDS=("start","hold_ms","mask","break_rule","opposite_ms","release","distance_mm","state_machine","confirm_ms",
             "center_ms","maximum_ms","profile","course")
LEGACY_COMMITS=COMMITS|{
    "01":"be0496cc97f02497e5bcdd0501c8ee56bb98d5af",
    "02":"581903d331f4820df00b1160cde1aeda8793c8f2",
    "06":"971eed4610d1240d7925876daa314490d32ad133",
    "11":"6db36815355f47e5cab9fd95d43aefed1cb408b9",
    "13":"5d1cf02a8d0c9bb58dc663bc838090277d5a0c1f",
    "16":"4bc56aa36be6443fbc1fd060ded1ce24a792353a",
    "17":"e93c27b7dc161d2d2462e21b7e508cf629834d9c",
    "18":"eed63c112b29a52447a825241270288e6e659caf",
    "19":"318890bbd63a515648942e2e5cf4ab39ff31369d",
    "20":"20e1ae99b3425e9a3b0ba181083e7cbe462386d0",
    "21":"61c7801e5f02034de06bd477a39c1a306b42b557",
    "23":"4b9d546125bafad69dbad2c6b6880a8caa3f3d26",
}


@dataclass(frozen=True)
class Policy:
    name: str
    family: str="reference"
    board: str="U-TURN"
    steer42: tuple=params42()
    entry38: tuple=ENTRY_OFF
    turn: tuple=(0,)*13
    experiment: tuple=EXPERIMENT_OFF
    legacy: str=""
    legacy_mode: int=0
    original: bool=False
    ancestor: str=""

    @property
    def candidate(self):
        if self.original: return Candidate(self.name,"historical",self.legacy_selection)
        return Candidate(self.name,self.family,("revival",MODES35.index(self.board),0,0))

    @property
    def legacy_selection(self):
        return (self.legacy,self.legacy_mode,1 if self.legacy=="30" else 0,0)


def restore(row):
    p=row.copy()
    for key in ("steer42","entry38","turn","experiment"):
        if key in p: p[key]=tuple(p[key])
    return Policy(**p)


def exp(kind,period=8,kp=0,kd=0,smoothing=0,floor=0,limit=0,distance=0,style=0,cap=0,dwell=0):
    return (kind,period,kp,kd,smoothing,floor,limit,distance,style,cap,dwell)


def entry(**kwargs):
    return tuple((BASE_PROFILE|kwargs)[k] for k in ENTRY_FIELDS)+(1,)


ARCHIVE=tuple(Policy(label,"G",legacy=key,legacy_mode=mode,ancestor=key) for label,key,mode in (
    ("01-launch","01-default",0),("02-ramp","02-default",0),("05-map","05-default",0),
    ("06-rolling","06-default",0),("11-progressive","11-default",0),("13-exit","13-default",0),
    ("16-sprint","16-default",0),("17-early-pivot","17-default",0),("18-sensor-pivot","18-default",0),
    ("19-fast-response","19-default",0),("20-corner-carry","20-default",0),("21-max-response","21-default",0),
    ("22-map-PD","22-FIELD_MAP_05",0),("22-purple","22-FIELD_MAX_21",0),
    ("22-yellow-carry","22-FIELD_CARRY_20",0),("22-white-adaptive","22-FIELD_ADAPTIVE_CURVE",0),
    ("FORWARD_PD-22","22-FIELD_FORWARD_PD",0),("23-purple-relay","23-FIELD_PURPLE_RELAY",0),
    ("29-BD2","29",3),("29-BD4","29",4),("29-BD6","29",5),("30-combined","30",5),
    ("SAFE05","33-safe",0),))


PRIOR={p.name:p.tuning for p in designs()}
REF=tuple(Policy(mode,board=mode) for mode in ("BC300","BC399","U-TURN","ENC-L","ADAPTIVE","TREND","MAP-U","ENC"))
D_RATE=Policy("D-rate-trend",steer42=PRIOR["D-rate-trend"],ancestor="42 D rate-trend")
REF=(*REF,D_RATE)


def turn_parameters():
    data=json.loads(git("show",f"{TURN}:results/turn43/frozen.json"))
    return {r["name"]:tuple(r["setup"][k] for k in TURN_FIELDS) for r in data["all_development_setups"]}


def policies():
    turn=turn_parameters()
    return (*REF,*ARCHIVE,
        *(Policy(n,"A",steer42=PRIOR[n],ancestor="42") for n in ("C-P8","C-PD10","C-PD-strong-only-reverse")),
        Policy("A-time-normalized", "A",experiment=exp(PD,8,25,22,0,-170,135,style=2,dwell=10)),
        Policy("A-filtered-slope", "A",experiment=exp(PD,8,25,24,5,-170,135,style=2,dwell=10)),
        Policy("A-residual", "A",experiment=exp(PD,8,10,14,5,-210,90,style=3,dwell=10)),
        Policy("A-rate-center", "A",steer42=D_RATE.steer42,experiment=exp(PD,8,0,18,5,0,80,style=15)),
        Policy("B-positive80", "B",experiment=exp(FORWARD,floor=80)),
        Policy("B-zero-inside", "B",experiment=exp(FORWARD,floor=0)),
        Policy("B-strong-reverse", "B",experiment=exp(FORWARD,floor=0,style=1,dwell=18)),
        Policy("B-outside-boost", "B",experiment=exp(FORWARD,floor=0,style=2,limit=53)),
        Policy("B-wheel-diff", "B",experiment=exp(FORWARD,floor=0,style=3,limit=470)),
        Policy("38-time430", "C",entry38=entry(first=2,start_limit=430,start_cap=280),ancestor="38 time-430"),
        Policy("38-odometry415", "C",entry38=entry(first=3,start_limit=415,start_cap=280),ancestor="38 odometry-415"),
        Policy("38-trend-turn", "A",entry38=entry(trend=2),ancestor="38 trend-turn"),
        Policy("38-trend-brake", "C",entry38=entry(trend=1),ancestor="38 trend-brake"),
        Policy("38-trend-settle", "C",entry38=entry(trend=8),ancestor="38 trend-settle"),
        Policy("C-motion-brake", "C",experiment=exp(APPROACH,distance=461,style=1,cap=290,dwell=135)),
        Policy("C-odometry-lead", "C",experiment=exp(APPROACH,distance=461,style=2,limit=36,dwell=100)),
        Policy("C-brake-lead", "C",experiment=exp(APPROACH,distance=461,style=3,cap=290,limit=36,dwell=135)),
        Policy("B-decay100", "D",steer42=PRIOR["B-decay100"],ancestor="42"),
        *(Policy(n,"D",turn=turn[n],ancestor="43-TURN") for n in ("A-encoder-010","B-opp-persist","C-distance32",
                                                                    "F-closed-strength","D-anticipate")),
        Policy("D-hold-IR30", "D",turn=turn["A-ir-030"],ancestor="43-TURN"),
        Policy("E-center-now", "E",experiment=exp(EXIT,limit=72,cap=389)),
        Policy("E-center-stable", "E",experiment=exp(EXIT,limit=72,cap=389,dwell=55)),
        Policy("E-ramp", "E",experiment=exp(EXIT,limit=64,cap=389,dwell=23,style=1)),
        Policy("E-low-diff", "E",experiment=exp(EXIT,distance=160,limit=68,cap=389,dwell=22,style=2)),
        Policy("E-inner-recover", "E",experiment=exp(EXIT,distance=235,limit=75,cap=389,dwell=22,style=3)),
        Policy("F-course-time", "F",experiment=exp(COURSE,distance=430,cap=305,limit=41)),
        Policy("F-course-odom", "F",experiment=exp(COURSE,distance=220,cap=305,limit=41,style=1)),
        Policy("F-course-landmark", "F",experiment=exp(COURSE,distance=200,cap=305,limit=41,style=2)),
        Policy("F-upper-home", "F",steer42=D_RATE.steer42,experiment=exp(COURSE,distance=200,cap=289,limit=34,style=3)))


def retunes(p):
    values=[]
    if p.legacy:
        values=[replace(p,experiment=exp(0,cap=cap)) for cap in (325,360)]
    elif p.entry38[-1]:
        f=dict(zip(ENTRY_FIELDS,p.entry38))
        levels=((-75,265),(75,302))
        low,high=((320,590) if f["first"]==2 else (285,480))
        values=[replace(p,entry38=entry(**(f|dict(start_limit=max(low,min(high,f["start_limit"]+delta)),start_cap=cap))))
                for delta,cap in levels] if f["first"] in (2,3) else [replace(p,entry38=entry(**(f|dict(low=cap)))) for cap in (288,310)]
    elif p.turn[1]:
        levels=(max(5,p.turn[1]//2),min(80,p.turn[1]+22))
        values=[replace(p,turn=(p.turn[0],ms,*p.turn[2:])) for ms in levels]
    elif p.experiment[0]:
        a=list(p.experiment)
        index={PD:3,FORWARD:5,APPROACH:9,EXIT:10,COURSE:9}[a[0]]
        variants={PD:(max(0,a[index]//2),a[index]+11),FORWARD:(0 if a[index]>=60 else 60,105),
                  APPROACH:(268,310),EXIT:(max(4,a[index]//2),a[index]+30),COURSE:(266,322)}[a[0]]
        for x in variants:
            b=a.copy(); b[index]=x
            if a[0]==APPROACH and not a[8]&1: b[6]=26 if x==268 else 74
            if a[0]==FORWARD and a[8]==3: b[6]=340 if x==variants[0] else 560
            values.append(replace(p,experiment=tuple(b)))
    elif p.steer42!=params42():
        if p.steer42[5]:
            for n in (32,60):
                a=list(p.steer42); a[6]=n
                values.append(replace(p,steer42=tuple(a)))
        else:
            for n in (1,9):
                a=list(p.steer42); a[3]=n
                values.append(replace(p,steer42=tuple(a)))
    return [replace(v,name=f"{p.name}~{i+1}",ancestor=p.name) for i,v in enumerate(values) if v!=p]


def archives():
    refs=git("for-each-ref","--format=%(refname:short) %(objectname)","refs/remotes/origin","refs/heads").decode().splitlines()
    return {ref.removeprefix("origin/").split("/")[1].split("-")[0]:(ref.removeprefix("origin/"),sha) for ref,sha in
            (r.split() for r in refs) if ref.removeprefix("origin/").startswith("pyj-exp/") and ref.removeprefix("origin/").split("/")[1][:2]!="43"}


def build(work=WORK):
    work.mkdir(parents=True,exist_ok=True)
    target=work/"host"/"revival"
    target.mkdir(parents=True,exist_ok=True)
    (target/"turn_commitment.h").write_bytes(git("show",f"{TURN}:simulator/turn43/steering.h"))
    main=source(BASE41,"Src/main.c")
    hooks={
        "        start_run(now);":"        start_run(now);\n        restart43(now);",
        "if (encoder_mode35(run_settings.mode)) {":"if (encoder_mode35(run_settings.mode) || observe43) {",
        "            command=hybrid35(&local35,&adaptive_state,&hybrid_profile35,raw,now,&race_action35);":
          """            command=use38 ? corner38(&state38,&local35,&adaptive_state,&hybrid_profile35,&tuning38,&wheel34,
                           calibrated34(&calibration34),raw,now,run_started_at,&race_action35) :
                           hybrid35(&local35,&adaptive_state,&hybrid_profile35,raw,now,&race_action35);""",
        "        drive(command.left, command.right);":"""        bool measured=calibrated34(&calibration34);
        if (experiment43.kind==REV_COURSE && experiment43.style>=2)
            course_read34(&estimate43,&encoder_profile34,&wheel34,measured,raw,now);
        command=revival43(command,raw,now,&local35,&wheel34,measured,requested_left,requested_right,applied_left34,applied_right34);
        drive(command.left, command.right);""",
    }
    for k,v in hooks.items():
        assert main.count(k)==(2 if k.startswith("if (encoder_mode") else 1),k
        main=main.replace(k,v)
    lib=build_controller(work/"host",BASE41,"revival",(*ENC34_HEADERS,"field34.h","steering35.h","tuning35.h","corner38.h"),
                         tuner=False,adapter_name="controller43_revival_host.c",main_override=main)
    labels=sorted({p.legacy for p in ARCHIVE if "-" in p.legacy and p.legacy!="33-safe"})
    previous=legacy36.LEGACY_EXTRAS
    try:
        legacy36.LEGACY_EXTRAS=previous|{"13":("exit_feedback",)}
        old=legacy36.build_legacy(work/"original",LEGACY_COMMITS,labels,jobs=1)
    finally:
        legacy36.LEGACY_EXTRAS=previous
    attach_legacy_counter(old["13-default"])
    return {**lib,**old,**build_libraries(work/"later"),**build33(work/"safe",SAFE35)}


def attach_legacy_counter(target):
    # Branch 13 reads TIM2..5 through HAL. Add only the mock register setter
    # so its exit feedback sees the same wheel sequence as the other policies.
    c=target.with_name("adapter.c")
    src=c.read_text(encoding="utf-8")+"""
SIM_EXPORT void sim_old_counts(const uint16_t *v) {
    htim2.counter=v[0]; htim3.counter=v[1]; htim4.counter=v[2]; htim5.counter=v[3];
}
"""
    c.write_text(src,encoding="utf-8",newline="\n")
    tool,env=compiler()
    if Path(tool).stem.lower()=="cl":
        command=[tool,"/nologo","/LD","/O2","/std:c11","/utf-8",f"/I{TESTS}",str(c),f"/Fe:{target}"]
    else:
        command=[tool,"-shared","-fPIC","-O2","-std=gnu11",f"-I{TESTS}",str(c),"-o",str(target)]
    subprocess.run(command,cwd=c.parent,env=env,check=True)


class SampleRevival(RaceSample35):
    _fields_=[(n,ct.c_int) for n in ("intervention","derivative","encoder_trusted","differential","estimated_mm","estimated_phase")]


def fn(dll,name,args,result=None):
    c=getattr(dll,name); c.argtypes=args; c.restype=result
    return c


class ControllerRevival(Controller35):
    def __enter__(self):
        super().__enter__()
        self.encoder_c=fn(self.library,"sim_revival_step",(ct.c_uint32,ct.c_uint,ct.c_uint,ct.c_int,ct.POINTER(ct.c_uint16),ct.POINTER(SampleRevival)))
        self.setup=fn(self.library,"sim_revival_setup",(ct.POINTER(ct.c_int),)*4)
        self.meter=fn(self.library,"sim_revival_meter",(ct.POINTER(ct.c_int32),),ct.c_int)
        self.external=fn(self.library,"sim_revival_override",(ct.c_int,)*3)
        self.sample=SampleRevival()
        self.pointer=ct.byref(self.sample)
        return self

    def configure(self,p):
        self.setup(*[(ct.c_int*len(a))(*a) for a in (p.steer42,p.entry38,p.turn,p.experiment)])

    def calibrate(self,meter):
        if not self.meter((ct.c_int32*4)(*meter)):
            raise ValueError("Rejected four-wheel calibration fixture")

    def __exit__(self,*args):
        del self.setup,self.meter,self.external
        super().__exit__(*args)
