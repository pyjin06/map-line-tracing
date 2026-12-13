"""Concrete ambiguities built with only the existing track and optical model."""

from collections import defaultdict
from dataclasses import replace
import hashlib
import math
import subprocess

import numpy as np

from encoder_model34 import WheelModel34
from handoff41 import json_out, read_csv
from simulate import write_csv
from track import Track
from vehicle import Vehicle

from .bridge import ROOT
from .cases import CAR, WHEELS


def position(track,s):
    p=track.line
    x,y=(float(np.interp(s,p.s,a)) for a in (p.x,p.y))
    dx,dy=(float(np.diff(np.interp([s-8,s+8],p.s,a))[0]) for a in (p.x,p.y))
    return x,y,math.atan2(dy,dx)


def construct(out):
    track=Track(ROOT/"track_model")
    cfg=replace(CAR,flip_probability=0.)
    encoder=replace(WHEELS,noise_probability=0.,missed_probability=0.)
    signatures=defaultdict(list)
    for s in range(85,485,12):
        v=Vehicle(cfg,track.start)
        v.x,v.y,v.h=position(track,s)
        v.vl=v.vr=cfg.top_speed_m_s*(300-cfg.pwm_deadband)/(399-cfg.pwm_deadband)
        wheel=WheelModel34(encoder)
        seq=[]
        for tick in range(145):
            raw,_,_=v.infrared(track.sensor,tick)
            seq.append((raw,*wheel.counts,300,300,300,300))
            v.step(300,300)
            wheel.advance(v.vl,v.vr,v.dt,tick)
        signatures[tuple(seq)].append(s)
    data,loc=max(signatures.items(),key=lambda x:x[1][-1]-x[1][0])
    first,last=loc[0],loc[-1]
    assert last-first>100
    straight=[]
    for t,values in enumerate(data):
        ir,a,b,c,d,rl,rr,pl,pr=values
        straight.append(dict(tick=t,ir=f"{ir:04b}",cnt2=a,cnt3=b,cnt4=c,cnt5=d,
                   req_left=rl,req_right=rr,pwm_left=pl,pwm_right=pr,initial_s_a_px=first,initial_s_b_px=last))
    write_csv(out/"indistinguishable_straight.csv",straight)
    pairs=[]
    for section,a,b in (("upper_u",2765,3020),("return",3860,4260)):
        car=Vehicle(cfg,track.start)
        for s in range(a,b,4):
            sx,sy,car.h=position(track,s)
            car.x=sx-car.fore*math.cos(car.h)
            car.y=sy-car.fore*math.sin(car.h)
            ir,(sx,sy),_=car.infrared(track.sensor,0)
            if ir: pairs.append((section,s,ir,sx,sy,car.h))
    matching=[(a,b) for a in pairs for b in pairs if a[0]=="upper_u" and b[0]=="return" and a[2]==b[2]]
    a,b=min(matching,key=lambda ab:math.hypot(ab[0][3]-ab[1][3],ab[0][4]-ab[1][4]))
    json_out(out/"observability.json",dict(straight=dict(ms=len(straight)-1,initial_progress_px=[first,last],
        indistinguishable_separation_px=last-first,ir_patterns=sorted(set(r["ir"] for r in straight)),
        minimum_worst_error_for_equal_prior_px=(last-first)/2,sha256=hashlib.sha256(repr(data).encode()).hexdigest()),
        alias=dict(ir=f"{a[2]:04b}",ordered_separation_px=b[1]-a[1],world_sensor_separation_px=math.hypot(a[3]-b[3],a[4]-b[4]),
          observations=[dict(zone=r[0],sensor_path_s=r[1],sensor_x=r[3],sensor_y=r[4],heading_deg=math.degrees(r[5])) for r in (a,b)])))


def references(out):
    files=[("30","pyj-exp/30-course-aware","Inc/course_control.h"),
           ("34","HEAD","Inc/course34.h"),("35","HEAD","Inc/steering35.h"),
           ("36","HEAD","results/sim36/README.md"),("39","HEAD","results/sim41/reference/README39.md"),
           ("40","HEAD","results/sim41/reference/README40.md"),("41","HEAD","simulator/trial41.py"),
           ("42","HEAD","simulator/steering42.h"),("43-AI","pyj-exp/43-ai-steering","results/ai43/README.md"),
           ("43-TURN","pyj-exp/43-turn-commitment","results/turn43/README.md")]
    rows=[]
    for label,commit,file in files:
        if label=="30":
            commit="7054d9d0e2eaa7ade88f6ba87e74808aed99cc88"
        if commit=="HEAD": commit="c859833327046270965f92d7eddd61b7e9df1abc"
        data=subprocess.check_output(["git","show",f"{commit}:{file}"],cwd=ROOT)
        sha=subprocess.check_output(["git","rev-parse",commit],cwd=ROOT,text=True).strip()
        rows.append(dict(study=label,commit=sha,path=file,sha256=hashlib.sha256(data).hexdigest()))
    write_csv(out/"prior_sources.csv",rows)
    old=read_csv(ROOT/"results/sim34/pose_error.csv")
    matched=[]
    for r in old:
        if (r["mode"]=="ENC" and r["enc_calibrated"]=="1" and not int(r["enc_fault_exposed_ticks"] or 0)
                and r["enc_est_mae_mm"] and r["enc_raw_mae_mm"]):
            matched.append({k:r[k] for k in ("case","failure_segment","enc_raw_mae_mm","enc_raw_matched_mae_mm",
                                              "enc_est_mae_mm","enc_raw_error_samples","enc_est_error_samples","enc_est_within_band")})
    write_csv(out/"legacy34_archived.csv",matched)
