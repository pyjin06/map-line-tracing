"""Native parity, causal input, map packing and motor reversal verification."""

import argparse
from pathlib import Path
import json
from statistics import median
import subprocess

import numpy as np

from controller35 import MODES35
from controller42 import Controller42, build42, params42
from evaluate import ReversalAudit
from handoff41 import json_out, read_csv
from map_speed41 import Oracle40Controller, Profile41
from track import Track
from vehicle import Vehicle

from .bridge import (BAD_ENCODER, FRAME_TYPE, OUT, ROOT, WORK, BASE, OK, ControllerLoc, Estimator,
                     PackedMap, build_estimator, build_host, candidate)
from .resources import benchmark_frames, measure
from .shadow import MODELS
from .steering import MapControl
from .study import digest
from .cases import CAR


def output(a):
    return (a.req_left,a.req_right,a.left12,a.left34,a.right12,a.right34,a.finish)


def verify_commands(libs):
    checked=0
    reboot_check=0
    total=0
    minimum=1000
    patterns=([15]*10+[6]*151+([8]*22+[4]*5+[6]*6+[3]*18+[1]*14+[0]*10+[9]*3+[6]*20)*16+[15]*33)
    values=benchmark_frames(len(patterns))
    reversed_count=0
    for mode in ("BC300","U-TURN","ADAPTIVE","ENC-L","D-rate-trend","ENC"):
        board=mode if mode!="D-rate-trend" else "U-TURN"
        for calibrate in (None,(2000,)*4):
            with Controller42(libs,mode,selection=("42",MODES35.index(board),0,0),tuning=params42(encoder=2 if mode=="D-rate-trend" else 0)) as prior, \
                 ControllerLoc(libs,mode,selection=candidate(mode,board).selection) as new:
                new.configure(mode=="D-rate-trend")
                if calibrate:
                    prior.calibrate(calibrate); new.calibrate(calibrate)
                audit=ReversalAudit()
                for t,raw in enumerate(patterns):
                    counters=tuple(int(v) for v in values[t]["counters"])
                    a=new.input(t,raw,counters)
                    b=prior.input(t,raw,counters)
                    assert output(a)==output(b),(mode,calibrate,t,output(a),output(b))
                    checked+=1
                    audit.remember(t,output(a)[2:6])
                assert a.finish==1 and not audit.violations,(mode,a.finish)
                for t in range(len(patterns),len(patterns)+36):
                    new.input(t,6,counters,running=False)
                assert new.input(len(patterns)+37,6,counters).diag_finish==0
                reboot_check+=1
                total+=audit.count
                if audit.minimum is not None: minimum=min(minimum,audit.minimum)
    with ControllerLoc(libs,"forced",selection=candidate("forced","U-TURN").selection) as c:
        c.configure(False)
        audit=ReversalAudit()
        for t in range(460):
            l=399 if t%54<27 else -399
            c.override(1,l,-l,-1,0,0)
            a=c.input(t,6 if t<440 else 15,(0,0,0,0))
            audit.remember(t,output(a)[2:6])
        assert a.finish==1 and not any(output(a)[:6]) and not audit.violations and audit.minimum==10 and audit.count>10
        reversed_count=audit.count
    return dict(archived_pwm_samples=checked,finish_and_restart_pairs=reboot_check,baseline_reversals=total,
                requested_oracle_flip_reversals=reversed_count,minimum_off_ms=min(minimum,10),violations=0)


def verify_estimator(lib):
    track=Track(ROOT/"track_model")
    mp=PackedMap(track)
    rle=np.zeros((mp.cmap.height,mp.cmap.width),np.uint8)
    for iy in range(mp.cmap.height):
        a,b=mp.rows[iy:iy+2]
        for l,r in mp.runs[a:b].reshape(-1,2): rle[iy,l:r]=255
    assert rle.tobytes()==track.sensor.data
    frames=benchmark_frames(2945)
    prefix=frames[:904]
    for model in MODELS:
        full=Estimator(lib,mp,model,(2000,)*4).batch(frames)
        short=Estimator(lib,mp,model,(2000,)*4).batch(prefix)
        assert len(short)>0 and short.tobytes()==full[:len(short)].tobytes(),model.name
        assert np.all(np.isfinite(full["s"])) and np.all(np.isfinite(full["h"]))
        assert np.all(full["lower"]<=full["s"]) and np.all(full["s"]<=full["upper"])
        assert np.all(full["ess"]<=max(model.count,1)+.01)
    sigma=next(p for p in MODELS if p.name=="C-sigma")
    a=Estimator(lib,mp,sigma,(2000,)*4)
    bulk=a.batch(prefix)
    b=Estimator(lib,mp,sigma,(2000,)*4)
    checked=0
    for f in prefix:
        prev=tuple(int(f[k]) for k in ("req_left","req_right","pwm_left","pwm_right"))
        if b.step(int(f["ms"]),int(f["ir"]),tuple(int(x) for x in f["counters"]),prev):
            want=bulk[checked]
            assert all(getattr(b.fix,k)==float(want[k]) for k in want.dtype.names),checked
            checked+=1
    center=benchmark_frames(576)
    center["ir"]=6
    center["counters"]=np.column_stack(((2*center["ms"]-6)&65535,(3-2*center["ms"])&65535,
                                        (2*center["ms"]-1)&65535,(8-2*center["ms"])&65535))
    fixed=Estimator(lib,mp,sigma,(2000,)*4).batch(center)
    assert np.all(np.diff(fixed["sigma_s"])>=-1e-5)
    bad=frames.copy()
    bad["counters"][720:1200,2]=bad["counters"][719,2]
    bad["counters"][1250:1258,0]+=10000
    faulty=Estimator(lib,mp,sigma,(2000,)*4).batch(bad)
    assert np.any(faulty["faults"]>0) and np.any(faulty["flags"][50:70]&BAD_ENCODER)
    unr=Estimator(lib,mp,sigma,None).batch(frames)
    assert np.all(unr["flags"]&BAD_ENCODER) and not np.any(unr["flags"]&OK)
    mp1=Profile41(track)
    custom=MapControl(mp1)
    archived=Oracle40Controller(mp1,"nominal_best")
    car=Vehicle(CAR,track.start)
    parity=0
    for t in range(801):
        if t%4==0:
            expected=archived.step(car,0)
            actual=custom.oracle(custom.truth(car))
            assert actual==expected,(t,actual,expected)
            parity+=1
        car.step(*expected)
    return dict(mask_pixels_exact=rle.size,estimator_prefix_models=len(MODELS),single_step_vs_batch_updates=checked,
                center_along_track_variance_no_collapse=True,wrap_input_pairs=True,
                encoder_fault_samples=int(np.count_nonzero(faulty["flags"]&BAD_ENCODER)),uncalibrated_all_disabled=True,
                oracle_nominal_exact_outputs=parity)


def preserve(out):
    paths=("Src","Inc","Startup","tools","field43","track_model","results/sim38/firmware37","results/field43",
           "simulator/experiment.py","simulator/evaluate.py","simulator/vehicle.py")
    subprocess.run(["git","diff","--exit-code",BASE,"--",*paths],cwd=ROOT,check=True)
    source=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    results={}
    for extension in ("hex","elf","map"):
        r=source[extension]; actual=digest(ROOT/r["path"])
        assert actual==r["sha256"]
        results[r["path"]]=actual
    old=ROOT/"tests/out/firmware37-host/verification.json"
    if old.exists():
        r=json.loads(old.read_text(encoding="utf-8"))
        assert r["violations"]==0
        json_out(out/"host_regression37.json",r)
    # File-content hashes for the PC tools, computed over Git's exact bytes on both refs.
    for folder in ("tools","field43"):
        names=subprocess.check_output(["git","ls-tree","-r","--name-only",BASE,folder],cwd=ROOT,text=True).splitlines()
        import hashlib
        for name in names:
            previous=subprocess.check_output(["git","show",f"{BASE}:{name}"],cwd=ROOT)
            assert (ROOT/name).read_bytes()==previous or (ROOT/name).read_bytes().replace(b"\r\n",b"\n")==previous
            results[name]=hashlib.sha256(previous).hexdigest()
    return results


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--out",type=Path,default=OUT)
    a.add_argument("--arm-toolchain",type=Path)
    args=a.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    work=WORK/"verify"
    host={**build_host(work/"host"),**build42(work/"archive42")}
    lib=build_estimator(work/"native")
    checks=verify_commands(host)
    estimator=verify_estimator(lib)
    scenarios=[r for f in ("control_development.csv","independent.csv") for r in read_csv(args.out/f)]
    assert all(int(r["reversal_violations"])==0 for r in scenarios)
    result=dict(base=BASE,**checks,**estimator,closed_loop_runs=len(scenarios),
                closed_loop_reversals=sum(int(r["reversal_count"]) for r in scenarios),closed_loop_violations=0,
                hashes=preserve(args.out))
    json_out(args.out/"verification.json",result)
    measure(args.out,lib,args.arm_toolchain)
    print(json.dumps({k:v for k,v in result.items() if k!="hashes"},indent=2))


if __name__=="__main__":
    main()
