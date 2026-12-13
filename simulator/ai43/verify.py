"""Fixed-input protection, chronological feature and C quantization verification."""

import argparse
import ctypes as ct
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

import numpy as np

from controller import ROOT
from controller35 import Controller35, board35
from evaluate import ReversalAudit
from handoff41 import json_out, read_csv
from study41 import datasets
from verify33 import OUTPUT, PWM, fields

from .bridge import ControllerAI, FRAMES, FIELDS, MODES, candidate
from .models import load_runtime
from .quant import make_network, export_header
from .study import STUDY_BASE, digest
from .scenarios import Case
from .trial import Job, Policy, TEACHERS, OUT, WORK, build_all, initialize, run


def disabled(libs):
    original=board35("U-TURN")
    overlay=candidate("disabled43")
    seq=[15]*38+[6]*162+[12]*25+[8]*51+[9]*12+[0]*37+[6]*70+[2]*17+[3]*32+[1]*29+[6]*110+[15]*37
    paired=0
    with Controller35(libs,original.label,selection=original.selection) as old, ControllerAI(libs,overlay.label,selection=overlay.selection) as ai:
        ai.select(0,MODES["pair"],145,0)
        for tick,ir in enumerate(seq):
            ai.record(tick,ir,tick%8==0,tick%8==0)
            a=old.input(tick,ir,(0,0,0,0))
            b=ai.input(tick,ir,(0,0,0,0))
            assert fields(a,OUTPUT)==fields(b,OUTPUT)
            paired+=1
        assert ai.sample.finish==1
    return paired


def fixed(libs,net):
    overlay=candidate("check43")
    audit=ReversalAudit()
    flags_seen={"lost":0,"encoder":0,"invalid":0,"shielded":0,"active":0}
    with ControllerAI(libs,overlay.label,selection=overlay.selection) as ai:
        ai.select(1,MODES["pair"],145,1)
        assert ai.calibrate((2001,1998,2004,1997))
        prior_snapshot=None
        for t in range(430):
            raw=0 if 190<=t<210 else 15 if t>=350 else 6
            serial_ir=28 if 320<=t<335 else raw
            due=t%8==0
            snapshot=ai.record(t,serial_ir,due,due)
            if due and serial_ir<=15:
                rawbits=np.array([127 if serial_ir&b else 0 for b in (8,4,2,1)])
                assert np.array_equal(snapshot[-1,:4],rawbits)
                if prior_snapshot is not None:
                    assert np.array_equal(snapshot[-2,:4],prior_snapshot[-1,:4])
                prior_snapshot=snapshot.copy()
                ai.set_command((349,310))
            if serial_ir>15:
                prior_snapshot=None
            counts=((65520+2*t)&65535,(6-2*t)&65535,(65528+2*t+(4500 if 218<=t<246 else 0))&65535,(12-2*t)&65535)
            s=ai.input(t,raw,counts)
            flags,base=ai.result()
            if raw==0 and not s.finish:
                assert flags&2
                flags_seen["lost"]+=1
            if flags&4 and not s.finish:
                flags_seen["encoder"]+=1
                assert (s.req_left,s.req_right)==base[:2]
            if 320<=t<335 and not s.finish and flags&16:
                flags_seen["invalid"]+=1
                assert (s.req_left,s.req_right)==base[:2]
            if flags&1 and not s.finish:
                flags_seen["active"]+=1
            if t>=350:
                assert s.finish and not any(fields(s,PWM))
            audit.remember(t,fields(s,PWM))
        ai.restart()
        ai.input(440,6,(0,0,0,0),running=False)
        fresh=ai.record(500,4,True,True)
        assert np.array_equal(fresh,fresh[-1][None,:]+np.zeros((FRAMES,1),dtype=np.int8))
        # Exercise true reversals with a directly configured host policy. The
        # C safety layer, not the model, decides the first applied reverse tick.
        ai.select(1,MODES["pair"],145,0)
        separated=ReversalAudit()
        for t in range(501,701):
            ai.record(t,6,t%8==0,False)
            ai.set_command((1000,-1000) if (t//25)%2 else (-1000,1000))
            s=ai.input(t,6,(0,0,0,0))
            assert all(-399<=v<=399 for v in fields(s,OUTPUT)[:-1])
            separated.remember(t,fields(s,PWM))
        assert separated.count>0 and separated.minimum==10 and not separated.violations
        flags_seen["shielded"]=separated.count
    assert not audit.violations and all(flags_seen.values()),flags_seen
    # Missing or rejected C model must never produce a stale request.
    with ControllerAI(libs,overlay.label,selection=overlay.selection) as ai:
        ai.select(2,MODES["residual"],70,0)
        ai.record(0,6,True,False)
        s=ai.input(0,6,(0,0,0,0))
        f,base=ai.result()
        assert f&16 and (s.req_left,s.req_right)==base[:2]
        ai.configure_model(net.pointer)
        ai.record(8,6,True,False)
        s=ai.input(8,6,(0,0,0,0))
        assert ai.result()[0]&1
    return flags_seen|dict(reversal_violations=0,minimum_off_ms=10,missing_model_fallback=True)


def quant_check(libs,runtime,work):
    rng=np.random.default_rng(9843)
    histories=[]
    for path in sorted((work/"datasets"/"teacher_dev").glob("*.npz")):
        with np.load(path) as data:
            source=data["x"]
            histories.extend(source[rng.choice(len(source),min(90,len(source)),replace=False)])
    histories.extend((np.full((FRAMES,FIELDS),127,dtype=np.int8),np.full((FRAMES,FIELDS),-127,dtype=np.int8)))
    x=np.array(histories,dtype=np.int8)
    ai=candidate("quant-check")
    outputs=[]
    with ControllerAI(libs,ai.label,selection=ai.selection) as ctl:
        ram=ctl.ram()
        expected=np.array([runtime.command(s) for s in x],dtype=np.int32)
        for bits in (8,16):
            q=make_network(runtime,bits)
            values=[]
            y=(ct.c_int16*2)()
            start=time.perf_counter_ns()
            for sample in x:
                z=np.ascontiguousarray(sample.ravel()[list(q.indices)])
                assert ctl.test_c(q.pointer,z.ctypes.data_as(ct.POINTER(ct.c_int8)),y)
                values.append(tuple(y))
            host_us=(time.perf_counter_ns()-start)/1000/len(x)
            actual=np.asarray(values,dtype=np.int16)
            exact=np.array([q.exact(h) for h in x])
            assert np.array_equal(actual,exact)
            err=np.abs(actual-expected)
            outputs.append(q.stats()|dict(samples=len(x),c_integer_exact=int(len(x)),fp32_head_median_pwm=float(np.median(err)),
                        fp32_head_p95_pwm=float(np.percentile(err,95)),fp32_head_worst_pwm=int(np.max(err)),
                        host_ctypes_us_including_preprocessing=host_us))
    guard=fixed(libs,make_network(runtime,8))
    return outputs,ram,guard


def archive_compare(libs):
    initialize(libs)
    _,cases=datasets()
    old={(r["mode"],r["case"]):r for r in read_csv(ROOT/"results/sim41/independent.csv")}
    records=[]
    for name in ("h01_coast","h02_low_battery","h03_close_yaw"):
        vehicle,wheels,shape=cases[name]
        for label in ("U-TURN",*TEACHERS[:2]):
            policy=Policy(label,teacher=label if label!= "U-TURN" else "")
            row,*_=run(Job(policy,Case(name,vehicle,wheels,shape),"archive_parity"))
            legacy=old[label,name]
            for field in ("finish_ms","lap_ms","end_ms","first_wrong_ms","first_departure_ms","reversal_count","reversal_violations"):
                assert row[field]==(float(legacy[field]) if legacy[field] else None),(name,label,field,row[field],legacy[field])
            records.append(dict(mode=label,case=name,fields_equal=7))
    return records


def memory(out,model_stats,ram):
    root=ROOT/"results/sim38/firmware37"
    mapfile=(root/"LED_test.map").read_text(encoding="utf-8")
    totals={}
    for key in (".data",".bss",".noinit","._user_heap_stack"):
        m=re.search(r"^"+re.escape(key)+r"\s+(?:\r?\n\s*)?0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)",mapfile,re.M)
        totals[key]=(int(m[1],16),int(m[2],16))
    reserved=max(addr+size for addr,size in totals.values())-0x20000000
    hexsize=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))["hex"]
    flash_used=int(hexsize["last_flash_address"],16)-int(hexsize["first_flash_address"],16)+1
    hsi=int(re.search(r"#define HSI_VALUE\s+(\d+)",(ROOT/"Inc/stm32f1xx_hal_conf.h").read_text(encoding="utf-8"))[1])
    main=(ROOT/"Src/main.c").read_text(encoding="utf-8")
    assert all(x in main for x in ("RCC_SYSCLKSOURCE_HSI","RCC_PLL_NONE","RCC_SYSCLK_DIV1")) and hsi==8000000
    return dict(sysclk_source="HSI, PLL off, AHB /1",nominal_core_hz=hsi,flash_bytes=512*1024,
                archived_flash_address_span=flash_used,ram_bytes=65536,archived_ram_reserved_including_min_stack_heap=reserved,
                ram_unreserved_before_ai=65536-reserved,telemetry37_buffers_bytes=(1900+320)*24,
                sections={k:dict(address=hex(a),bytes=b) for k,(a,b) in totals.items()},
                native_c_history_and_scratch_bytes=ram,headroom_before_other_integration_bytes=65536-reserved-ram,
                candidates=[s|dict(total_flash_constants_bytes=s["weight_and_bias_bytes"]+s["exported_index_bytes"],
                    max_cycles_per_mac_before_other_work_at_8ms=hsi*.008/s["macs"],
                    max_cycles_per_mac_before_other_work_at_16ms=hsi*.016/s["macs"]) for s in model_stats],
                actual_mcu_inference_time=None,hardware_loop_cpu_budget_verified=False,new_hex=False)


def arm_target(out,work,gcc):
    if not gcc:
        return dict(status="unavailable",note="Host C ran; ARM object compile and MCU timing were not measured")
    temp=work/"arm-kernel"
    temp.mkdir(parents=True,exist_ok=True)
    src=temp/"probe.c"
    src.write_text('#include "example_int8.h"\n'
                   'static AI43Scratch scratch;\n'
                   'bool ai43_probe(const AI43History *h, int16_t out[2]) {\n'
                   '    return ai43_infer(&ai43_exported,&scratch,0,h,out);\n}\n',encoding="utf-8")
    flags=["-mcpu=cortex-m3","-mthumb","-mfloat-abi=soft","-std=c11","-Os","-Wall","-Wextra","-Werror","-fstack-usage",
           "-I",str(Path(__file__).resolve().parent),"-I",str(out/"models")]
    subprocess.run([gcc,*flags,"-c",str(src),"-o","probe.o"],cwd=temp,check=True)
    size=str(Path(gcc).with_name("arm-none-eabi-size"+Path(gcc).suffix))
    report=subprocess.run([size,"probe.o"],cwd=temp,check=True,capture_output=True,text=True).stdout.strip()
    stack=(temp/"probe.su").read_text(encoding="utf-8").strip().split("\t")[-2:]
    return dict(status="compiled_standalone_object",compiler=subprocess.run([gcc,"--version"],capture_output=True,check=True,text=True).stdout.splitlines()[0],
                object_size_lines=report.splitlines(),static_stack_usage_bytes=int(stack[0]),linked_firmware=False,hardware_timing=False)


def preserve():
    names=("Src","Inc","Startup","tools","track_model","field43","docs/branch43-field-guide.md","results/field43","results/sim38")
    subprocess.run(["git","diff","--exit-code",STUDY_BASE,"--",*names],cwd=ROOT,check=True)
    manifest=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    files={}
    for k in ("hex","elf","map"):
        archive=manifest[k]["path"]
        assert digest(ROOT/archive)==manifest[k]["sha256"]
        files[archive]=manifest[k]["sha256"]
        local=manifest[k]["local_existing"]
        if (ROOT/local).is_file():
            assert digest(ROOT/local)==manifest[k]["original_sha256"]
            files[local]=manifest[k]["original_sha256"]
    return dict(base=STUDY_BASE,unchanged_paths=names,existing_hashes=files,new_hex=False)


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--out",type=Path,default=OUT)
    a.add_argument("--work",type=Path,default=WORK)
    a.add_argument("--arm-gcc",default=shutil.which("arm-none-eabi-gcc"))
    args=a.parse_args()
    out,work=args.out.resolve(),args.work.resolve()
    freeze=json.loads((out/"frozen.json").read_text(encoding="utf-8"))
    mode=next(r for r in freeze["policies"] if r["name"]==freeze["quant_reference"])
    runtime=load_runtime(str(out/mode["checkpoint"]))
    libs=build_all(work/"fixed")
    quant,ram,guard=quant_check(libs,runtime,work)
    (out/"models").mkdir(exist_ok=True)
    for b in (8,16):
        export_header(make_network(runtime,b),out/"models"/f"example_int{b}.h")
    info=memory(out,quant,ram)
    info["standalone_arm_test"]=arm_target(out,work,args.arm_gcc)
    json_out(out/"stm32_budget.json",info)
    evidence=dict(archive_parity=archive_compare(libs),fixed_unmodified_loop_samples=disabled(libs),fixed_input=guard,
                  preprocessing="teacher and FP32 and INT8/16 share features.h; tests include current fallback and start resets",quantized=quant,
                  preservation=preserve(),board_timing_measured=False,python=sys.version.split()[0],numpy=np.__version__)
    json_out(out/"verification.json",evidence)
    print(f"Verified {len(evidence['archive_parity'])} archived simulations, {evidence['fixed_unmodified_loop_samples']} fixed samples, C exact {quant[0]['samples']} x2")


if __name__=="__main__":
    main()
