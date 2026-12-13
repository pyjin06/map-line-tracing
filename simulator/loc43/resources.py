"""Resource accounting and optional Cortex-M3 object measurement."""

import re
import subprocess
import time
from pathlib import Path

import numpy as np

from handoff41 import json_out
from simulate import write_csv
from track import Track

from .bridge import FRAME_TYPE, ROOT, WORK, Estimator, PackedMap, native
from .shadow import MODELS


def emit_map(path,mp):
    def array(kind,name,rows):
        return f"const {kind} {name}[]={{\n"+",\n".join(rows)+"\n};\n"
    nodes=["{"+",".join(str(int(v)) for v in a)+"}" for a in mp.line]
    rows=[",".join(map(str,mp.rows[i:i+24])) for i in range(0,len(mp.rows),24)]
    runs=[",".join(map(str,mp.runs[i:i+24])) for i in range(0,len(mp.runs),24)]
    m=mp.cmap
    code='#include "native.h"\n'+array("Node43","track_nodes43",nodes)+array("uint16_t","track_rows43",rows)+array("uint16_t","track_runs43",runs)
    code+=array("float","track_landmarks43",[f"{p:.1f}f" for p in mp.landmarks])+array("int8_t","track_directions43",map(str,mp.signs))
    code+=f"const Map43 track_map43={{track_nodes43,track_rows43,track_runs43,track_landmarks43,track_directions43,{m.width},{m.height},"
    code+=f"{m.nodes},{m.marks},{m.length:.7f}f,{m.step:.7f}f,{m.tape_width:.7f}f}};\n"
    path.write_text(code,encoding="ascii",newline="\n")


def arm_resources(arm_dir,work,map43):
    extension=".exe" if (arm_dir/"arm-none-eabi-gcc.exe").is_file() else ""
    def tool(name): return str(arm_dir/("arm-none-eabi-"+name+extension))
    work.mkdir(parents=True,exist_ok=True)
    src=Path(__file__).with_name("native.c")
    memory=work/"estimator_sizes.c"
    memory.write_text('#include "native.c"\n'+"\n".join(
        f"const unsigned char workspace_{n}[sizeof(Local43)+2U*{n}*sizeof(Particle43)]={{0}};" for n in (0,8,9,16,32,64,128)),
        encoding="utf-8",newline="\n")
    emit_map(work/"track_image.c",map43)
    flags=["-mcpu=cortex-m3","-mthumb","-mfloat-abi=soft","-Os","-std=c11","-ffunction-sections","-fdata-sections",
           "-fstack-usage","-Wall","-Wextra","-Werror",f"-I{ROOT/'Inc'}",f"-I{src.parent}"]
    targets=((src,"estimator.o"),(memory,"estimator_sizes.o"),(work/"track_image.c","track_image.o"))
    log=[]
    for f,name in targets:
        info=subprocess.run([tool("gcc"),*flags,"-c",str(f),"-o",str(work/name)],capture_output=True,text=True)
        if info.returncode:
            raise RuntimeError(info.stderr)
        log.append(dict(object=name,warnings=info.stderr.count("warning:")))
    info=subprocess.check_output([tool("nm"),"-S",str(work/"estimator_sizes.o")],text=True)
    sizes={int(count):int(size,16) for size,count in re.findall(r"^\w+ (\w+) \w workspace_(\d+)$",info,re.M)}
    assert set(sizes)=={0,8,9,16,32,64,128}
    def size(file):
        cols=subprocess.check_output([tool("size"),str(file)],text=True).splitlines()[1].split()
        return dict(zip(("text","data","bss"),map(int,cols[:3])))
    usage={}
    for line in (work/"estimator.su").read_text(encoding="utf-8").splitlines():
        name,sz,qualifier=line.rsplit("\t",2)
        usage[name.split(":")[-1]]=dict(bytes=int(sz),kind=qualifier)
    version=subprocess.check_output([tool("gcc"),"--version"],text=True).splitlines()[0]
    existing=size(ROOT/"results/sim38/firmware37/LED_test.elf")
    undefined=subprocess.check_output([tool("nm"),"-u",str(work/"estimator.o")],text=True).splitlines()
    return dict(toolchain=version,flags=flags[:-2],objects=log,ram_bytes=sizes,existing_firmware_elf=existing,
                estimator_sections=size(work/"estimator.o"),track_sections=size(work/"track_image.o"),
                estimator_stack_records=usage,libc_libm_and_eabi_symbols=[v.split()[-1] for v in undefined],
                scope="relocatable objects only; libraries and full linked flash/stack not measured")


def benchmark_frames(size=4097):
    frames=np.zeros(size,dtype=FRAME_TYPE)
    ticks=np.arange(size,dtype=int)
    frames["ms"]=ticks
    speeds=np.where(ticks//112%4==1,1,np.where(ticks//112%4==3,3,2))
    left=np.cumsum(speeds); right=np.cumsum(4-speeds)
    frames["counters"]=np.column_stack(((left-6)&65535,(3-right)&65535,(left-1)&65535,(8-right)&65535))
    frames["ir"]=np.take([6,8,6,1,3,12,0,9],ticks//112%8)
    frames["pwm_left"]=300; frames["pwm_right"]=300
    frames["req_left"]=300; frames["req_right"]=300
    return frames


def measure(out,lib,arm_dir=None):
    mp=PackedMap(Track(ROOT/"track_model"))
    reports=arm_resources(arm_dir,WORK/"arm",mp) if arm_dir else None
    sizes=native(lib)
    rows=[]
    frames=benchmark_frames()
    for model in MODELS:
        timer=[]
        for _ in range(3):
            est=Estimator(lib,mp,model,(2000,)*4)
            start=time.perf_counter()
            x=est.batch(frames)
            timer.append((time.perf_counter()-start)*1e6/len(x))
        last=x[-1]
        maximum_spots=20*(1+(13 if model.method in (2,3) else model.count if model.method==4 else 3*model.count if model.method==5 else 0))
        if model.compact: maximum_spots=0
        rows.append(dict(model=model.name,period_ms=model.period,particles=model.count,
                host_estimator_bytes=sizes.loc43_bytes(model.count),
                arm_workspace_bytes=reports["ram_bytes"][model.count] if reports else None,
                map_bytes=mp.sizes()["path_only_bytes" if model.compact else "full_with_mask_bytes"],
                observed_probes_per_update=round(int(last["probes"])/int(last["updates"]),2),
                max_mask_probes_per_update=maximum_spots,draws_per_update=round(int(last["draws"])/int(last["updates"]),2),
                host_batch_us_per_update=round(float(np.median(timer)),4),cycles_at_nominal_8mhz_for_period=8000*model.period))
    write_csv(out/"resource_usage.csv",rows)
    json_out(out/"resources.json",dict(packed_map=mp.sizes(),arm=reports,available_ram_estimate=8200,
         nominal_hz=8000000,period_cycle_budget={m:8000*m for m in (4,8,16,32)},
         timing="host synthetic time; no MCU clock or cycles measured",
         details="full mask bytes are only needed by the spatial sensor model; compact path predicts tape near the projected sensor bar"))
