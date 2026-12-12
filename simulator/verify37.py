"""Compare the normal 37 loop to 35 and exercise the logged test modes and wire protocol."""

import ctypes as ct
import json
import struct
import subprocess
import zlib

from controller import ROOT
from controller34 import ENC34_HEADERS, build_controller, simulate_meter
from controller35 import MODES35, Controller35, board35, build35
from course_cases import course_fixtures
from evaluate import ReversalAudit
from high_speed_cases import fixtures
from verify35 import START, motion
from verify33 import OUTPUT, PWM, fields

BASE = "d8b31168112e2960c5efc109850d02a65ddc90c3"
WORK = ROOT / "tests/out/firmware37-host"


def controller(libs, generation, mode="BC300", rule=0):
    c = board35(mode, rule)
    return Controller35(libs, mode, selection=(generation, *c.selection[1:]))


def parity(libs):
    steering, _, finish, _ = fixtures()
    named = {**steering, **finish, **{k: v.rows for k,v in course_fixtures().items()}}
    compared = reversals = 0
    minimum = 100
    for mode in MODES35:
        for rule in range(3):
            cases = list(named.values())
            cases = [[(r[0], START, 0, True) for r in case] for case in cases]
            cases.append([(raw, normal, 0, True) for _,raw,normal,_ in motion()])
            cases.append([(raw, fault, 0, True) for _,raw,_,fault in motion()])
            cases.append([(6, START, keys, False) for keys in (0,1,0,2,0,2,0,3,0) for _ in range(100)])
            for case in cases:
                with controller(libs,"35",mode,rule) as old, controller(libs,"37",mode,rule) as new:
                    offsets = [simulate_meter(c, START, (1200,)*4) if mode in ("ENC","ENC-L") else 0
                               for c in (old,new)]
                    audit = ReversalAudit()
                    for ms,(raw, counts, keys, running) in enumerate(case):
                        a,b = [c.input(t+ms,raw,counts,keys=keys,running=running)
                               for c,t in zip((old,new),offsets)]
                        panel = ("selected","finish_rule","run_mode","run_rule","led","race_page")
                        assert fields(a,(*OUTPUT,*panel)) == fields(b,(*OUTPUT,*panel)), (mode,rule,ms,raw)
                        audit.remember(ms,fields(b,PWM))
                    compared += len(case)
                    reversals += audit.count
                    if audit.count:
                        minimum = min(minimum,audit.minimum)
                    assert not audit.violations
    return compared, reversals, minimum


class Wire:
    def __init__(self, controller):
        self.lib = controller.library
        self.lib.sim_trace_rx.argtypes = (ct.c_uint, ct.c_uint32)
        self.lib.sim_trace_boot.argtypes = (ct.c_uint32, ct.c_uint32)

    def feed(self, command, now):
        for byte in command.encode("ascii"):
            self.lib.sim_trace_rx(byte, now)

    def drain(self, limit=1000):
        data = bytearray()
        for _ in range(limit):
            value = self.lib.sim_trace_tx()
            if value < 0:
                break
            data.append(value)
        return bytes(data)

    def request(self, command, now):
        self.feed(f"\n{command}\n",now)
        wire = self.drain()
        magic, kind, payload, crc = wire.split()
        data = bytes.fromhex(payload.decode())
        assert magic == b"T37" and int(crc,16) == zlib.crc32(kind+data)
        return data, wire.decode().strip()


def bench(libs):
    fixture = {}
    for profile, pair in enumerate(((200,200),(300,300),(399,399),(200,300),(300,200))):
        with controller(libs,"37") as ctrl:
            wire = Wire(ctrl)
            wire.lib.sim_trace_boot(1,0)
            t = 0
            def push(ms, keys=0):
                nonlocal t
                for _ in range(ms):
                    sample = ctrl.input(t,6,START,keys=keys,running=False)
                    t += 1
                    yield sample.left12, sample.right12
            def idle(ms, keys=0):
                assert set(push(ms,keys)) == {(0,0)}

            idle(80); idle(1501,3); idle(50)
            for _ in range(profile):
                idle(45,1); idle(45)
            idle(45,2)
            run = list(push(2400))
            powered = [p for p in run if p != (0,0)]
            assert len(powered)==(1250 if profile<3 else 650) and set(powered)=={pair}
            assert run[-1]==(0,0) and ctrl.sample.finish==0
            state,frame=wire.request("STATUS",5000)
            assert state[44:48]==bytes((128+profile,3,0,10))
            assert len(state)==68
            if profile==0:
                packed=struct.unpack_from("<HH",state,32)
                fixture={"P":wire.request("PING",5000)[1],"S":frame}
                for pos in range(0,sum(packed),12):
                    fixture[f"READ 1 {pos}"]=wire.request(f"READ 1 {pos}",5000)[1]
                idle(60,2)
                list(push(350))
                assert list(push(1,1))==[(0,0)]
                abort,_=wire.request("STATUS",7000)
                assert abort[45]==4
    return fixture


def protocol(libs):
    with controller(libs,"37") as ctrl:
        wire = Wire(ctrl)
        for t in range(220):
            ctrl.input(t,15 if t>=200 else 6,START)
            if t==100:
                wire.feed("\nPING\n",1100)
                assert not wire.drain()
        state,_=wire.request("STATUS",1250)
        assert state[45]==1
        first,_=wire.request("READ 1 0",1250)
        n=struct.unpack_from("<H",state,32)[0]
        last,_=wire.request(f"READ 1 {n}",1250)
        final=struct.unpack("<Ihhhh4H4B",last[-24:])
        assert final[1:5]==(0,0,0,0) and final[-1]&6==6
        wire.feed("\nREA",1250)
        wire.lib.sim_trace_fault(14)
        wire.feed("D 1 0\n",1250)
        assert not wire.drain()
        state,_=wire.request("STATUS",1325)
        assert struct.unpack_from("<4I",state,48)==(0,1,1,1)
        wire.feed("\nREAD 1 0\n",1325)
        assert wire.drain(23).startswith(b"\nT37 D ")
        wire.drain()  # disconnected receiver missed the rest of the frame
        again,_=wire.request("READ 1 0",1440)
        assert first==again
        wire.lib.sim_trace_overflow()
        state,_=wire.request("STATUS",21000)
        assert struct.unpack_from("<HHII",state,32)==(1900,320,101,19681)
        last,_=wire.request("READ 2 2219",21000)
        assert last[-1]&4
        wire.lib.sim_trace_boot(2,0x10000000)
        state,_=wire.request("STATUS",5)
        assert struct.unpack_from("<III",state,12)==(2,5,0x10000000) and state[45]==0


def main():
    headers = (*ENC34_HEADERS, "field34.h", "steering35.h", "tuning35.h")
    libs = {**build35(WORK,BASE), **build_controller(WORK,None,"37",headers,tuner=False,
                                                     adapter_name="controller37_host.c")}
    compared, reversals, minimum = parity(libs)
    fixture = bench(libs)
    protocol(libs)
    path = WORK / "fake_device.json"
    path.write_text(json.dumps(fixture),encoding="utf-8")
    subprocess.run(["powershell.exe","-NoProfile","-ExecutionPolicy","Bypass","-File",
                    str(ROOT/"tests/verify_telemetry_receiver.ps1"),str(path)],check=True)
    evidence=dict(base=BASE,parity_samples=compared,reversals=reversals,minimum_off_ms=minimum,violations=0,
                  meter_profiles=5,manual_stop="passed",uart_faults="framing/noise/overrun",
                  wire="CRC, retry and record retention passed",capacity_rows=[1900,320],
                  pc="C-generated frames, corrupt/partial response, disconnect/resume, duplicate CSV tested")
    print(json.dumps(evidence,indent=2))
    (WORK/"verification.json").write_text(json.dumps(evidence,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
