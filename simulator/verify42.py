"""Audit the exact host C bridge and preserve the 37 field artifacts."""

from collections import Counter
import hashlib
import json
import subprocess

from compare42 import BASE, WORK, build22
from controller import Controller, ROOT
from controller35 import Controller35, board35, build35
from controller41 import BASE41
from controller42 import Controller42, build42, candidate42, params42
from evaluate import ReversalAudit
from handoff41 import json_out
from study42 import designs
from verify33 import OUTPUT, PWM, fields


def inputs():
    schedule = ((28,15), (190,6), (1,12), (48,6), (12,4), (20,12), (26,8), (61,6),
                (19,12), (11,6), (15,1), (28,3), (24,6), (13,9), (8,14), (22,0), (17,5),
                (6,10), (5,11), (11,13), (20,2), (22,1), (90,6), (20,15))
    return [raw for n, raw in schedule for _ in range(n)]


def pwm_sample(sample):
    return sample.req_left, sample.req_right


def replay(libs, setup, *, metered, moving, burst=False, opposing=False):
    c = candidate42("fixed42", setup)
    base = board35("U-TURN")
    audit = ReversalAudit()
    stats = Counter()
    log = []
    ticks = inputs()
    with Controller35(libs, base.label, selection=base.selection) as old, Controller42(libs, c.label, selection=c.selection, tuning=c.tuning) as new:
        if metered:
            new.calibrate([1840, 1820, 1850, 1815])
        pct = (1, -2, 1, -2) if opposing else (2, -1, 2, -1)
        for t, raw in enumerate(ticks):
            counters = [(x + (t * rate if moving else 0)) & 65535 for x, rate in zip((65534, 4, 65530, 6),pct)]
            if burst and 310 <= t < 370:
                counters[2] = (counters[2] + 4000) & 65535
            b = old.input(t, raw, counters)
            n = new.input(t, raw, counters)
            flags = new.steer_flags() if not n.finish else 0
            assert b.finish == n.finish
            assert all(-399 <= i <= 399 for i in (*pwm_sample(n), *fields(n, PWM)))
            if flags & 8 or (not n.finish and raw in (0,5,9,10,11,13,15)):
                assert pwm_sample(n) == pwm_sample(b)
            if not any((setup[0],setup[5],setup[-1])) or (setup[-1] and not metered):
                assert fields(n, OUTPUT) == fields(b, OUTPUT)
                stats["exact_pwm_finish"] += 1
            if flags & 4:
                assert n.healthy and n.calibrated and not flags & 8
            if flags & 1:
                assert raw == 6 and abs(n.req_left - n.req_right) > 0
            if flags & 2:
                assert (n.req_left < n.req_right) if raw in (4,8,12,14) else (n.req_left > n.req_right)
                if min(pwm_sample(n)) < 0:
                    assert raw in (1,3,8,12)
            for bit, name in enumerate(("hold_ticks", "continuous_ticks", "assist_ticks", "fallback_ticks", "conflicting_ticks")):
                stats[name] += bool(flags & (1 << bit))
            stats["detected_fault_ticks"] += bool(n.reason > 1)
            audit.remember(t,fields(n,PWM))
            log.append((n.req_right - n.req_left, flags, bool(n.finish)))
        assert n.finish == 1
        # A finished run resets: a start stripe again holds the finish
        # latch inactive, and no old turn can alter centered driving.
        for ctl in (old,new):
            ctl.input(len(ticks),6,(0,0,0,0),running=False)
        for t in range(len(ticks)+1,len(ticks)+61):
            b,n = (ctl.input(t,6,(0,0,0,0)) for ctl in (old,new))
            assert pwm_sample(b) == pwm_sample(n)
            assert not new.steer_flags() & 1
    assert not audit.violations
    return dict(stats, samples=len(ticks), reversals=audit.count, min_off_ms=audit.minimum), log


def legacy_requests(libs):
    counts = Counter()
    with Controller(libs,"FORWARD_PD-22",selection=("22-pd",0,0,0)) as legacy:
        for t, raw in enumerate([6]*180+[4]*32+[12]*45+[8]*38+[0]*18+[6]*32+[15]*2):
            sample = legacy.step(t, raw)
            requested = pwm_sample(sample)
            if 184 <= t < 210:
                assert requested == (259,399), requested
            if 260 <= t < 290:
                assert requested == (80,399), requested
            if t == 312:
                assert requested == (-250,300), requested
            counts["samples"] += 1
            counts["historical_finish_call"] = sample.finish
    assert counts["historical_finish_call"] == 1
    return dict(counts)


def preserve():
    names = ("Src", "Inc", "Startup", "tools", "track_model", "tests", "results/sim38", "results/sim41")
    subprocess.run(["git", "diff", "--exit-code", BASE, "--", *names], cwd=ROOT, check=True)
    manifest = json.loads((ROOT / "results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    checks = {}
    for extension in ("hex","elf","map"):
        row = manifest[extension]
        paths = {row["path"]: row["sha256"], row["local_existing"]: row["original_sha256"]}
        for path, expected in paths.items():
            f = ROOT / path
            if f.is_file():
                actual = hashlib.sha256(f.read_bytes()).hexdigest()
                assert actual == expected
                checks[path] = actual
            else:
                assert path == row["local_existing"], path
                checks[path] = None
    return dict(unchanged_paths=names, hashes=checks, new_image=False)


def main():
    work=WORK / "fixed"
    libs={**build35(work / "archive",BASE41), **build42(work / "live"), **build22(work / "legacy")}
    records = {}
    records["disabled"],_ = replay(libs,params42(),metered=False,moving=False)
    for d in designs():
        records[d.name], log = replay(libs,d.tuning,metered=True,moving=True)
        if d.name == "B-decay60":
            lead = 28+190+1
            center = 28+190+1+48+12+20+26
            assert not any(flags & 1 for _,flags,_ in log[lead:lead+48])
            assert log[center][1] & 1 and abs(log[center+24][0]) < abs(log[center][0])
            assert not log[center+60][1] & 1
        if d.tuning[-1]:
            profile = d.name
            records[profile+"-unmetered"],_ = replay(libs,d.tuning,metered=False,moving=True)
            records[profile+"-burst"],_ = replay(libs,d.tuning,metered=True,moving=True,burst=True)
            assert records[profile+"-burst"]["detected_fault_ticks"] > 0
    records["D-opposite"],_ = replay(libs,params42(encoder=1),metered=True,moving=True,opposing=True)
    assert records["D-opposite"]["conflicting_ticks"] > 0
    assert sum(v.get("assist_ticks",0) for v in records.values()) > 0
    evidence = dict(fixed_ir=records, shielded_legacy_requests=legacy_requests(libs), preserved=preserve(),
                    violations=0, total_reversals=sum(v["reversals"] for v in records.values()))
    out=ROOT / "results/sim42/verification.json"
    json_out(out,evidence)
    print(f"Fixed C verification: {sum(v['samples'] for v in records.values())} inputs, {evidence['total_reversals']} reversals, zero violations")


if __name__=="__main__":
    main()
