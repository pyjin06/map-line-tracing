"""Check the new C strategies and protection before interpreting model results."""

from controller import Controller, ROOT
from controller32 import build32, legacy, new, old_safe
from evaluate import ReversalAudit
from verify import verify_report


def controller(libraries, c):
    return Controller(libraries, c.label, selection=c.selection, tuning=c.tuning)


def samples(libraries, candidate, timeline):
    with controller(libraries, candidate) as ctrl:
        for tick, ir in enumerate(timeline):
            v = ctrl.step(tick, ir)
            yield ((v.req_left, v.req_right), (v.left12, v.left34, v.right12, v.right34),
                   v.phase, v.fault, v.finish)


def main():
    libraries = build32(ROOT / "tests/out/sim32/verify")
    timeline = ([15]*20 + [6]*170 + [4]*7 + [12]*32 + [9, 13, 5, 10]*5
                + [8]*17 + [3]*35 + [14]*20 + [0]*30 + [6]*30 + [15]*10)
    exact = list(samples(libraries, legacy("29-BC"), timeline))
    patched = list(samples(libraries, new("bc-270-399"), timeline))
    assert [x[:2] + x[-1:] for x in exact] == [x[:2] + x[-1:] for x in patched]
    assert patched[-1][-1] == 1
    a, b = (list(samples(libraries, c, timeline)) for c in (legacy("05-map"), old_safe()))
    assert [r[0] for r in a] == [r[0] for r in b], "05 unchanged steering requests"
    audit = ReversalAudit()
    for t, row in enumerate(b):
        audit.remember(t, row[1])
    assert audit.violations == 0

    for middle in (100, 0, -100):
        probe = [6]*160 + [4]*2 + [12]*14 + [8]*20 + [14]*4
        mode = new("tiers", 1, 385, 225, middle, -399)
        rows = list(samples(libraries, mode, probe))
        assert [rows[i][0] for i in (160, 162, 176, 196)] == [(225,385), (middle,385), (-399,385), (162,385)]
        audit = ReversalAudit()
        for t, row in enumerate(rows):
            audit.remember(t, row[1])
        assert audit.violations == 0
    mode = new("trend", 2, 399, 225, -100, -399, 12)
    edge = [6]*160 + [4]*4 + [8]*22
    trend = list(samples(libraries, mode, edge))
    assert all(r[0] == (0,399) for r in trend[164:170]) and trend[170][0] == (-399,399)

    # Same IR physically; the gated observer isolates departure false conflict.
    route = [6]*190 + [3]*52 + [6]*12 + [4]*10 + [12]*18
    strict = list(samples(libraries, new("strict", cmap=3), route))
    gate = list(samples(libraries, new("gated", cmap=3, evidence=1), route))
    assert strict[-1][2:4] == (9,1) and gate[-1][2:4] == (1,0)
    no_witness = [6]*190 + [12]*60
    no_phase = list(samples(libraries, new("gated", cmap=3, evidence=1), no_witness))
    assert no_phase[-1][2] == 0, "firm IR without precursor does not advance DEPART"
    print("C parity, 05 requested PWM and protection, static tiers, held trend and departure evidence passed")
    output = ROOT / "results/sim32"
    if (output / "report.html").exists():
        verify_report(output)


if __name__ == "__main__":
    main()
