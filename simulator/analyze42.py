"""Recompute the 41 archive observations from the public CSVs."""

from statistics import median

from controller import ROOT
from handoff41 import read_csv
from simulate import write_csv


ARCHIVE = ROOT / "results/sim41"
MODES = "U-TURN", "Oracle40-fast"
CORNERS = {"bottom_lefts", "lower_u", "lower_exit", "upper_entry", "upper_u", "top_lefts"}
EXAMPLES = "h01_coast", "h02_low_battery", "h03_close_yaw"


def archive_analysis(out):
    archived = {(r["mode"], r["case"]): r for r in read_csv(ARCHIVE / "independent.csv")
                if r["timed_success"] == "1" and r["mode"] in MODES}
    shared = [case for mode, case in archived if mode == MODES[0] and (MODES[1], case) in archived]
    zones = {(r["mode"], r["case"], r["segment"]): float(r["duration_ms"])
             for r in read_csv(ARCHIVE / "zone_times.csv") if r["mode"] in MODES}
    speeds = {(r["mode"], r["case"], r["segment"]): float(r["mean_m_s"])
              for r in read_csv(ARCHIVE / "segment_speeds.csv") if r["mode"] in MODES}
    pairs = [dict(case=case, **{f"{name}_{label}": float(archived[mode, case][field])
                               for mode, label in zip(MODES, ("u_turn", "oracle"))
                               for name, field in (("lap", "lap_ms"), ("timer", "finish_ms"), ("reversals", "reversal_count"))})
             for case in shared]
    zone_rows = []
    for z in ("depart", "bottom_lefts", "lower_u", "lower_exit", "middle_straight", "upper_entry", "upper_u", "top_lefts", "home_straight"):
        zone_rows.append(dict(segment=z, **{f"{metric}_{label}": median(values[m, case, z] for case in shared)
                                          for m, label in zip(MODES, ("u_turn", "oracle"))
                                          for metric, values in (("ms", zones), ("speed_m_s", speeds))}))
    traces = []
    for case in EXAMPLES:
        for mode in MODES:
            rows = read_csv(ARCHIVE / "traces" / f"{mode}--{case}.csv")

            def diff(r):
                return float(r["pwm_right"]) - float(r["pwm_left"])

            entry = next(r for r in rows if 450 <= float(r["progress_px"]) < 900 and diff(r) >= 120)
            corner = [r for r in rows if r["segment"] in CORNERS]
            central = [r for r in corner if r["ir"] == "6"]
            held = sum(abs(diff(r)) >= 30 for r in central)
            reverse = sum(min(float(r["pwm_left"]), float(r["pwm_right"])) < 0 for r in corner)
            traces.append(dict(case=case, mode=mode, first_ms=entry["ms"], first_px=entry["progress_px"],
                               central_n=len(central), central_diff_ge30_n=held, central_diff_ge30_pct=round(100 * held / len(central), 2),
                               corner_n=len(corner), corner_reverse_n=reverse, corner_reverse_pct=round(100 * reverse / len(corner), 2)))
    write_csv(out / "archive_pairs.csv", pairs)
    write_csv(out / "archive_zones.csv", zone_rows)
    write_csv(out / "archive_pwm_samples.csv", traces)
    return dict(common=len(pairs), lap_gain_ms=median(r["lap_u_turn"] - r["lap_oracle"] for r in pairs),
                timer_gain_ms=median(r["timer_u_turn"] - r["timer_oracle"] for r in pairs))
