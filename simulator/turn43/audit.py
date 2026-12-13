"""Quantify individual 42 reference episodes before picking turn experiments."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import groupby
import math
from pathlib import Path

from controller import ROOT
from handoff41 import json_out, read_csv
from map_speed41 import wrap
from simulate import write_csv
from study42 import conditions42
from track import Track

from .bridge import BASELINES
from .cases import Case, CORNERS
from .lap import FIRM, IR_SIDE, OUT, WORK, initialize, libraries, one_lap, tangent


AUDITED=("q01_inertia_inner","q02_pack_weak","q03_soft_right","q04_fast_tight","q08_polarity","q11_bursts")
REFERENCE=("U-TURN","B-decay100","D-rate-trend")


def path_heading_error(raw,track,fore_px):
    s=raw["progress_px"]
    window=next((c for c in CORNERS if c.entry-34<=s<c.exit+18),None)
    if window is None:
        return None,0.
    reference=tangent(track,s-fore_px)
    return window,math.degrees(wrap(reference-math.radians(raw["body_heading_deg"])))*window.side


def events(data,row,track,fore):
    output=[]
    last_firm=-500
    prior_side=0
    before=None
    def req(r): return r["req_left"]-r["req_right"]
    def applied(r): return r["pwm_left"]-r["pwm_right"]
    for ir,records in groupby(data,key=lambda r:r["ir"]):
        group=list(records)
        first,last=group[0],group[-1]
        t=first["ms"]
        elapsed=last["ms"]-t+1
        window,error=path_heading_error(first,track,fore)
        close=window is not None and t-last_firm<=45 and prior_side==window.side
        if before and close and t>=160 and not first["archive_finish_latched"]:
            tags=[]
            if ir==6 and t-last_firm<=10 and window.side*req(before)>=120 and abs(req(first))<=35:
                tags.append("central_cancels_differential")
            if ir==0 and abs(req(first)-req(before))>=75:
                tags.append("loss_changes_command")
            if IR_SIDE[ir]==-window.side and window.side*req(first)<=-80:
                tags.append("opposite_command")
            if tags:
                subsequent=data[t:min(len(data),t+30)]
                rotation=data[t:min(len(data),t+60)]
                for tag in tags:
                    output.append(dict(mode=row["mode"],case=row["case"],normal=row["timed_success"],
                         event=tag,ms=t,duration_ms=elapsed,window=window.name,ir=f"{ir:04b}",prev_ir=f"{before['ir']:04b}",
                         signed_heading_error_deg=round(error,3),req_before=req(before),req_at=req(first),
                         applied_before=applied(before),applied_at=applied(first),protected_side_ms_next30=sum(x["protected_sides"] for x in subsequent),
                         signed_body_rotation_next60_deg=round(window.side*sum(x["yaw_deg_s"] for x in rotation)/1000,3),
                         request_left=first["req_left"],request_right=first["req_right"],
                         applied_left=first["pwm_left"],applied_right=first["pwm_right"],
                         body_heading_deg=first["body_heading_deg"],yaw_deg_s=first["yaw_deg_s"],
                         enc_diff_mm_s=first["enc_diff_mm_s"],enc_diff_mm=first["enc_diff_mm"],enc_trusted=first["enc_trusted"],
                         adjacent_projected=first["adjacent_projected"],progress_px=first["progress_px"],
                         body_x_px=first["body_x_px"],body_y_px=first["body_y_px"]))
        if ir in FIRM:
            last_firm=last["ms"]
            prior_side=IR_SIDE[ir]
        before=last
    return output


def interpretations(rows):
    summary=[]
    for r in rows:
        row,dense,found=r
        last_point=row["first_wrong_ms"] if row["first_wrong_ms"] is not None else row["first_departure_ms"]
        nearby=[e for e in found if last_point is not None and last_point-180<=e["ms"]<=last_point]
        sample=dense[min(len(dense)-1,int(last_point or 0))]
        prior=[d for d in dense[max(0,int(last_point or 0)-120):int(last_point or 0)] if d["race_contact"]]
        summary.append(dict(mode=row["mode"],case=row["case"],normal=row["timed_success"],failure_segment=row["failure_segment"],
           first_departure_ms=row["first_departure_ms"],first_wrong_ms=row["first_wrong_ms"],finish_class=row["finish_class"],
           center_cancellations=sum(e["event"]=="central_cancels_differential" for e in found),
           loss_changes=sum(e["event"]=="loss_changes_command" for e in found),
           opposite_changes=sum(e["event"]=="opposite_command" for e in found),
           center_with_unfinished_heading=sum(e["event"]=="central_cancels_differential" and e["signed_heading_error_deg"]>12 for e in found),
           center_with_past_heading=sum(e["event"]=="central_cancels_differential" and e["signed_heading_error_deg"]< -12 for e in found),
           guard_off_side_ms=row["guard_off_side_ms"],adjacent_events=row["adjacent_events"],
           max_active_yaw_deg_s=max(abs(x["yaw_deg_s"]) for x in dense),
           failure_ir=f"{sample['ir']:04b}" if last_point is not None else "",failure_yaw_deg_s=sample["yaw_deg_s"] if last_point is not None else None,
           failure_heading_deg=sample["body_heading_deg"] if last_point is not None else None,
           failure_enc_diff_mm_s=sample["enc_diff_mm_s"] if last_point is not None else None,
           failure_request_left=sample["req_left"] if last_point is not None else None,
           failure_request_right=sample["req_right"] if last_point is not None else None,
           failure_applied_left=sample["pwm_left"] if last_point is not None else None,
           failure_applied_right=sample["pwm_right"] if last_point is not None else None,
           observed_before_failure="|".join(sorted({e["event"] for e in nearby})),
           prior_on_tape_yaw_max_deg_s=max((abs(d["yaw_deg_s"]) for d in prior),default=None)))
    return summary


def run_audit(pool,out):
    _,old=conditions42()
    policies=[p for p in BASELINES if p.name in REFERENCE]
    mappings={k:Case(k,*old[k]) for k in AUDITED}
    jobs=[(p,mappings[k],"archive42",True,True) for p in policies for k in AUDITED]
    old_rows={(r["mode"],r["case"]):r for r in read_csv(ROOT/"results/sim42/independent.csv")}
    keys=("end_ms","finish_ms","lap_ms","reversal_count","first_departure_ms","first_wrong_ms")
    track=Track(ROOT/"track_model")
    saved=[]
    parity=[]
    details=[]
    (out/"archive_traces").mkdir(parents=True,exist_ok=True)
    for row,trace,_,_,dense in pool.map(one_lap,jobs,chunksize=1):
        r=old_rows[row["mode"],row["case"]]
        same=all(row[k]==(float(r[k]) if r[k] else None) for k in keys)
        if not same: raise AssertionError((row["mode"],row["case"],[k for k in keys if row[k]!=(float(r[k]) if r[k] else None)]))
        parity.append(dict(mode=row["mode"],case=row["case"],identical_fields=len(keys)))
        v=mappings[row["case"]].vehicle
        event=events(dense,row,track,v.sensor_fore_mm/1000/v.m_per_px(track.start))
        details.extend(event)
        saved.append((row,dense,event))
        if row["case"] in ("q02_pack_weak","q03_soft_right","q08_polarity") or (row["mode"]=="U-TURN" and row["case"] in ("q01_inertia_inner","q11_bursts")):
            rel=f'{row["mode"]}--{row["case"]}.csv'
            # Every 4ms plus complete 1ms windows around the primary failure and
            # the first event of each type retain both the trajectory and edges.
            boundary={int(row[k]) for k in ("first_departure_ms","first_wrong_ms","finish_ms") if row[k] is not None}
            for kind in ("central_cancels_differential","loss_changes_command","opposite_command"):
                hit=next((x["ms"] for x in event if x["event"]==kind),None)
                if hit is not None: boundary.add(hit)
            write_csv(out/"archive_traces"/rel,[x for x in dense if x["ms"]%8==0 or any(abs(x["ms"]-t)<=45 for t in boundary)])
    write_csv(out/"archive_events.csv",details)
    write_csv(out/"archive_causes.csv",interpretations(saved))
    write_csv(out/"archive_parity.csv",parity)
    print(f"Archive analysis: {len(parity)} exact episodes, {len(details)} events",flush=True)


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--jobs",type=int,default=8)
    a.add_argument("--out",type=Path,default=OUT)
    args=a.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libraries(WORK),)) as pool:
        run_audit(pool,args.out)


if __name__=="__main__":
    main()
