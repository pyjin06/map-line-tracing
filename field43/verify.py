"""Reproducible synthetic mechanics, parser and Windows notebook checks."""

import argparse
import csv
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
import shutil
import struct
from tempfile import TemporaryDirectory

import numpy as np

from .model import BASE, COLS, Start, Vehicle, load_trial, measured_geometry, replay, split, tune
from .motion import Calibration, delta16, diagnostics, encoder, meter
from .report import analyze, batch_report, write_csv, write_json
from .session import ROOT, Scanner, Session, link
from .telemetry import COLUMNS, METERS, PACKED, read_log
from .video import homography, synchronize, track_input, transform


def synthetic(folder, name, run, mode, cfg, role, extra_ms=0):
    car=Vehicle(cfg,Start(0,0,0,1))
    car.x=car.y=0
    counts=(2101,-2204,2152,-2158)
    initial=(65530,8,65527,12)
    travels=[0.,0.]
    rows=[]
    events=[]
    poses=[]
    drive_ms=1250 if mode.startswith("PWM") else 650
    begin=250+extra_ms
    stop=begin+drive_ms
    end=stop+750
    u=1.233
    for ms in range(end+1):
        stage=1 if ms<begin else 2 if ms<stop else 3
        p=METERS[mode] if stage==2 else (0,0)
        wheels=[(b+round(travels[i%2]*counts[i]/1000))&65535 for i,b in enumerate(initial)]
        record=dict(ms=ms,kind="sample",mode=mode,ir=6,req_left=p[0],req_right=p[1],applied_left=p[0],applied_right=p[1],
                    tim2=wheels[0],tim3=wheels[1],tim4=wheels[2],tim5=wheels[3],stage=stage,action=0,encoder_intervened=0,
                    finish_called=0,flags=0,stop_reason="",boot_id=1,run_id=run,uptime_ms="",reset_flags="0x00000000",
                    sample_drops=0,event_drops=0,peak_cycles=5)
        if ms%10==0:
            rows.append(record)
        if ms in (0,begin,stop,end):
            events.append(record|dict(kind="event",flags=4 if ms==end else 1 if ms==0 else 0,
                                      stop_reason="METER_DONE" if ms==end else ""))
        if ms%37==0:
            poses.append(dict(trial_id=name,video_time_s=u+ms/1000,axle_x_mm=car.x+36.,axle_y_mm=car.y+112.,
                              heading_deg=math.degrees(car.h),segment="meter",confidence=1,source="manual"))
        previous=car.vl,car.vr
        car.step(*p)
        for i,now in enumerate((car.vl,car.vr)):
            travels[i]+=(previous[i]+now)/2
    payload=b"".join(struct.pack("<Ihhhh4H4B",*(r[k] for k in PACKED)) for r in rows+events)
    file=folder/f"010000000200000003000000-1-{run}-{hashlib.sha256(payload).hexdigest()}.csv"
    write_csv(file,rows+events)
    pose=folder/f"{name}-pose.csv"
    write_csv(pose,poses)
    return dict(trial_id=name,role=role,session_id=f"session-{role}",battery_group=f"pack-cycle-{role}",vehicle_id="synthetic-car",
                synthetic=True,encoder_counts_1m=counts,mode=mode,log_path=str(file),pose_csv=str(pose),
                geometry={"wheel_track_mm":cfg.wheel_track_m*1000},sync_anchors=[dict(video_time_s=u,log_time_ms=0,uncertainty_ms=2),
                  dict(video_time_s=u+end/1000,log_time_ms=end,uncertainty_ms=2)])


def parser_checks(work, meta):
    path=Path(meta["log_path"])
    log=read_log(path)
    assert log.native_name_verified and log.usable and not log.issues
    assert log.merged()[0][0]["kind"]=="sample" and log.merged()[0][1]["kind"]=="event"
    assert log.samples[0]["uptime_ms"] is None and delta16(2,65535)==3 and delta16(65534,1)==-3
    summary=encoder(log,Calibration.from_trial(meta))
    assert any(r["left_raw"] for r in summary if r["left_raw"] is not None)
    assert all(r["unit"]=="count" and not r["trusted"] for r in encoder(log,Calibration()))
    wrong=encoder(log,Calibration((-1,1,1,-1),(.46,)*4))
    assert any("polarity_" in r["flags"] or "pair_" in r["flags"] for r in wrong)
    with path.open(encoding="utf-8-sig",newline="") as f:
        original=list(csv.DictReader(f))

    def load_variant(filename,rows):
        target=work/filename
        write_csv(target,rows)
        return read_log(target)

    shuffled=load_variant("event-first.csv",[r for r in original if r["kind"]=="event"]+[r for r in original if r["kind"]=="sample"])
    assert log.key==shuffled.key and len(shuffled.motion)==len(log.motion)
    conflict=original[:-1]+[original[-1]|{"tim2":"45"}]
    different=load_variant("conflict.csv",conflict)
    assert different.conflicts[-1]["differences"]["tim2"] and len(different.motion)==len(log.motion)
    ambiguous=load_variant("duplicate.csv",original[:1]+[original[0]|{"tim2":"10"}]+original[1:])
    assert len(ambiguous.motion)==len(log.motion)-1
    malformed=load_variant("malformed.csv",original[:2]+[original[2]|{"tim3":"bad"}]+original[3:])
    assert not malformed.usable and "damaged_row" in {r["code"] for r in malformed.issues}
    corrupt_name=work/(path.name[:-5]+("0" if path.name[-5]!="0" else "1")+".csv")
    shutil.copyfile(path,corrupt_name)
    assert not read_log(corrupt_name).native_name_verified and not read_log(corrupt_name).usable
    missing=load_variant("missing.csv",original[:4]+original[5:-1])
    assert {"regular_gap","stop_event_missing_or_invalid"}<={r["code"] for r in missing.issues}
    swapped=load_variant("swapped.csv",[original[1],original[0],*original[2:]])
    assert not swapped.usable and any(i["code"]=="timestamp_reversed" for i in swapped.issues)
    dropped=load_variant("drops.csv",[r|{"sample_drops":"7","event_drops":"2"} for r in original])
    assert {"sample_limit","event_drops"}<={r["code"] for r in dropped.issues}
    copied=work/"logs"
    copied.mkdir()
    shutil.copyfile(path,copied/path.name)
    shutil.copyfile(path,copied/"same-transport-copy.csv")
    candidates,errors=Scanner(copied).candidates()
    assert len(candidates)==1 and not errors and candidates[0][1].native_name_verified
    s=Session(work/"session.db")
    s.save(dict(trial_id="draft",mode="U-TURN",video_path="later.mp4"))
    try:
        link(s.trials()[0],log)
        raise AssertionError("Mismatch attached")
    except ValueError:
        pass
    s.save(link(dict(trial_id="draft",mode=log.metadata["mode"]),log))
    assert s.trials()[0]["log_key"]==log.key
    return dict(rows=len(log.samples),events=len(log.events),deduplicated=True,arrays_preserved=True,timestamp_checks=True,
                integrity_original_name_digest=True,good_encoder_samples=sum(r["trusted"] for r in summary),
                interleaved=True,conflict=True,gap=True,malformed=True,unmetered=True,wrong_sign=True,manual_link=True)


def video_checks(work):
    anchors=[dict(video_time_s=t,log_time_ms=177+1001*t,uncertainty_ms=14) for t in (1,2.5,6.0)]
    sync=synchronize(anchors)
    assert abs(sync.ms_per_second-1001)<1e-8 and abs(sync.intercept_ms-177)<1e-8
    assert synchronize(anchors[:1]).ms_per_second==1000
    points=[dict(image_x_px=x,image_y_px=y,floor_x_mm=3*x+7,floor_y_mm=2*y-5) for x,y in ((0,0),(100,0),(100,100),(0,100),(19,27))]
    h,e=homography(points)
    assert math.dist(transform(h,8,33),(31,61))<1e-8 and e<1e-8
    from PIL import Image
    frames=work/"frames"
    frames.mkdir()
    patch=np.random.default_rng(43).integers(0,255,(15,15),dtype=np.uint8)
    trajectory=((20,20),(27,23),(33,25),None,(36,29))
    for i,case in enumerate(trajectory):
        image=np.zeros((75,76),dtype=np.uint8)
        if case:
            x,y=case
            image[y-7:y+8,x-7:x+8]=patch
        Image.fromarray(image).save(frames/f"{i:03}.png")
    pts=work/"frame_pts.csv"
    write_csv(pts,[dict(frame=i,video_time_s=t) for i,t in enumerate((0,.035,.066,.090,.133))])
    result=track_input(frames,pts,"marker",20,20)
    assert [(r["axle_x_px"],r["axle_y_px"]) if r["confidence"] else None for r in result]==list(trajectory)
    g=measured_geometry(dict(geometry=dict(map_reference_x_px=100,map_reference_x_mm=79,map_reference_y_px=100,map_reference_y_mm=81)))
    assert g["map_scale_x_mm_px"]==.79 and g["map_scale_y_mm_px"]==.81
    return dict(offset_ms=sync.intercept_ms,fitted_ms_per_second=sync.ms_per_second,anchor_uncertainty_ms=sync.min_uncertainty_ms,
                homography_rmse_mm=e,variable_frame_timing=True,marker_loss_detected=True,frames_folder_tested=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=ROOT/"results/field43")
    parser.add_argument("--mock-csv",type=Path)
    parser.add_argument("--tk",action="store_true")
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    known=replace(BASE,top_speed_m_s=.79,motor_bias=.037,motor_rise_ms=83,coast_ms=107,turn_efficiency=.65,yaw_tau_ms=42,wheel_track_m=.111)
    with TemporaryDirectory(prefix="field43-") as directory:
        work=Path(directory)
        trials=[]
        for role,base,dt in (("train",1,0),("holdout",11,20)):
            for index,mode in enumerate(METERS):
                cfg=known if role=="train" else replace(known,top_speed_m_s=known.top_speed_m_s*.99)
                trials.append(synthetic(work,f"{role}-{mode.lower()}",base+index,mode,cfg,role,dt))
        parser_result=parser_checks(work,trials[0])
        loaded=[load_trial(t) for t in trials]
        seq=replay(loaded[0],known)
        assert seq[249,COLS.index("forward_m_s")]==0 and seq[1000,COLS.index("forward_m_s")]>0.30
        measurements={t.mode:meter(t.log,t.wheels) for t in loaded[:5]}
        assert set(measurements)==set(METERS) and all(r["stage3_samples"]>0 for r in measurements.values())
        assert measurements["ARC_LEFT"]["diff_steady"]<0<measurements["ARC_RIGHT"]["diff_steady"]
        assert measurements["PWM399"]["coast_distance_observed"]>0
        events,shadow=diagnostics(loaded[0].log,loaded[0].wheels)
        assert any(r["event"]=="stop_event" for r in events) and not any(r["approx_adjust_pwm"] is not None for r in shadow)
        hard=loaded[1].log.motion[50]
        hard.update(ir=1,req_left=300,req_right=120,stage=2)
        hard_log=replace(loaded[1].log,metadata={**loaded[1].log.metadata,"mode":"U-TURN"})
        assert diagnostics(hard_log,loaded[1].wheels)[1][50]["approx_adjust_pwm"] is not None
        hard.update(ir=6,req_left=300,req_right=300)
        result=tune(loaded,BASE)
        print(json.dumps(dict(status=result["status"],scores=result["holdout_scores"]),ensure_ascii=False),flush=True)
        assert result["accepted"] and result["data_origin"]=="synthetic"
        fitted=result["candidate"]
        tolerances={"top_speed_m_s":.05,"motor_bias":.025,"motor_rise_ms":15,"coast_ms":18,"yaw_tau_ms":14,
                    "turn_efficiency":.10}
        for k,bound in tolerances.items():
            assert abs(fitted[k]-getattr(known,k))<=bound,(k,fitted[k],getattr(known,k))
        assert not result["holdout_lap_evidence"] and "motor_fall_ms" not in result["identified"]
        no_hold=tune(loaded[:5],BASE)
        assert no_hold["status"]=="independent_validation_unavailable" and not no_hold["accepted"]
        forbidden=replace(loaded[-1],meta=loaded[-1].meta|{"battery_group":"pack-cycle-train"})
        try:
            split([*loaded[:-1],forbidden])
            raise AssertionError("Battery group leakage")
        except ValueError:
            pass
        try:
            split([*loaded,loaded[0]])
            raise AssertionError("Duplicate trace leakage")
        except ValueError:
            pass
        gui=False
        if args.tk:
            import tkinter as tk
            from .gui import App
            root=tk.Tk()
            root.withdraw()
            app=App(root,Session(work/"gui.db"),work,watch=False)
            app.vars["trial_id"].set("tk-smoke")
            saved=app.save()
            assert saved["trial_id"]=="tk-smoke"
            root.update_idletasks()
            app.close()
            gui=True
        mock=None
        if args.mock_csv:
            log=read_log(args.mock_csv)
            assert log.native_name_verified and log.usable and log.metadata["mode"]=="PWM200"
            mock=dict(mode=log.metadata["mode"],samples=len(log.samples),events=len(log.events),
                      identity_verified=log.native_name_verified,source="C mock HAL -> T37 -> original PowerShell Save-T37")
        report_dir=args.out/"synthetic-openloop"
        report_dir.mkdir(exist_ok=True)
        write_json(report_dir/"fit.json",result)
        batch_report(loaded,report_dir,result)
        analyze(loaded[-1],args.out/"synthetic-arc",replace(BASE,**fitted))
        write_json(args.out/"verification.json",dict(input_type="synthetic and original C mock, no real board data",gui_hidden_smoke=gui,
                   original_receiver_mock=mock,parser=parser_result,video=video_checks(work),known=asdict(known),
                   fitted=fitted,tolerances=tolerances,estimate_errors={k:fitted[k]-getattr(known,k) for k in tolerances},
                   five_meter_modes=True,shadow=True,whole_run_holdout=True,no_holdout=no_hold["status"]))
        print("43 verification passed",flush=True)


if __name__=="__main__":
    main()
