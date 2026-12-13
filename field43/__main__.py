"""Command-line entry points for the field notebook, conversion and model fit."""

import argparse
import json
from pathlib import Path
import subprocess

from .session import FIELD, LOGS


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="command",required=True)
    gui=sub.add_parser("gui")
    gui.add_argument("--db",type=Path,default=FIELD/"trials.sqlite3")
    gui.add_argument("--logs",type=Path,default=LOGS)
    report=sub.add_parser("report")
    report.add_argument("manifest",type=Path)
    report.add_argument("trial_id")
    report.add_argument("--out",type=Path,default=FIELD/"cli-report")
    report.add_argument("--candidate",type=Path)
    fit=sub.add_parser("fit")
    fit.add_argument("manifest",type=Path)
    fit.add_argument("--out",type=Path,default=FIELD/"fit")
    pts=sub.add_parser("pts")
    pts.add_argument("video",type=Path)
    pts.add_argument("out",type=Path)
    tracking=sub.add_parser("track")
    tracking.add_argument("source",type=Path)
    tracking.add_argument("trial_id")
    tracking.add_argument("x",type=int)
    tracking.add_argument("y",type=int)
    tracking.add_argument("out",type=Path)
    tracking.add_argument("--pts",type=Path)
    tracking.add_argument("--radius",type=int,default=7)
    tracking.add_argument("--search",type=int,default=24)
    firmware=sub.add_parser("firmware")
    firmware.add_argument("--out",type=Path,default=FIELD/"firmware-inventory.json")
    firmware.add_argument("--copy",type=Path)
    args=parser.parse_args()
    try:
        if args.command=="gui":
            from .gui import launch
            launch(args.db,args.logs)
            return
        if args.command=="firmware":
            from .firmware import catalog
            # Inventory also works before numerical Python dependencies are installed.
            args.out.parent.mkdir(parents=True,exist_ok=True)
            args.out.write_text(json.dumps(catalog(args.copy),indent=2)+"\n",encoding="utf-8",newline="\n")
            print(args.out)
            return
        from .model import BASE, config, load_trial, read_manifest, tune
        from .report import analyze, batch_report, write_csv, write_json
        if args.command in ("pts","track"):
            from .video import frame_pts,track_input
            args.out.parent.mkdir(parents=True,exist_ok=True)
            records=frame_pts(args.video) if args.command=="pts" else track_input(
                args.source,args.pts,args.trial_id,args.x,args.y,args.radius,args.search)
            write_csv(args.out,records)
            print(args.out)
            return
        data=read_manifest(args.manifest)
        args.out.mkdir(parents=True,exist_ok=True)
        if args.command=="report":
            meta=next((r for r in data["trials"] if r["trial_id"]==args.trial_id),None)
            if not meta or not meta.get("log_path"):
                raise ValueError("선택한 시험의 37번 CSV가 필요합니다")
            settings=config(json.loads(args.candidate.read_text(encoding="utf-8-sig"))) if args.candidate else None
            print(analyze(load_trial(meta),args.out,settings))
        else:
            loaded=[]
            missing={}
            for row in data["trials"]:
                try:
                    if not row.get("log_path"):
                        raise ValueError("No attached log")
                    loaded.append(load_trial(row))
                except (OSError,ValueError,TypeError,KeyError) as ex:
                    missing[row["trial_id"]]=str(ex)
            baseline=config(data["baseline"]) if "baseline" in data else BASE
            result=tune(loaded,baseline)
            result["ignored"].update(missing)
            write_json(args.out/"fit.json",result)
            # This file remains a candidate even when independent validation fails.
            if result["candidate"]:
                selected={k:result["candidate"][k] for k in ("top_speed_m_s","motor_bias","motor_rise_ms","motor_fall_ms",
                          "coast_ms","wheel_track_m","turn_efficiency","yaw_tau_ms","skid_loss","pwm_deadband")}
                write_json(args.out/"candidate-config.json",dict(status=result["status"],candidate_accepted=result["accepted"],
                           data_origin=result["data_origin"],parameters=selected,holdout_lap_evidence=result["holdout_lap_evidence"]))
            else:
                write_json(args.out/"candidate-config.json",dict(status=result["status"],candidate_accepted=False,parameters=None))
            batch_report(loaded,args.out,result)
            print(f'{result["status"]} · {args.out/"report.html"}')
    except (ValueError,OSError,KeyError,TypeError,RuntimeError,ImportError,subprocess.SubprocessError) as ex:
        parser.exit(1,f"43번: {ex}\n")


if __name__=="__main__":
    main()
