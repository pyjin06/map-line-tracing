"""Ingest supplied measurements and assign whole video groups before fitting."""

from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import stat
from zipfile import ZipFile

import numpy as np


TRAIN = {"V17":"lap_04_05", "V18":"lap_04_05", "V03":"carry_22", "V09":"progressive_14",
         "V12":"fast_response_19", "V13":"ramp_02"}
HOLDOUT = ("V06", "V14", "V19", "V11")
MIDRUN = {"V04", "V11", "V16"}
CONDITIONAL = {"V08", "V10"}
UNMAPPED = {"V01", "V02", "V07", "V15"}


def rows(root, name):
    with (root/name).open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def read_json(root,name):
    return json.loads((root/name).read_text(encoding="utf-8-sig"))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def unzip(path, out):
    out = out.resolve()
    with ZipFile(path) as archive:
        for entry in archive.infolist():
            dest = (out/entry.filename).resolve()
            if not dest.is_relative_to(out) or stat.S_ISLNK(entry.external_attr>>16):
                raise ValueError(f"Invalid calibration ZIP entry {entry.filename}")
        archive.extractall(out)
    return out


def number(x):
    try:
        return float(x)
    except (TypeError,ValueError):
        return math.nan


def split(vid):
    if vid in TRAIN:
        return "train"
    if vid in HOLDOUT:
        return "holdout"
    return "diagnostic"


def project(matrix, x, y):
    v = matrix @ np.array([x,y,1.])
    return v[:2]/v[2] if abs(v[2])>1e-8 else np.full(2, np.nan)


class Dataset:
    def __init__(self, root):
        self.root = Path(root)
        self.provenance = read_json(root,"repository_provenance.json")
        self.summary = {r["video_id"]:r for r in rows(root,"video_summary.csv")}
        self.events = {r["video_id"]:r for r in rows(root,"visual_events.csv")}
        self.replays = {r["mode"]:r for r in rows(root,"legacy_replay_manifest.csv")}
        self.archived_results = {r["mode"]:r for r in rows(root,"legacy_nominal_summary.csv")}
        self.initial = {(r["video_id"],r["segment"]):r for r in rows(root,"calibration_candidates.csv")}
        self.comparisons = rows(root,"real_vs_sim_outcomes.csv")
        self.frames = defaultdict(list)
        transforms = rows(root,"camera_transforms.csv")
        self.camera = {(r["video_id"],int(r["frame"])):r for r in transforms}
        h = {(vid,f):np.array([float(r[f"h{i}{j}"]) for i in range(3) for j in range(3)]).reshape(3,3)
             for (vid,f),r in self.camera.items() if r["valid"]=="1"}
        records = rows(root,"frames_all.csv")
        reprojection = defaultdict(list)
        reasons = Counter()
        for r in records:
            vid = r["video_id"]
            frame = int(r["frame"])
            camera = h.get((vid,frame))
            valid = r["analysis_valid"]=="1" and r["drive_window"]=="1" and camera is not None and r["camera_valid"]=="1"
            r["fit_pose"] = valid and all(math.isfinite(number(r[k])) for k in ("x_map_px","y_map_px"))
            if r["fit_pose"]:
                x,y = number(r["x_img_px"]),number(r["y_img_px"])
                if math.isfinite(x+y):
                    estimate = project(camera,x,y)
                    reprojection[vid].append(float(np.linalg.norm(estimate-[number(r["x_map_px"]),number(r["y_map_px"])])))
            reasons[r["quality_flag"]] += 1
            self.frames[vid].append(r)
        if len(self.camera)!=len(records) or len(self.summary)!=len(self.frames) or len(self.events)!=len(self.frames):
            raise ValueError("Frame, homography, video, or event index does not reconcile")
        joints = defaultdict(list)
        for r in rows(root,"validation_samples.csv"):
            vid = r["video_id"]
            m = h.get((vid,int(r["frame"])))
            a,b = [project(m,number(r[f"{k}_x_img_px"]),number(r[f"{k}_y_img_px"])) for k in
                   ("manual","predicted")] if m is not None else (np.full(2,np.nan),)*2
            d = float(np.linalg.norm(a-b))
            if math.isfinite(d):
                joints[vid].append(d)
        axis = {r["video_id"]:number(r["axis_error_deg"]) for r in rows(root,"validation_pose_samples.csv")}
        landmarks = defaultdict(list)
        for r in rows(root,"camera_landmarks.csv"):
            d = number(r["residual_original_px"])
            if math.isfinite(d):
                landmarks[r["video_id"]].append(d)
        self.audit = []
        self.uncertainty = {}
        for vid, source_rows in self.frames.items():
            center_err = median(joints[vid]) if joints[vid] else None
            # Allow unknown camera elevation and the difference between a roof
            # centroid and the plant's chassis reference. These are weight floors.
            sigma = max(10., min(75., center_err if center_err is not None else 26.))
            sigma = math.hypot(sigma,14.)
            self.uncertainty[vid] = sigma
            residual = reprojection[vid]
            self.audit.append(dict(video=vid, split=split(vid), frames=len(source_rows),
                 review_frames=sum(r["drive_window"]=="1" for r in source_rows),
                 analysis_valid=sum(r["analysis_valid"]=="1" for r in source_rows),
                 usable_camera_pose=sum(r["fit_pose"] for r in source_rows),
                 camera_invalid=sum(self.camera[vid,int(r["frame"])]["valid"]!="1" for r in source_rows),
                 jump_flags=sum(r["progress_jump_flag"]=="1" for r in source_rows),
                 manual_center_count=len(joints[vid]), manual_center_median_map_px=center_err,
                 landmark_count=len(landmarks[vid]), landmark_median_original_px=median(landmarks[vid]) if landmarks[vid] else None,
                 given_h_vs_export_map_p95_px=float(np.quantile(residual,.95)) if residual else None,
                 manual_axis_error_deg=axis.get(vid), observation_sigma_map_px=sigma))
        upper_stops = sum(e["event_segment_visual"]=="upper_u" and "adjacent return line" in e["visual_event"]
                          for e in self.events.values())
        self.counts = dict(videos=len(self.frames), frames=len(records), drive=sum(r["drive_window"]=="1" for r in records),
                           accepted=sum(r["analysis_valid"]=="1" for r in records),
                           camera_valid=len(h), eligible_after_camera=sum(r["fit_pose"] for r in records),
                           supplied_initial_segments=len(self.initial), upper_adjacent_stop_videos=upper_stops,
                           logged_official=0, flags=dict(reasons))

    def mode(self,vid):
        video = self.summary[vid]
        if not video["branch_number"] or not video["mode_inferred"]:
            return None
        return f'{int(float(video["branch_number"])):02d}-{video["mode_inferred"]}'

    def mapping_rows(self):
        for r in self.comparisons:
            vid = r["video_id"]
            video = self.summary[vid]
            narrow = "conditional_zero_counter" if vid in CONDITIONAL else "alternate_layout" if vid=="V15" else (
                "mode_unknown" if vid=="V07" else "branch_unknown" if vid in ("V01","V02") else
                "partial_observation" if vid in MIDRUN else "filename_inferred")
            yield dict(video=vid, split=split(vid), group=TRAIN.get(vid,vid), track=video["layout"],
                       controller=r["sim_mode"], mapping=narrow, actual_hex_verified=0, official_timer_verified=0,
                       visual_route=int(video["geometric_route_visible"]), visual_end=video["visual_end_zone"],
                       event_label=self.events[vid]["visual_event"], chassis_cross_s=video["chassis_cross_to_cross_s"],
                       nominal_sensor_lap_s=r["sim_lap_s"], nominal_sensor_finish=r["sim_finish_class"],
                       allocated_to_development=int(split(vid)=="train" and vid not in UNMAPPED|CONDITIONAL|MIDRUN))
