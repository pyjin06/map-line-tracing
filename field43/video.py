"""Import manual or external tracking rows in a declared floor coordinate system."""

import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import shutil
import subprocess

import numpy as np


POSE_FIELDS = ("trial_id", "video_time_s", "log_time_ms", "axle_x_mm", "axle_y_mm", "heading_deg", "sensor_x_mm",
               "sensor_y_mm", "segment", "confidence", "source", "axle_x_px", "axle_y_px")


@dataclass(frozen=True)
class Sync:
    intercept_ms: float
    ms_per_second: float
    observed_residual_ms: float
    min_uncertainty_ms: float
    anchors: int
    first_video_s: float
    last_video_s: float

    def log_time(self, seconds):
        return self.intercept_ms + self.ms_per_second*seconds


def synchronize(anchors):
    if not anchors:
        raise ValueError("영상/로그 공통 이벤트 기준점이 필요합니다")
    v, t, u = (np.asarray([float(r[k]) for r in anchors]) for k in ("video_time_s", "log_time_ms", "uncertainty_ms"))
    if any(not np.isfinite(a).all() for a in (v,t,u)) or np.any(u<=0):
        raise ValueError("동기화 시간은 유한하며 불확실성은 양수여야 합니다")
    order=np.argsort(v)
    v,t,u=(a[order] for a in (v,t,u))
    if len(v)>1 and not (np.all(np.diff(v)>0) and np.all(np.diff(t)>0)):
        raise ValueError("동기화 기준점의 양쪽 시각 순서가 맞지 않습니다")
    if len(v)==1:
        slope, offset=1000., t[0]-1000*v[0]
    else:
        c=np.average(v,weights=1/u**2)
        matrix=np.column_stack((np.ones(len(v)),v-c))
        origin,slope=np.linalg.lstsq(matrix/u[:,None],t/u,rcond=None)[0]
        offset=origin-slope*c
    residual=float(np.max(np.abs(t-(slope*v+offset))))
    return Sync(float(offset),float(slope),residual,max(residual,float(np.max(u))),len(v),float(v[0]),float(v[-1]))


def homography(points):
    """Normalized DLT for fixed camera marks on the floor plane."""
    if len(points)<4:
        raise ValueError("바닥 기준점은 최소 4개가 필요합니다")
    src=np.array([[p["image_x_px"],p["image_y_px"]] for p in points],dtype=float)
    dst=np.array([[p["floor_x_mm"],p["floor_y_mm"]] for p in points],dtype=float)

    def normalize(a):
        mean=a.mean(axis=0)
        spread=np.linalg.norm(a-mean,axis=1).mean()
        if not np.isfinite(a).all() or spread<1e-12:
            raise ValueError("바닥 기준점의 범위를 확인하세요")
        s=math.sqrt(2)/spread
        return (a-mean)*s,np.array([[s,0,-s*mean[0]],[0,s,-s*mean[1]],[0,0,1]])

    x,ts=normalize(src)
    y,td=normalize(dst)
    a=[]
    for (p,q),(u,v) in zip(x,y):
        a.extend(((p,q,1,0,0,0,-u*p,-u*q,-u),(0,0,0,p,q,1,-v*p,-v*q,-v)))
    if np.linalg.matrix_rank(a)<8:
        raise ValueError("호모그래피 기준점이 퇴화했습니다. 바닥의 서로 떨어진 점을 선택하세요")
    _,_,vh=np.linalg.svd(a)
    h=np.linalg.inv(td)@vh[-1].reshape(3,3)@ts
    if np.linalg.matrix_rank(h)!=3:
        raise ValueError("호모그래피가 유효하지 않습니다")
    err=[math.dist(transform(h,*p),q) for p,q in zip(src,dst)]
    return h,float(np.sqrt(np.mean(np.square(err))))


def transform(h, x, y):
    u,v,w=h@np.array((x,y,1.))
    if not np.isfinite(w) or abs(w)<1e-10:
        raise ValueError("바닥으로 변환할 수 없는 영상 점입니다")
    return float(u/w),float(v/w)


def read_poses(path, trial_id, *, sync=None, projection=None):
    if not path:
        return []
    poses=[]
    with Path(path).open(encoding="utf-8-sig",newline="") as f:
        table=csv.DictReader(f)
        if not table.fieldnames or not {"trial_id","source","confidence"}<=set(table.fieldnames):
            raise ValueError("영상 CSV에는 trial_id, source, confidence 열이 필요합니다")
        for row in table:
            if row["trial_id"]!=trial_id:
                continue
            values={}
            for k in POSE_FIELDS:
                if k in ("trial_id","source","segment"):
                    values[k]=row.get(k) or ""
                else:
                    value=(row.get(k) or "").strip()
                    values[k]=float(value) if value else None
                    if values[k] is not None and not math.isfinite(values[k]):
                        raise ValueError(f"영상 CSV {table.line_num}행 {k} 값이 유한하지 않습니다")
            if values["source"] not in ("manual","auto") or values["confidence"] is None or not 0<=values["confidence"]<=1:
                raise ValueError(f"영상 CSV {table.line_num}행 source/confidence 확인")
            if values["video_time_s"] is not None and sync:
                values["offset_consistency_ms"]=(values["log_time_ms"]-sync.log_time(values["video_time_s"]) if values["log_time_ms"] is not None else None)
                values["log_time_ms"]=sync.log_time(values["video_time_s"])
                values["sync_uncertainty_ms"]=sync.min_uncertainty_ms
                values["sync_extrapolated"]=int(not sync.first_video_s<=values["video_time_s"]<=sync.last_video_s)
            else:
                values["sync_uncertainty_ms"]=None
                values["sync_extrapolated"]=None
                values["offset_consistency_ms"]=None
            if values["axle_x_mm"] is None and values["axle_y_mm"] is None and projection is not None:
                x,y=values["axle_x_px"],values["axle_y_px"]
                if x is not None and y is not None:
                    values["axle_x_mm"],values["axle_y_mm"]=transform(projection,x,y)
            poses.append(values)
    timed=[r["log_time_ms"] for r in poses if r["log_time_ms"] is not None]
    if any(b<=a for a,b in zip(timed,timed[1:])):
        raise ValueError("동기화된 영상 좌표는 엄격한 시간순이어야 합니다")
    return poses


def frame_pts(path):
    tool=shutil.which("ffprobe")
    if not tool:
        raise ValueError("ffprobe 미설치. PTS를 포함한 외부 좌표 CSV 또는 수동 시각을 사용하세요")
    result=subprocess.run([tool,"-v","error","-select_streams","v:0","-show_frames",
                           "-show_entries","frame=pts_time,best_effort_timestamp_time","-of","json",str(path)],
                          capture_output=True,text=True,encoding="utf-8",check=True)
    frames=json.loads(result.stdout)["frames"]
    return [dict(frame=i,video_time_s=r.get("pts_time") or r.get("best_effort_timestamp_time"),
                 source="pts" if r.get("pts_time") else "best_effort") for i,r in enumerate(frames)]


def track_marker(frames, points, trial_id, x, y, radius=7, search=24):
    """Conservative fixed-camera patch tracker. Never estimates floor pose or heading."""
    template=None
    for index,(image,t) in enumerate(zip(frames,points)):
        image=np.asarray(image,dtype=np.float32)
        h,w=image.shape
        if not (radius<=x<w-radius and radius<=y<h-radius):
            raise ValueError("추적 시작 마커가 영상 가장자리에 가깝습니다")
        if template is None:
            template=image[y-radius:y+radius+1,x-radius:x+radius+1]
            template=template-template.mean()
            if float(template.std())<5:
                raise ValueError("추적 시작 마커의 명암 차이가 부족합니다")
            template=template/template.std()
        x0,x1=max(radius,x-search),min(w-radius-1,x+search)
        y0,y1=max(radius,y-search),min(h-radius-1,y+search)
        region=image[y0-radius:y1+radius+1,x0-radius:x1+radius+1]
        windows=np.lib.stride_tricks.sliding_window_view(region,template.shape)
        centered=windows-windows.mean(axis=(-2,-1),keepdims=True)
        sd=centered.std(axis=(-2,-1))
        scores=(centered*template).mean(axis=(-2,-1))/np.maximum(sd,1.)
        j,i=np.unravel_index(np.argmax(scores),scores.shape)
        top=float(scores[j,i])
        rivals=scores.copy()
        rivals[max(0,j-3):j+4,max(0,i-3):i+4]=-1
        margin=top-float(rivals.max())
        accepted=top>=.80 and margin>=.07
        yield dict(trial_id=trial_id,frame=index,video_time_s=t,source="auto",confidence=round(max(0,min(1,top)),3) if accepted else 0,
                   axle_x_px=x0+i if accepted else None,axle_y_px=y0+j if accepted else None,
                   tracking_margin=round(margin,4),status="unreviewed_marker" if accepted else "lost_or_ambiguous")
        if accepted:
            x,y=x0+i,y0+j


def track_input(source, pts_file, trial_id, x, y, radius=7, search=24):
    if not 3<=radius<=18 or not 4<=search<=48:
        raise ValueError("추적 radius 3–18, search 4–48 범위를 사용하세요")
    source=Path(source)
    if pts_file:
        with Path(pts_file).open(encoding="utf-8-sig",newline="") as f:
            rows=list(csv.DictReader(f))
    elif source.is_dir():
        raise ValueError("프레임 폴더에는 --pts가 필요합니다")
    else:
        rows=frame_pts(source)
    if not rows or any(int(r["frame"])!=i for i,r in enumerate(rows)):
        raise ValueError("PTS CSV의 frame은 0부터 연속이어야 합니다")
    pts=[float(r["video_time_s"]) for r in rows]
    if any(not math.isfinite(t) for t in pts) or any(b<=a for a,b in zip(pts,pts[1:])):
        raise ValueError("PTS는 유한하고 증가해야 합니다")
    if source.is_dir():
        from PIL import Image
        paths=sorted(p for p in source.iterdir() if p.suffix.lower() in (".png",".jpg",".jpeg"))
        if len(paths)!=len(pts):
            raise ValueError("프레임 이미지 수와 PTS 수가 다릅니다")

        def pictures():
            for p in paths:
                with Image.open(p) as f:
                    yield np.asarray(f.convert("L"))

        return list(track_marker(pictures(),pts,trial_id,x,y,radius,search))
    try:
        import cv2
    except ImportError as ex:
        raise ValueError("동영상 직접 추적에는 선택 의존성 opencv-python이 필요합니다. PTS와 이미지 폴더로도 추적할 수 있습니다") from ex
    capture=cv2.VideoCapture(str(source))
    try:
        def frames():
            for _ in pts:
                ok,frame=capture.read()
                if not ok:
                    raise ValueError("동영상 프레임이 PTS 수보다 적습니다")
                yield cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        output=list(track_marker(frames(),pts,trial_id,x,y,radius,search))
        if capture.read()[0]:
            raise ValueError("동영상 프레임이 PTS 수보다 많습니다")
        return output
    finally:
        capture.release()
