"""Review supplied tape masks without changing the original track or painting gaps."""

from dataclasses import dataclass
import hashlib
import math

import numpy as np
from PIL import Image, ImageFilter

from track import zone
from .data import TRAIN


GEOMETRY_BASELINES = ("train_consensus", "supplied_consensus", "upper_only", "lower_only",
                      "tape_edges_in2", "tape_edges_out2")
EXPORTED_MASKS = (*GEOMETRY_BASELINES, "V15")


@dataclass
class Optics:
    array: np.ndarray

    def __post_init__(self):
        self.height, self.width = self.array.shape
        self.data = np.ascontiguousarray(self.array, dtype=np.uint8).tobytes()

    def hit(self,x,y):
        x,y=math.floor(x+.5),math.floor(y+.5)
        return 0<=x<self.width and 0<=y<self.height and self.data[y*self.width+x]!=0


def read(path, size):
    with Image.open(path) as image:
        if image.size!=size or image.mode!="L":
            raise ValueError(f"Unexpected calibration mask {path.name}")
        mask=np.array(image)
    if not set(np.unique(mask))<={0,255}:
        raise ValueError(f"Expected binary 255-on-tape map: {path.name}")
    return mask!=0


def intervals(row):
    edges=np.flatnonzero(np.diff(np.r_[False,row,False]))
    return list(zip(edges[::2].tolist(), edges[1::2].tolist()))


def components(mask):
    """8-connected component areas and a label grid, from row runs."""
    parent, parts, prior = [], [], []
    def root(i):
        while parent[i]!=i:
            parent[i]=parent[parent[i]]
            i=parent[i]
        return i
    for iy,row in enumerate(mask):
        runs=[]
        j=0
        for lo,hi in intervals(row):
            cur=len(parent)
            parent.append(cur)
            new=(lo,hi,cur)
            runs.append(new)
            parts.append((iy,*new))
            while j<len(prior) and prior[j][1]<lo: j+=1
            k=j
            while k<len(prior) and prior[k][0]<=hi:
                parent[root(prior[k][2])]=root(cur)
                k+=1
        prior=runs
    labels=np.full(mask.shape,-1,dtype=np.int32)
    areas={}
    for y,lo,hi,i in parts:
        r=root(i)
        areas[r]=areas.get(r,0)+hi-lo
        labels[y,lo:hi]=r
    return labels,areas


def gap(mask):
    rows=[]
    for y in range(360,511,5):
        runs=[(a+60,b+60) for a,b in intervals(mask[y,60:340]) if b-a>=6]
        if len(runs)>=2:
            (a,b),(c,d)=runs[:2]
            rows.append((y,c-b,(c+d-a-b)/2))
    return rows


def station_rows(track, mask):
    line=track.line
    vectors=np.column_stack((line.x,line.y))
    offsets=np.arange(-61,62)
    for i in range(0,len(line.s),10):
        p=vectors[i]
        t=vectors[(i+5)%len(vectors)]-vectors[(i-5)%len(vectors)]
        normal=np.array([-t[1],t[0]]) / np.linalg.norm(t)
        points=(p+offsets[:,None]*normal).round().astype(int)
        x,y=points.T
        inside=(x>=0)&(x<mask.shape[1])&(y>=0)&(y<mask.shape[0])
        tape=np.zeros(len(points),dtype=bool)
        tape[inside]=mask[y[inside],x[inside]]
        # Match the existing ordered station to observed support nearby. This
        # chart never manufactures a new continuous centerline.
        spans=[(a,b) for a,b in intervals(tape) if b-a>=4]
        closest=min(spans,key=lambda p: abs((p[0]+p[1]-1)/2-61), default=None)
        present=closest is not None and abs((closest[0]+closest[1]-1)/2-61)<=43
        width=closest[1]-closest[0] if present else None
        displacement=(closest[0]+closest[1]-1)/2-61 if present else None
        yield dict(s_px=round(float(line.s[i]),4),region=zone(float(line.s[i]),line.length),
                   supported=int(present),width_px=width,center_normal_offset_px=displacement)


def mask_audit(track, name, array, nominal, finish, alternate=False):
    label,area=components(array)
    start=label[int(track.start.y),int(track.start.x)]
    start_pixels=area.get(start,0)
    main=label==start if start>=0 else np.zeros_like(array)
    stations=list(station_rows(track,main))
    missed=[s for s in stations if not s["supported"]]
    coverage=(len(stations)-len(missed))/len(stations)
    stripe=float((array&finish).sum()/finish.sum())
    gaps=gap(array)
    gaps_min=min((g[1] for g in gaps),default=None)
    centers_min=min((g[2] for g in gaps),default=None)
    start_forward=main[int(track.start.y)+18,int(track.start.x)]
    start_back=main[int(track.start.y)-18,int(track.start.x)]
    starts_correctly=bool(start>=0 and start_forward and start_back)
    eligible=starts_correctly and coverage>=.94 and stripe>=.52 and gaps_min is not None and gaps_min>=8 and not alternate
    return dict(geometry=name,layout="angular" if alternate else "rounded", pixels=int(array.sum()),
                source_iou=float((array&nominal).sum()/(array|nominal).sum()),
                components_over_60=sum(n>60 for n in area.values()), largest_component=max(area.values(), default=0),
                start_component_size=start_pixels, start_at_stripe=int(start>=0), stripe_overlap=stripe,
                connected_in_start_direction=int(starts_correctly), ordered_station_coverage=coverage,
                unsupported_stations=len(missed), lower_station_coverage=np.mean([s["supported"] for s in stations if s["region"]=="lower_u"]),
                upper_station_coverage=np.mean([s["supported"] for s in stations if s["region"]=="upper_u"]),
                upper_gap_rows=len(gaps),upper_edge_gap_px=gaps_min,upper_center_gap_px=centers_min,
                fit_eligible=int(eligible), mask_sha256=hashlib.sha256(array.tobytes()).hexdigest()),stations,gaps


def geometries(track,source):
    sensor=np.frombuffer(track.sensor.data,dtype=np.uint8).reshape(track.size[::-1])!=0
    finish=np.frombuffer(track.finish.data,dtype=np.uint8).reshape(track.size[::-1])!=0
    candidates={f"V{i:02d}":read(source/f"V{i:02d}_ground_dark_candidate.png",track.size) for i in range(1,20)}
    received=read(source/"rounded_consensus_candidate.png",track.size)
    # One geometry vote per training group. Sample-specific visibility maps
    # are absent, so zeros remain zeros rather than being painted back in.
    votes=[]
    for group in dict.fromkeys(TRAIN.values()):
        relevant=[candidates[v] for v,g in TRAIN.items() if g==group]
        votes.append(np.mean(relevant,axis=0))
    train_mask=np.mean(votes,axis=0)>=.67
    arrays={"nominal":sensor, "supplied_consensus":received, "train_consensus":train_mask, **candidates}
    # Replace disjoint rectangles using only original or observed pixels.
    # Broken seams fail the connectivity review instead of being bridged.
    for key,(ys,xs) in {"upper_only":(slice(350,524),slice(48,350)),
                        "lower_only":(slice(978,1305),slice(280,589))}.items():
        patch=sensor.copy()
        patch[ys,xs]=train_mask[ys,xs]
        arrays[key]=patch
    # Width-only perturbations of the original edge, ±2 px in a 5×5 window.
    # Keep the finish stripe pixels intact and use the same pose scale.
    tape=Image.fromarray(sensor.astype(np.uint8)*255)
    for name,kernel in (("tape_edges_in2",ImageFilter.MinFilter(5)),
                        ("tape_edges_out2",ImageFilter.MaxFilter(5))):
        width=np.asarray(tape.filter(kernel))!=0
        width[finish]=sensor[finish]
        arrays[name]=width
    audit,stations,gaps=[],[],[]
    for name,array in arrays.items():
        a,s,g=mask_audit(track,name,array,sensor,finish,name=="V15")
        audit.append(a)
        if name=="nominal" or name in EXPORTED_MASKS:
            stations.extend(dict(geometry=name,**r) for r in s)
        gaps.extend(dict(geometry=name,y_px=y,edge_gap_px=edge,center_gap_px=center) for y,edge,center in g)
    return arrays,audit,stations,gaps


def export(mask,path):
    Image.fromarray(np.asarray(mask,dtype=np.uint8)*255).save(path)
