"""Candidate layouts, checkpoint format and small NumPy inference runtime."""

from dataclasses import asdict, dataclass
from functools import lru_cache
import json
from pathlib import Path

import numpy as np

from .bridge import FIELDS, FRAMES

GROUPS={
    "ir":(0,1,2,3,4),
    "ir-encoder":(*range(5),*range(8,20)),
    "ir-history":tuple(range(8)),
    "sensor-history":tuple(range(20)),
    "motion-history":tuple(range(25)),
    "course":tuple(range(FIELDS)),
}


@dataclass(frozen=True)
class Layout:
    group: str
    frames: int

    def __post_init__(self):
        if self.group not in GROUPS or not 1<=self.frames<=FRAMES:
            raise ValueError(f"Unknown layout {self}")

    @property
    def fields(self):
        return GROUPS[self.group]

    @property
    def size(self):
        return self.frames*len(self.fields)

    @property
    def requires_encoder(self):
        return self.group not in ("ir","ir-history")

    @property
    def indices(self):
        return tuple(t*FIELDS+c for t in range(FRAMES-self.frames,FRAMES) for c in self.fields)

    def window(self,x):
        return x[..., -self.frames:,self.fields]


@dataclass(frozen=True)
class Spec:
    name: str
    family: str
    group: str
    frames: int
    hidden: tuple = ()
    encoding: str = "arc"
    teacher_selection: str = "pooled"

    @property
    def layout(self):
        return Layout(self.group,self.frames)


def designs():
    return (
        Spec("ridge-ir","ridge","ir",1),
        Spec("ridge-current-enc","ridge","ir-encoder",1),
        Spec("ridge-ir-64","ridge","ir-history",8),
        Spec("ridge-sensors-128","ridge","sensor-history",16),
        Spec("tree-motion-64","tree","motion-history",8,(6,)),
        Spec("mlp16-32","mlp","motion-history",4,(16,)),
        Spec("mlp32-64","mlp","motion-history",8,(32,)),
        Spec("mlp32-ir-64","mlp","ir-history",8,(32,)),
        Spec("mlp32-sensors-64","mlp","sensor-history",8,(32,)),
        Spec("mlp64x2-128","mlp","motion-history",16,(64,64)),
        Spec("mlp128x3-256","mlp","motion-history",32,(128,64,32)),
        Spec("tcn16-128","tcn","motion-history",16,(16,16)),
        Spec("rnn12-64","rnn","sensor-history",8,(12,)),
        Spec("mlp32-64-pair","mlp","motion-history",8,(32,),"pair"),
        Spec("mlp32-64-residual","mlp","motion-history",8,(32,),"residual"),
        Spec("mlp32-64-residual-ir","mlp","ir-history",8,(32,),"residual"),
        Spec("mlp32-64-mixed","mlp","motion-history",8,(32,),"mixed"),
        Spec("mlp-course-arc","mlp","course",8,(32,)),
        Spec("mlp-course-residual","mlp","course",8,(32,),"residual"),
    )


class Runtime:
    def __init__(self,spec,arrays):
        self.spec=spec
        self.layout=spec.layout
        self.arrays=arrays

    @property
    def params(self):
        return sum(x.size for x in self.arrays.values())

    def normalized(self,window):
        value=self.layout.window(window).astype(np.float32)/np.float32(127)
        return self.predict_window(value)

    def dense_state(self,window):
        if self.spec.family!="mlp":
            raise ValueError("PPO adaptation uses a frozen MLP backbone")
        value=(self.layout.window(window).astype(np.float32)/np.float32(127)).flatten()
        last=len(self.arrays)//2-1
        for i in range(last):
            value=np.maximum(self.arrays[f"w{i}"]@value+self.arrays[f"b{i}"],0)
        return value,self.arrays[f"w{last}"]@value+self.arrays[f"b{last}"]

    def predict_window(self,x):
        a=self.arrays
        if self.spec.family in ("mlp","ridge"):
            value=x.flatten()
            for i in range(len(a)//2):
                value=a[f"w{i}"]@value+a[f"b{i}"]
                if i+1<len(a)//2:
                    value=np.maximum(value,0)
            return value
        if self.spec.family=="tree":
            flat=x.flatten()
            i=0
            while a["index"][i]>=0:
                side=int(flat[int(a["index"][i])]>a["threshold"][i])
                i=int(a["children"][i,side])
            return a["values"][i]
        if self.spec.family=="rnn":
            projected=x@a["wx"].T+a["bx"]+a["bh"]
            h=np.zeros(a["wh"].shape[0],dtype=np.float32)
            for row in projected:
                h=np.tanh(row+a["wh"]@h)
            return a["head"]@h+a["bias"]
        if self.spec.family=="tcn":
            # At the last output the two causal 3-tap layers use seven frames.
            # Compute just the three first-layer locations needed by layer 2.
            padded=np.pad(x,((max(0,7-len(x)),0),(0,0)))
            at=(-5,-3,-1)
            first=np.stack([sum(a["c0"][:,:,j]@padded[i+j-2] for j in range(3))+a["d0"] for i in at])
            second=sum(a["c1"][:,:,i]@np.maximum(row,0) for i,row in enumerate(first))+a["d1"]
            return a["head"]@np.maximum(second,0)+a["bias"]
        raise ValueError(self.spec.family)

    def command(self,window):
        p=self.normalized(window)
        if not np.isfinite(p).all():
            return None
        return tuple(np.rint(np.clip(p,-5.,5.)*399).astype(np.int16))


def save(path,spec,arrays,metadata):
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    payload=dict(spec=asdict(spec),arrays={k:np.asarray(v).tolist() for k,v in arrays.items()},metadata=metadata)
    path.write_text(json.dumps(payload,separators=(",",":"),allow_nan=False)+"\n",encoding="utf-8",newline="\n")


@lru_cache(maxsize=32)
def load_runtime(path,bits=0):
    payload=json.loads(Path(path).read_text(encoding="utf-8"))
    raw=payload["spec"]
    raw["hidden"]=tuple(raw["hidden"])
    spec=Spec(**raw)
    runtime=Runtime(spec,{k:np.array(a,dtype=np.float32) for k,a in payload["arrays"].items()})
    if bits:
        from .quant import make_network
        runtime.network=make_network(runtime,bits)
    return runtime
