"""Scoring and telemetry for branch 35. Position labels stay on the Python side."""

from copy import copy
from functools import lru_cache
import math

from PIL import Image, ImageFilter

from controller35 import Controller35, MODES35
from encoder_model34 import WheelModel34
from experiment34 import EncoderTrial34


class Trial35(EncoderTrial34):
    def __init__(self,candidate,config,name):
        super().__init__(candidate,config,name)
        self.local_encoder=False
        if candidate.selection[0] in ("35","35-tune"):
            label=MODES35[candidate.selection[1]]
            self.local_encoder=label=="ENC-L"
            if label in ("ENC","ENC-L"):
                self.wheel=WheelModel34(config)
        if candidate.selection[0] in ("34","34-tune","35","35-tune"):
            self.controller_class=Controller35
        self.last=None
        self.upper_actions=self.local_attempts=self.unsafe_assist=0
        self.upper_events=[]
        self.last_local=None

    def step(self,controller,tick,raw):
        if self.wheel or self.controller_class is not Controller35:
            s=super().step(controller,tick,raw)
        else:
            s=controller.input(tick,raw,(0,0,0,0))
        self.last=s
        if self.local_encoder and not s.healthy and s.local_action&8:
            self.unsafe_assist+=1
        return s

    def observe(self,ms,raw,s,truth,mpp):
        if self.local_encoder:
            self.healthy+=s.healthy
        else:
            super().observe(ms,raw,s,truth,mpp)
        if self.controller_class is not Controller35:
            return
        upper=2700<=truth.progress<=3100
        self.upper_actions+= bool(s.local_action&2) and upper
        self.local_attempts+= bool(s.local_action&2)
        status=(s.local_state,s.local_action)
        if status!=self.last_local and (s.local_state or s.local_action):
            self.upper_events.append(dict(mode=self.label,case=self.case,ms=ms,progress_px=round(truth.progress,2),
                                          upper=int(upper),raw=raw,stage=s.local_state,action=s.local_action,
                                          healthy=s.healthy,reason=s.reason,req_left=s.req_left,req_right=s.req_right))
        self.last_local=status

    def trace(self,s):
        data=super().trace(s)
        if self.controller_class is Controller35:
            for key in ("history","stable_cap","center_ms","local_state","local_side","local_action",
                        "local_entries","hold_ms","brake_ms","assist_ms","local_ms","map_anchor_mm","odom_anchor_mm"):
                data[key]=getattr(s,key)
        return data

    def trace_context(self,car,truth,point,probes,mask):
        projected,_=truth.track.line.project(*point)
        return_bits=0
        if 2420<=truth.progress<=3220:
            for bit,probe in zip((8,4,2,1),probes):
                if mask.hit(*probe):
                    s,_=truth.track.line.project(*probe)
                    if 3790<=s<=4350:
                        return_bits|=bit
        return dict(yaw_deg_s=round(math.degrees(car.yaw),2),projection_px=round(projected,2),
                    return_probe_bits=return_bits)

    def summary(self):
        metrics=super().summary()
        s=self.last
        return {**metrics, "held_ms":getattr(s,"hold_ms",0), "local_ms":getattr(s,"local_ms",0),
                "brake_ms":getattr(s,"brake_ms",0),"actual_encoder_ms":getattr(s,"assist_ms",0),
                "local_entries":getattr(s,"local_entries",0),"local_action_samples":self.local_attempts,
                "upper_local_action_samples":self.upper_actions,"untrusted_encoder_assists":self.unsafe_assist}


@lru_cache(maxsize=30)
def optics35(track,vehicle):
    """Vary the reflectance footprint in RAM, retaining the supplied geometry and scoring masks."""
    mpp=vehicle.m_per_px(track.start)
    delta=round((vehicle.tape_width_mm/1000/mpp-track.start.tape_px)/2)
    delta=max(-6,min(6,delta))
    if not delta:
        return track.sensor
    size=2*abs(delta)+1
    image=Image.frombytes("L",track.size,track.sensor.data)
    filtered=image.filter(ImageFilter.MaxFilter(size) if delta>0 else ImageFilter.MinFilter(size))
    mask=copy(track.sensor)
    mask.data=filtered.tobytes()
    return mask
