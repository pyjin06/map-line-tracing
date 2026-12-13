"""Symmetric INT8/INT16 weights with integer activations and exact C parity."""

from dataclasses import dataclass
import ctypes as ct
from pathlib import Path

import numpy as np

from .bridge import Layer, Network


@dataclass
class QuantLayer:
    w: np.ndarray
    bias: np.ndarray
    multiplier: int
    max_accumulator: int
    max_product: int


class Quantized:
    def __init__(self,indices,layers,bits):
        self.indices=tuple(indices)
        self.layers=layers
        self.bits=bits
        self.c_indices=(ct.c_uint16*len(indices))(*indices)
        self.c_layers=(Layer*len(layers))(*(Layer(q.w.shape[1],q.w.shape[0],bits,q.multiplier,
                    q.w.ctypes.data,q.bias.ctypes.data_as(ct.POINTER(ct.c_int64))) for q in layers))
        self.struct=Network(len(indices),len(layers),self.c_indices,self.c_layers)
        self.pointer=ct.pointer(self.struct)

    def exact(self,x):
        v=np.ravel(x)[list(self.indices)].astype(np.int64)
        for i,l in enumerate(self.layers):
            t=(l.w.astype(np.int64)@v+l.bias)*l.multiplier
            v=np.sign(t)*((np.abs(t)+(1<<23))>>24)
            v=np.clip(v,0 if i+1<len(self.layers) else -32767,32767)
        return v.astype(np.int16)

    @property
    def weights_bytes(self):
        return sum(q.w.nbytes+q.bias.nbytes for q in self.layers)

    @property
    def macs(self):
        return sum(q.w.size for q in self.layers)

    def stats(self):
        return dict(bits=self.bits,inputs=len(self.indices),macs=self.macs,weight_and_bias_bytes=self.weights_bytes,
                    exported_index_bytes=2*len(self.indices),max_accumulator=max(l.max_accumulator for l in self.layers),
                    max_product=max(l.max_product for l in self.layers),hidden_activation_scale=1024,output_pwm_scale=399)


def make_network(runtime,bits):
    if runtime.spec.family not in ("mlp","ridge") or bits not in (8,16):
        raise ValueError("Fixed-point export supports the dense and linear candidates")
    layers=[]
    count=len(runtime.arrays)//2
    peak=(1<<(bits-1))-1
    q_in=127
    for i in range(count):
        a=runtime.arrays[f"w{i}"].astype(np.float64)
        b=runtime.arrays[f"b{i}"].astype(np.float64)
        q_out=399 if i+1==count else 1024
        # Put a lower bound on weight scale so the Q24 multiplier stays nonzero.
        scale=max(float(np.max(np.abs(a)))/peak,q_in/(q_out*(1<<24)))
        w=np.ascontiguousarray(np.clip(np.rint(a/scale),-peak,peak).astype(np.int8 if bits==8 else np.int16))
        bias=np.ascontiguousarray(np.rint(b*q_in/scale).astype(np.int64))
        mul=round(scale*q_out/q_in*(1<<24))
        bound=int(np.max(np.sum(np.abs(w.astype(np.int64)),axis=1)*(127 if i==0 else 32767)+np.abs(bias)))
        product=bound*mul
        if not 0<mul<2**31 or product+(1<<23)>=2**63:
            raise ValueError("Fixed-point configuration cannot satisfy the int64 bound")
        layers.append(QuantLayer(w,bias,mul,bound,product))
        q_in=q_out
    return Quantized(runtime.layout.indices,layers,bits)


def export_header(network,path):
    bits=network.bits
    data=["/* Generated host research weights. No firmware image is supplied. */", "#pragma once", '#include "inference.h"']

    def array(name,dtype,values):
        values=list(values)
        body="\n".join("    "+", ".join(map(str,values[i:i+16]))+"," for i in range(0,len(values),16))
        data.append(f"static const {dtype} {name}[] = {{\n{body}\n}};")

    array("ai43_features","uint16_t",network.indices)
    for i,q in enumerate(network.layers):
        array(f"ai43_weight_{i}",f"int{bits}_t",q.w.ravel())
        array(f"ai43_bias_{i}","int64_t",q.bias)
    data.append("static const AI43Layer ai43_layers[] = {")
    for i,q in enumerate(network.layers):
        data.append(f"    {{{q.w.shape[1]}, {q.w.shape[0]}, {bits}, {q.multiplier}, ai43_weight_{i}, ai43_bias_{i}}},")
    data.append("};")
    data.append(f"static const AI43Network ai43_exported = {{{len(network.indices)}, {len(network.layers)}, ai43_features, ai43_layers}};")
    Path(path).write_text("\n".join(data)+"\n",encoding="utf-8",newline="\n")
