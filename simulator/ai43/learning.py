"""Teacher datasets, observability probes and supervised CPU training."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from handoff41 import read_csv
from simulate import write_csv

from .models import Layout, Runtime, save
from .trial import LIMIT, STRAIGHTS, ZONES_NAMES


@dataclass
class Data:
    x: np.ndarray
    teacher: np.ndarray
    base: np.ndarray
    ir: np.ndarray
    sector: np.ndarray
    trust: np.ndarray
    episode: np.ndarray
    tick: np.ndarray
    teacher_id: np.ndarray
    success: np.ndarray

    def extend(self,other):
        offset=int(self.episode.max())+1 if len(self.episode) else 0
        return Data(*(np.concatenate((getattr(self,k),getattr(other,k)+(offset if k=="episode" else 0)))
                      if k!="teacher_id" else np.concatenate((self.teacher_id,other.teacher_id))
                      for k in self.__dataclass_fields__))


def load_data(work,rows):
    parts=[]
    for i,r in enumerate(rows):
        path=Path(work)/"datasets"/r["dataset"]/r["dataset_file"]
        with np.load(path,allow_pickle=False) as f:
            n=len(f["ir"])
            y=dict(x=f["x"],teacher=f["teacher"],base=f["base"],ir=f["ir"],sector=f["sector"],
                   trust=f["confidence"],episode=np.full(n,i,dtype=np.int32),tick=f["tick"],
                   teacher_id=np.full(n,r["teacher_label"],dtype="U40"),success=np.full(n,int(r["timed_success"]),dtype=np.uint8))
        parts.append(y)
    if not parts:
        raise ValueError("No recorded episodes")
    return Data(**{k:np.concatenate([y[k] for y in parts]) for k in Data.__dataclass_fields__})


def zone_class(data):
    zones=np.array([0 if s in STRAIGHTS else 2 if s in ("lower_u","upper_u") else 1 for s in ZONES_NAMES])
    return np.where((data.trust<.8)|(data.ir==0),3,zones[data.sector])


def dataset_profile(data,label):
    profiles=[]
    classes=zone_class(data)
    for teacher in np.unique(data.teacher_id):
        for i,group in enumerate(("straight","other_turn","u_turn","recovery_or_excluded")):
            mask=(data.teacher_id==teacher)&(classes==i)
            accepted=mask&(data.trust>0)
            n=int(np.sum(mask))
            if n:
                profiles.append(dict(split=label,teacher=teacher,group=group,all_samples=n,
                                     eligible=int(np.sum(accepted)),reliable_recovery=int(np.sum(accepted&(data.trust<.8))),
                                     centered=int(np.sum(mask&(data.ir==6))),
                                     eligible_from_success=int(np.sum(accepted&(data.success>0))),
                                     eligible_reverse=int(np.sum(accepted&(np.min(data.teacher,axis=1)<0)))))
    return profiles


def windows_for_observability():
    return (Layout("ir",1),Layout("ir-encoder",1),*(Layout(name,n) for name in
            ("ir-history","sensor-history","motion-history","course") for n in (4,8,16,32)))


def observable(train,validation,seed=433,common_healthy=False):
    results=[]
    # Query one independent episode set against another, never nearby frames
    # of the same run. A fixed nearest-neighbour rule is diagnostic only.
    for layout in windows_for_observability():
        rng=np.random.default_rng(seed)
        for raw in range(1,15):
            ia=np.flatnonzero((train.trust>=.48)&(train.ir==raw))
            ib=np.flatnonzero((validation.trust>=.48)&(validation.ir==raw))
            if layout.requires_encoder or common_healthy:
                ia=ia[train.x[ia,-1,19]>0]
                ib=ib[validation.x[ib,-1,19]>0]
            if len(ia)<8 or len(ib)<3:
                continue
            ia=rng.choice(ia,min(len(ia),2300),replace=False)
            ib=rng.choice(ib,min(len(ib),640 if raw==6 else 120),replace=False)
            a=layout.window(train.x[ia]).reshape(len(ia),-1).astype(np.float32)/127
            b=layout.window(validation.x[ib]).reshape(len(ib),-1).astype(np.float32)/127
            # Use three neighbours in a seeded row order rather than relying
            # on a single arbitrary label for identical histories.
            dist=np.maximum(0.,np.sum(b*b,axis=1)[:,None]+np.sum(a*a,axis=1)[None,:]-2*b@a.T)/a.shape[1]
            idx=np.argpartition(dist,2,axis=1)[:,:3]
            closest=np.sqrt(np.min(np.take_along_axis(dist,idx,axis=1),axis=1))
            target=validation.teacher[ib].astype(np.float32)
            matched=train.teacher[ia[idx]].astype(np.float32)
            delta=target[:,0]-target[:,1]
            model=matched.mean(axis=1)
            approximate=model[:,0]-model[:,1]
            spread=np.max(matched[:,:,0]-matched[:,:,1],axis=1)-np.min(matched[:,:,0]-matched[:,:,1],axis=1)
            # Threshold is in normalized RMS units; estimated by config, not fitted.
            supported=closest<=.16
            conflicts=(np.abs(delta-approximate)>=100)&supported
            significant=np.abs(delta)>=75
            results.append(dict(layout=layout.group,history_ms=layout.frames*8,ir=f"{raw:04b}",queries=len(ib),
                    matched_close=int(np.sum(supported)),behavior_conflicts_100pwm=int(np.sum(conflicts)),
                    nearby_candidate_spread_100pwm=int(np.sum((spread>=100)&supported)),
                    pwm_mae=float(np.mean(np.abs(model-target))),steer_diff_mae=float(np.mean(np.abs(delta-approximate))),
                    strong_direction_wrong=int(np.sum(significant&(delta*approximate<=0))),strong_direction_support=int(np.sum(significant)),
                    median_neighbor_rms=float(np.median(closest)),
                    query_corner=int(np.sum(zone_class(validation)[ib].clip(0,2)>0))))
    return results


def targets(data,encoding):
    v=data.teacher.astype(np.float32)
    if encoding in ("arc","mixed"):
        v=np.column_stack(((v[:,0]+v[:,1])/2,(v[:,0]-v[:,1])/2))
    elif encoding=="residual":
        v=np.clip(v-data.base,-LIMIT,LIMIT)
    return v/399.


def weights(data,spec,preferred):
    strata=zone_class(data)*2+(np.abs(data.teacher[:,0].astype(int)-data.teacher[:,1])>=200)
    eligible=(data.trust>0)&(data.ir!=15)
    if spec.layout.requires_encoder:
        eligible&=data.x[:,-1,19]>0
    if spec.encoding=="mixed":
        eligible&=~np.isin(data.ir,(1,8,5,9,10,11,13))
    ids=np.flatnonzero(eligible)
    _,counts=np.unique(strata[ids],return_counts=True)
    count=np.bincount(strata[ids],minlength=8)
    w=data.trust[ids]*np.where(data.success[ids],1.,.67)
    w*=np.clip((np.median(counts)/count[strata[ids]])**.45,.45,3.2)
    w*=np.where(data.teacher_id[ids]==preferred,1.20,1.)
    # Recovery is collected and audited. At raw 0000 the live shield owns
    # the output, so it must not dominate the fitted action.
    w*=np.where(data.ir[ids]==0,.18,1.)
    return ids,w/np.sum(w)


def validation_ids(data,spec,seed):
    rng=np.random.default_rng(1000+seed)
    ok=np.flatnonzero((data.trust>.0)&(data.ir!=0)&(data.ir!=15))
    if spec.layout.requires_encoder:
        ok=ok[data.x[ok,-1,19]>0]
    return rng.choice(ok,min(len(ok),2400),replace=False)


def assess(data,ids,prediction,spec):
    y=targets(data,spec.encoding)[ids]*399
    before=prediction*399
    def wheels(a):
        if spec.encoding in ("arc","mixed"):
            return np.column_stack((a[:,0]+a[:,1],a[:,0]-a[:,1]))
        if spec.encoding=="residual":
            return data.base[ids]+a
        return a
    proposal=np.clip(wheels(before),-399,399)
    teacher=data.teacher[ids]
    delta=teacher[:,0]-teacher[:,1]
    pd=proposal[:,0]-proposal[:,1]
    strong=np.abs(delta)>=120
    corner=(zone_class(data)[ids]==2)
    return dict(samples=len(ids),head_mae=float(np.mean(np.abs(before-y))),pwm_mae=float(np.mean(np.abs(proposal-teacher))),
                forward_mae=float(np.mean(np.abs(proposal.mean(axis=1)-teacher.mean(axis=1)))),
                differential_mae=float(np.mean(np.abs(pd-delta))),
                wrong_strong_direction=float(np.mean((pd[strong]*delta[strong])<=0)) if np.any(strong) else None,
                u_turn_pwm_mae=float(np.mean(np.abs(proposal[corner]-teacher[corner]))) if np.any(corner) else None,
                requested_reverse_mismatch=float(np.mean((np.min(proposal,axis=1)<-8)!=(np.min(teacher,axis=1)<-8))))


def fit_tree(x,y,depth,rng):
    fields,thresholds,children,values=[],[],[],[]

    def grow(ix,level):
        node=len(fields)
        mean=y[ix].mean(axis=0)
        fields.append(-1)
        thresholds.append(0.)
        children.append([-1,-1])
        values.append(mean)
        if level==depth or len(ix)<56:
            return node
        best=None
        for f in rng.choice(x.shape[1],min(28,x.shape[1]),replace=False):
            series=x[ix,f]
            for t in np.unique(np.quantile(series,(.2,.4,.6,.8))):
                match=series<=t
                if min(np.sum(match),np.sum(~match))<24:
                    continue
                a,b=y[ix[match]],y[ix[~match]]
                loss=np.sum((a-a.mean(axis=0))**2)+np.sum((b-b.mean(axis=0))**2)
                if best is None or loss<best[0]:
                    best=(loss,int(f),float(t),match)
        if best:
            _,fields[node],thresholds[node],mask=best
            children[node]=[grow(ix[mask],level+1),grow(ix[~mask],level+1)]
        return node

    grow(np.arange(len(x)),0)
    return {k:np.array(v) for k,v in (("index",fields),("threshold",thresholds),("children",children),("values",values))}


def train_model(spec,train,dev,preferred,seed,path,*,epochs=10,warm=None):
    rng=np.random.default_rng(seed)
    ids,p=weights(train,spec,preferred)
    val=validation_ids(dev,spec,seed)
    target=targets(train,spec.encoding)
    layout=spec.layout
    if spec.family in ("ridge","tree"):
        ix=rng.choice(ids,min(len(ids),24000 if spec.family=="ridge" else 12500),p=p,replace=True)
        x=layout.window(train.x[ix]).reshape(len(ix),-1).astype(np.float32)/127
        y=target[ix]
        if spec.family=="ridge":
            xc,yc=x-x.mean(axis=0),y-y.mean(axis=0)
            w=np.linalg.solve(xc.T@xc+1.8*np.eye(xc.shape[1]),xc.T@yc).astype(np.float32)
            arrays={"w0":w.T,"b0":y.mean(axis=0)-x.mean(axis=0)@w}
        else:
            arrays=fit_tree(x,y,spec.hidden[0],rng)
        trace=[]
    else:
        arrays,trace=fit_torch(spec,train,dev,ids,p,val,target,rng,seed,epochs,warm)
    model=Runtime(spec,{k:np.asarray(v,dtype=np.float32) for k,v in arrays.items()})
    result=assess(dev,val,np.array([model.normalized(x) for x in dev.x[val]]),spec)
    metadata=dict(seed=seed,train_samples=len(ids),train_episodes=int(len(np.unique(train.episode[ids]))),
                  validation=result,epochs=trace,input_dtype="signed C bytes / 127",preferred_teacher=preferred,
                  inference_period_ms=8,warm_start=Path(warm).name if warm else None)
    save(path,spec,arrays,metadata)
    return result|dict(model=spec.name,family=spec.family,layout=spec.group,history_ms=spec.frames*8,encoding=spec.encoding,
                       seed=seed,parameters=model.params,train_samples=len(ids),train_episodes=metadata["train_episodes"])


def fit_torch(spec,train,dev,ids,p,val,target,rng,seed,epochs,warm):
    import torch
    from torch import nn
    from torch.nn import functional as F

    torch.set_num_threads(1)
    torch.manual_seed(seed)
    layout=spec.layout

    class Model(nn.Module):
        def __init__(self):
            super().__init__()
            if spec.family=="mlp":
                sizes=(layout.size,*spec.hidden,2)
                self.net=nn.ModuleList(nn.Linear(a,b) for a,b in zip(sizes,sizes[1:]))
            elif spec.family=="rnn":
                self.rec=nn.RNN(len(layout.fields),spec.hidden[0],batch_first=True)
                self.head=nn.Linear(spec.hidden[0],2)
            else:
                self.c0=nn.Conv1d(len(layout.fields),spec.hidden[0],3)
                self.c1=nn.Conv1d(spec.hidden[0],spec.hidden[1],3,dilation=2)
                self.head=nn.Linear(spec.hidden[1],2)

        def forward(self,x):
            if spec.family=="mlp":
                x=x.reshape(len(x),-1)
                for i,layer in enumerate(self.net):
                    x=layer(x)
                    if i+1<len(self.net):
                        x=F.relu(x)
                return x
            if spec.family=="rnn":
                x,_=self.rec(x)
                return self.head(x[:,-1])
            x=x.transpose(1,2)
            x=F.relu(self.c0(F.pad(x,(2,0))))
            x=F.relu(self.c1(F.pad(x,(4,0))))
            return self.head(x[:,:,-1])

        def pairs(self,p,b):
            if spec.encoding in ("arc","mixed"):
                return torch.stack((p[:,0]+p[:,1],p[:,0]-p[:,1]),dim=1)
            return (b+p) if spec.encoding=="residual" else p

        def export(self):
            def a(x):
                return x.detach().cpu().numpy().copy()
            if spec.family=="mlp":
                return {key:a(getattr(layer,v)) for i,layer in enumerate(self.net) for key,v in ((f"w{i}","weight"),(f"b{i}","bias"))}
            last=dict(head=a(self.head.weight),bias=a(self.head.bias))
            if spec.family=="rnn":
                return last|dict(wx=a(self.rec.weight_ih_l0),wh=a(self.rec.weight_hh_l0),bx=a(self.rec.bias_ih_l0),bh=a(self.rec.bias_hh_l0))
            return last|dict(c0=a(self.c0.weight),d0=a(self.c0.bias),c1=a(self.c1.weight),d1=a(self.c1.bias))

    def tensor(x,ix):
        return torch.from_numpy(layout.window(x[ix]).astype(np.float32)/127)

    model=Model()
    if warm:
        if spec.family!="mlp":
            raise ValueError("Warm starting DAgger requires the MLP candidate")
        from .models import load_runtime
        initial=load_runtime(str(warm))
        with torch.no_grad():
            for i,layer in enumerate(model.net):
                layer.weight.copy_(torch.from_numpy(initial.arrays[f"w{i}"]))
                layer.bias.copy_(torch.from_numpy(initial.arrays[f"b{i}"]))
    optimizer=torch.optim.AdamW(model.parameters(),lr=.0017 if not warm else .00085,weight_decay=.00015)
    vdata=tensor(dev.x,val)
    vy=targets(dev,spec.encoding)[val]
    history=[]
    best=float("inf")
    saved=None
    for epoch in range(epochs):
        losses=[]
        for j in range(54):
            ix=rng.choice(ids,288,replace=True,p=p)
            x=tensor(train.x,ix)
            y=torch.from_numpy(target[ix])
            pred=model(x)
            loss=F.smooth_l1_loss(pred,y,beta=.22)
            pair=model.pairs(pred,torch.from_numpy(train.base[ix].astype(np.float32)/399))
            target_pair=torch.from_numpy(train.teacher[ix].astype(np.float32)/399)
            diff,target_diff=pair[:,0]-pair[:,1],target_pair[:,0]-target_pair[:,1]
            if spec.encoding!="residual":
                loss=loss+.12*F.smooth_l1_loss(diff,target_diff,beta=.30)
                loss=loss+.05*(torch.relu(.03-diff*torch.sign(target_diff))*(torch.abs(target_diff)>.34)).mean()
                loss=loss+.025*(torch.relu(-pair)*torch.eq(target_pair<0,False)+torch.relu(pair)*(target_pair<-.25)).mean()
            if j%6==0:
                last=ix.clip(1)-1
                stable=(train.episode[ix]==train.episode[last])&(np.max(np.abs(target[ix]-target[last]),axis=1)<.10)
                if np.any(stable):
                    prev=model(tensor(train.x,last[stable]))
                    loss=loss+.035*torch.relu((pred[stable]-prev).abs()-.08).mean()
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(),2.)
            optimizer.step()
            losses.append(float(loss.detach()))
        with torch.no_grad():
            predicted=torch.cat([model(part) for part in vdata.split(384)]).numpy()
        error=float(np.mean(np.abs(predicted-vy)))
        history.append(dict(epoch=epoch+1,loss=float(np.mean(losses)),validation_head_mae_pwm=error*399))
        if error<best:
            best=error
            saved=model.export()
            # Compare the NumPy worker and PyTorch before retaining weights.
            runtime=Runtime(spec,saved)
            parity=np.max(np.abs(predicted[:12]-np.array([runtime.predict_window(x) for x in vdata[:12].numpy()])))
            if parity>2e-5:
                raise AssertionError(f"Inference conversion mismatch {spec.name} {parity}")
    return saved,history
