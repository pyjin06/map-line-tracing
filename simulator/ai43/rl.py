"""An optional bounded residual PPO experiment on the original C environment."""

from dataclasses import replace
from pathlib import Path
from statistics import median

import numpy as np

from simulate import write_csv

from .models import load_runtime, save
from .pipeline import batch
from .scenarios import generate
from .study import digest, evaluate, groups, report_runs, summary
from .trial import Job

SIGMA=.075


def terminal_reward(row):
    if row["timed_success"] and row["valid_lap"] and row["finish_class"]=="on_finish" and row["ordered_lap"]:
        return max(4.,12.-.65*row["finish_ms"]/1000)
    return -12.-4.*(row["finish_class"] in ("early","off_stripe"))-3.*bool(row["adjacent_events"])


def adjust(policy,paths,output,seed):
    import torch
    from torch import nn

    torch.set_num_threads(1)
    torch.manual_seed(seed)
    rng=np.random.default_rng(seed)
    runtime=load_runtime(policy.checkpoint)
    j=len(runtime.arrays)//2-1
    w,b=runtime.arrays[f"w{j}"],runtime.arrays[f"b{j}"]
    actor=nn.Linear(w.shape[1],2)
    with torch.no_grad():
        actor.weight.copy_(torch.from_numpy(w)); actor.bias.copy_(torch.from_numpy(b))
    critic=nn.Sequential(nn.Linear(w.shape[1],24),nn.Tanh(),nn.Linear(24,1))
    all_x,all_action,all_mean,all_returns,all_active=[],[],[],[],[]
    for path in paths:
        with np.load(path,allow_pickle=False) as data:
            ret=data["reward"].astype(np.float32).copy()
            for k in range(len(ret)-2,-1,-1):
                ret[k]+=.998*ret[k+1]
            all_returns.append(ret)
            all_x.append(data["latent"])
            all_action.append(data["action"])
            all_mean.append(data["mean"])
            all_active.append(data["active"])
    x,a,old,g,active=(torch.from_numpy(np.concatenate(v).astype(np.float32)) for v in (all_x,all_action,all_mean,all_returns,all_active))
    g=g/8
    co=torch.optim.Adam(critic.parameters(),lr=.0022)
    for _ in range(4):
        for ids in np.array_split(rng.permutation(len(x)),max(1,len(x)//384)):
            error=(critic(x[ids])[:,0]-g[ids]).square().mean()
            co.zero_grad(set_to_none=True); error.backward(); co.step()
    eligible=torch.nonzero(active>0)[:,0].numpy()
    if len(eligible)<100:
        return None,dict(active=len(eligible),skip="too few influenced actions")
    model_opt=torch.optim.Adam(actor.parameters(),lr=.00055)
    with torch.no_grad():
        advantage=g-critic(x)[:,0]
        advantage=(advantage-advantage[eligible].mean())/(advantage[eligible].std()+1e-6)
        old_density=-.5*((a-old)/SIGMA).square().sum(dim=1)
    logs=[]
    for _ in range(3):
        for ids in np.array_split(rng.permutation(eligible),max(1,len(eligible)//320)):
            mu=actor(x[ids])
            density=-.5*((a[ids]-mu)/SIGMA).square().sum(dim=1)
            ratio=torch.exp(torch.clamp(density-old_density[ids],-10,10))
            surrogate=torch.minimum(ratio*advantage[ids],torch.clamp(ratio,.82,1.18)*advantage[ids]).mean()
            kl=((mu-old[ids])/SIGMA).square().sum(dim=1).mean()/2
            loss=-surrogate+.075*kl
            model_opt.zero_grad(set_to_none=True); loss.backward(); nn.utils.clip_grad_norm_(actor.parameters(),.75); model_opt.step()
            logs.append(float(kl.detach()))
    arrays=runtime.arrays|{f"w{j}":actor.weight.detach().numpy(),f"b{j}":actor.bias.detach().numpy()}
    metadata=dict(method="clipped PPO, frozen MLP backbone, residual head only",seed=seed,active=len(eligible),
                  rollouts=len(paths),mean_kl=float(np.mean(logs)),action_sigma=SIGMA,gamma=.998)
    save(output,runtime.spec,arrays,metadata)
    return str(output),metadata


def maybe_ppo(pool,out,work,dev,families,bc,dagger,dagger_rows,baseline):
    # Invalid finishes, skips and wrong-line episodes cannot outscore a valid
    # episode even if they collect the entire bounded progress reward of +3.
    assert terminal_reward(dict(timed_success=0,valid_lap=0,finish_class="early",ordered_lap=0,
                                adjacent_events=0))+3<0
    assert terminal_reward(dict(timed_success=0,valid_lap=0,finish_class="none",ordered_lap=0,
                                adjacent_events=1))+3<0
    eligible=families["residual_map_free"]
    if dagger[0].encoding=="residual" and all(load_runtime(p.checkpoint).layout.group!="course" for p in dagger):
        c=bc|dagger_rows
        if sum(summary(c[p.name])["normal"] for p in dagger)>sum(summary(c[p.name])["normal"] for p in eligible):
            eligible=dagger
    c=bc|dagger_rows
    scores=[summary(c[p.name]) for p in eligible]
    ready=sum(s["normal"]>=4 and s["false_finishes"]<=baseline["U-TURN"]["false_finishes"] for s in scores)>=2
    ready=ready and all(load_runtime(p.checkpoint).spec.family=="mlp" for p in eligible)
    evidence=dict(algorithm_review={"PPO":"On-policy bounded head adaptation reuses original C loop. No auxiliary accelerated environment.",
                         "SAC":"Off-policy continuous control requires replay tuning and additional critic passes; deferred under CPU budget.",
                         "TD3":"Two critics and off-policy replay would require more rollouts to resolve the same gate; deferred."},
                  gate="At least two seeds with >=4/9 dev normal, no extra false finish vs U-TURN, and a dense residual head",
                  models=[p.name for p in eligible],initial_scores=scores,
                  reward="Ordered progress reward bounded by 3; terminal only for original valid race result. Bad finish or shortcut loses >=9 even before motion penalties.",
                  learn_from_holdout=False)
    if not ready:
        return [],evidence|dict(status="not_run",reason="Residual development policies did not provide a reliable fine-tuning starting point")
    train_cases=generate("rl")
    policies=eligible
    developments=[]
    rollout_csv=[]
    variants=[]
    for step in (1,2):
        ran=[]
        for i,p in enumerate(policies):
            rotated=train_cases[i*2:]+train_cases[:i*2]
            jobs=[Job(p,c,f"ppo_train{step}",save_path=str(work/"ppo"/f"{step}-{p.seed}-{c.name}.npz"),ppo_sigma=SIGMA) for c in rotated[:6]]
            rows=batch(pool,jobs,f"PPO rollouts round{step} seed{p.seed}")
            for row,*_ in rows:
                row["rollout_sha256"]=digest(work/"ppo"/row["dataset_file"])
                row["iteration"]=step
            rollout_csv.extend(r for r,*_ in rows)
            name=f"PPO{step}-residual-s{p.seed}"
            prefix=work/"checkpoints"/(name+".json")
            checkpoint,info=adjust(p,[j.save_path for j in jobs],prefix,p.seed+step*10007)
            if checkpoint:
                ran.append(replace(p,name=name,checkpoint=checkpoint))
                variants.append(info|dict(name=name,checkpoint_sha256=digest(checkpoint),iteration=step))
        if not ran:
            break
        policies=ran
        test=evaluate(pool,policies,dev,f"ppo{step}_dev")
        developments+=test
    write_csv(out/"ppo_rollouts.csv",rollout_csv)
    if developments:
        report_runs(out,"ppo_dev",developments)
    return policies,evidence|dict(status="ran" if developments else "not_advanced_after_exploration",updates=variants)
