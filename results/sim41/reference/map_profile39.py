"""Offline, map-specific speed reference. NOT a deployed controller or lap predictor."""
import argparse, csv, json, hashlib
from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter1d, minimum_filter1d
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

ZONES=[(0,'depart'),(650,'bottom_lefts'),(1440,'lower_u'),(1940,'lower_exit'),(2120,'middle_straight'),(2400,'upper_entry'),(2760,'upper_u'),(3100,'top_lefts'),(3800,'home_straight')]
# Sensitivity assumptions, not calibrated real values. Nominal plant values from simulator/vehicle.py at 039fb79.
CASES={'nominal':dict(scale=.00075,top=.95,track=.105,eff=.78,slip=.2,accel=1.8,brake=2.4),
 'slow_response':dict(scale=.00075,top=.95,track=.105,eff=.65,slip=.28,accel=1.0,brake=1.2),
 'low_speed':dict(scale=.00075,top=.75,track=.105,eff=.78,slip=.2,accel=1.2,brake=1.6),
 'small_scale':dict(scale=.00065,top=.95,track=.105,eff=.78,slip=.2,accel=1.8,brake=2.4),
 'large_scale':dict(scale=.00085,top=.95,track=.105,eff=.78,slip=.2,accel=1.8,brake=2.4)}

def geometry(root):
    meta=json.loads((root/'track.json').read_text()); L=meta['centerline']['closed_length_px']
    raw=np.genfromtxt(root/'centerline.csv',delimiter=',',names=True)
    n=int(np.ceil(L/2)); s=np.linspace(0,L,n,endpoint=False); ds=L/n
    p=np.column_stack([np.interp(s,np.r_[raw['s_px'],L],np.r_[raw[k],raw[k][0]]) for k in ('x_px','y_px')])
    # Smooth skeleton quantization at two spatial scales, preserving the raw coordinates for display.
    ks=[]
    for sigma_px in (12,24):
        sig=sigma_px/ds
        d=gaussian_filter1d(p,sig,axis=0,order=1,mode='wrap')/ds
        dd=gaussian_filter1d(p,sig,axis=0,order=2,mode='wrap')/ds**2
        ks.append((d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/np.maximum(np.linalg.norm(d,axis=1),1e-6)**3)
    return np.r_[s,L],np.vstack([p,p[0]]),np.r_[np.maximum(abs(ks[0]),abs(ks[1])),max(abs(ks[0][0]),abs(ks[1][0]))]

def ceiling(k,c):
    # Steady-state wheel speeds v +/- omega*b/(2*eff*(1-slip)), omega=k*v.
    # Max wheel speed <= top; solve via bisection (monotone in v).
    km=k/c['scale']; lo=np.zeros_like(k); hi=np.full_like(k,c['top'])
    for _ in range(40):
        v=(lo+hi)/2; factor=c['eff']*(1-c['slip']*v/c['top'])
        need=v*(1+km*c['track']/(2*factor))
        ok=need<=c['top']; lo=np.where(ok,v,lo); hi=np.where(ok,hi,v)
    return lo

def braking_envelope(limit,s,c):
    v=limit.copy(); ds=np.diff(s)*c['scale']
    for i in range(len(ds)-1,-1,-1): v[i]=min(v[i],np.sqrt(v[i+1]**2+2*c['brake']*ds[i]))
    return v

def plan(limit,s,c):
    ds=np.diff(s)*c['scale']; v=limit.copy(); v[0]=0.
    # Finish is a moving stripe crossing, not a planned stop. Limit at finish is still respected.
    for i,d in enumerate(ds): v[i+1]=min(v[i+1],np.sqrt(v[i]**2+2*c['accel']*d))
    for i in range(len(ds)-1,-1,-1): v[i]=min(v[i],np.sqrt(v[i+1]**2+2*c['brake']*ds[i]))
    assert np.all(v<=limit+1e-8)
    assert np.all(np.diff(v*v)<=2*c['accel']*ds+1e-8)
    assert np.all(-np.diff(v*v)<=2*c['brake']*ds+1e-8)
    dt=2*ds/np.maximum(v[:-1]+v[1:],1e-9)
    return v,np.r_[0,np.cumsum(dt)]

def lookup_cap(s_est_px, uncertainty_px, grid, limits, *, trusted, baseline_cap_m_s):
    """Only lower a baseline speed cap. Ambiguous localization disables map assist.
    Limits are local speed ceilings, not the start-from-rest trajectory.
    No ground-truth pose or unconditional maximum-speed command allowed onboard.
    """
    if not trusted or not np.isfinite(s_est_px) or not 0<=uncertainty_px<=100 or not 0<=s_est_px<=grid[-1]:
        return baseline_cap_m_s
    # Include both bracketing samples, and account for possible near-start/finish wrap.
    lo=s_est_px-uncertainty_px; hi=s_est_px+uncertainty_px
    mask=(grid>=lo-(grid[1]-grid[0]))&(grid<=hi+(grid[1]-grid[0]))
    if lo<0: mask |= grid>=grid[-1]+lo
    if hi>grid[-1]: mask |= grid<=hi-grid[-1]
    return min(baseline_cap_m_s,float(limits[mask].min()))

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--track',type=Path,required=True); ap.add_argument('--out',type=Path,default=Path('map_profile_results')); a=ap.parse_args(); a.out.mkdir(parents=True,exist_ok=True)
    s,p,k=geometry(a.track); ds=s[1]-s[0]; results=[]; profiles={}; caps={}
    for name,c in CASES.items():
        cap=ceiling(k,c); caps[name]=cap
        for margin in (0,25,75):
            # Conservative local curvature envelope over a hypothetical position error window.
            radius=int(np.ceil(margin/ds)); lim=minimum_filter1d(cap[:-1],size=2*radius+1,mode='wrap'); lim=np.r_[lim,lim[0]]
            v,t=plan(lim,s,c); profiles[(name,margin)]=(v,t,lim)
            results.append(dict(case=name,uncertainty_px=margin,reference_time_s=round(t[-1],4),min_curve_cap_m_s=round(lim.min(),4),max_reference_m_s=round(v.max(),4),assumed_length_m=round(s[-1]*c['scale'],4)))
    # Conservative common speed ceiling across model assumptions, at nominal map scale.
    c=CASES['nominal'].copy(); c['accel']=min(x['accel']*x['scale']/c['scale'] for x in CASES.values()); c['brake']=min(x['brake']*x['scale']/c['scale'] for x in CASES.values())
    common=np.min([caps[name] for name in CASES],axis=0); lim0=minimum_filter1d(common[:-1],size=2*int(np.ceil(25/ds))+1,mode='wrap'); common=np.r_[lim0,lim0[0]]
    common_brake=braking_envelope(common,s,c)
    robust_v,robust_t=plan(common,s,c)
    nominal_brake=braking_envelope(caps['nominal'],s,CASES['nominal'])
    for case in CASES.values():
        ds_m=np.diff(s)*case['scale']; dv2=np.diff(robust_v**2)
        assert np.all(dv2<=2*case['accel']*ds_m+1e-8)
        assert np.all(-dv2<=2*case['brake']*ds_m+1e-8)
        factor=case['eff']*(1-case['slip']*robust_v/case['top'])
        assert np.all(robust_v*(1+k/case['scale']*case['track']/(2*factor))<=case['top']+1e-8)
    v,t,lim=profiles[('nominal',0)]; v25,t25,_=profiles[('nominal',25)]
    with (a.out/'sensitivity.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
    with (a.out/'profile.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['s_px','x_px','y_px','abs_curvature_per_px','nominal_ceiling_m_s','nominal_reference_m_s','nominal_t_s','nominal_25px_reference_m_s','common_25px_ceiling_m_s','common_reference_m_s','common_t_s','nominal_braking_envelope_m_s','common_braking_envelope_m_s'])
        w.writerows(np.column_stack([s,p,k,lim,v,t,v25,common,robust_v,robust_t,nominal_brake,common_brake]))
    zones=[]
    for i,(start,name) in enumerate(ZONES):
        end=ZONES[i+1][0] if i+1<len(ZONES) else s[-1]; ix=(s>=start)&(s<end)
        zones.append(dict(zone=name,start_px=start,end_px=round(end,2),min_cap=round(lim[ix].min(),3),max_v=round(v[ix].max(),3),nominal_ref_s=round(np.interp(end,s,t)-np.interp(start,s,t),3),common_ref_s=round(np.interp(end,s,robust_t)-np.interp(start,s,robust_t),3)))
    with (a.out/'zones.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(zones[0]));w.writeheader();w.writerows(zones)
    # Validate safety-contract helpers. No firmware edits.
    assert lookup_cap(650,25,s,common_brake,trusted=False,baseline_cap_m_s=.8)==.8
    assert lookup_cap(650,200,s,common_brake,trusted=True,baseline_cap_m_s=.8)==.8
    assert lookup_cap(650,25,s,common_brake,trusted=True,baseline_cap_m_s=.8)<=.8
    assert lookup_cap(0,25,s,common_brake,trusted=True,baseline_cap_m_s=.8)<=common[-1]+1e-8
    for name in CASES:
        for margin in (25,75): assert profiles[name,margin][1][-1]>=profiles[name,0][1][-1]-1e-7
    report=dict(source_commit='039fb791c6db50da17d9bd0d667920b8052934ef',map_sha256=hashlib.sha256((a.track/'centerline.csv').read_bytes()).hexdigest(),length_px=float(s[-1]),nominal_length_m=float(s[-1]*c['scale']),sample_count=len(s),nominal_reference_s=float(t[-1]),nominal_uncertainty25_reference_s=float(t25[-1]),common_reference_s=float(robust_t[-1]),cases=CASES,checks='common profile wheel bounds and distance-scaled acceleration bounds across all five cases; forward/backward acceleration bounds, uncertainty monotonicity, lookup fallback passed',limitations='Reference-only kinematic surrogate; no C/IR closed-loop, no yaw transient, slip is original steady-state approximation, no real calibration, not lap prediction. Map curvature smoothed at 12/24px. Accel/brake are assumptions. No upper-only shape tested.',zones=zones)
    (a.out/'summary.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    fig,ax=plt.subplots(1,2,figsize=(12,7),gridspec_kw={'width_ratios':[1,1.7]}); mask=np.asarray(Image.open(a.track/'race_line_mask.png')); ax[0].imshow(mask,cmap='Greys',vmin=0,vmax=255,alpha=.24)
    seg=np.stack([p[:-1],p[1:]],axis=1); lc=LineCollection(seg,cmap='viridis',norm=plt.Normalize(0,CASES['nominal']['top']),linewidth=3);lc.set_array(v[:-1]);ax[0].add_collection(lc); ax[0].scatter(*p[0],s=38,marker='x',c='red');ax[0].set_title('Original map: nominal reference');ax[0].axis('off');fig.colorbar(lc,ax=ax[0],label='Reference m/s',fraction=.08)
    ax[1].plot(s,v,label='Nominal',lw=2);ax[1].plot(s,v25,label='Nominal, ±25 px',lw=1.4);ax[1].plot(s,robust_v,label='Conservative multi-case',lw=2);ax[1].plot(s,lim,ls=':',alpha=.5,label='Steady-state curvature cap');
    for start,name in ZONES[1:]: ax[1].axvline(start,color='grey',alpha=.18);ax[1].text(start,.99,name.replace('_',' '),rotation=90,va='top',ha='right',fontsize=7)
    ax[1].set(xlabel='Ordered map distance (px)',ylabel='Reference speed (m/s)',ylim=(0,1.05),title='Offline speed envelope (NOT lap prediction)');ax[1].legend(loc='lower right',fontsize=8);fig.tight_layout();fig.savefig(a.out/'profile.png',dpi=160);plt.close(fig)
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
