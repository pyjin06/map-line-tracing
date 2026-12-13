"""Simulation-only oracle, based on original track and vehicle.py at 039fb79.
No firmware deployment. Python 3 + numpy, scipy, numba, pillow, matplotlib.
"""
import csv,json,math,argparse
from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter1d
from numba import njit
from PIL import Image
ROOT=Path(__file__).resolve().parent
L=json.loads((ROOT/'track_model/track.json').read_text())['centerline']['closed_length_px']
raw=np.loadtxt(ROOT/'track_model/centerline.csv',delimiter=',',skiprows=1)
N=int(np.ceil(L/2)); ds=L/N; grid=np.arange(N)*ds
xy=np.column_stack([np.interp(grid,np.r_[raw[:,0],L],np.r_[raw[:,i],raw[0,i]]) for i in (1,2)])
P=raw[:,1:].copy(); D=np.roll(P,-1,axis=0)-P; D2=np.sum(D*D,axis=1); S=raw[:,0].copy(); DS=np.diff(np.r_[S,L]);assert (D2>0).all()
cells={}
for i,(x,y) in enumerate(P):
    xx,yy=P[(i+1)%len(P)]
    for cy in range(math.floor((min(y,yy)-48)/32),math.floor((max(y,yy)+48)/32)+1):
        for cx in range(math.floor((min(x,xx)-48)/32),math.floor((max(x,xx)+48)/32)+1):cells.setdefault((cx,cy),[]).append(i)
C=np.full((54,24,max(map(len,cells.values()))),-1,np.int32)
for (x,y),ids in cells.items():
    if 0<=x<24 and 0<=y<54:C[y,x,:len(ids)]=ids
masks=[np.array(Image.open(ROOT/'track_model'/f)) for f in ['sensor_mask.png','race_line_mask.png','finish_mask.png']]
# scale, vmax, track, rise, fall, coast, yaw tau, efficiency, slip, bias, fore_mm, pitch_mm, start offset mm, start heading deg, deadband
NOM=np.array([.00075,.95,.105,55.,40.,72.,25.,.78,.2,0.,48.,15.,0.,0.,65.])
def case(**kw):
    p=NOM.copy(); keys=['scale','top','track','rise','fall','coast','yaw','eff','slip','bias','fore','pitch','offset','heading','dead']
    for k,v in kw.items():p[keys.index(k)]=v
    return p
DEV={'nominal':NOM,'slow_yaw':case(yaw=42,eff=.68,slip=.27),'fast':case(top=1.08,rise=42,offset=3,heading=3),'low_speed':case(top=.78,fall=65,coast=90,bias=.035),'small':case(scale=.00067,fore=52,heading=-4),'bias_dev':case(bias=-.055,offset=-5,heading=4),'large_dev':case(scale=.00085,top=1.02,fore=43)}
OLD_HOLD={'slow_motor':case(rise=85,fall=65,coast=102,yaw=35,top=.87),'large':case(scale=.00084,top=1.01,fore=45),'left_bias':case(bias=.065,offset=7,heading=-5),'right_bias':case(bias=-.055,offset=-6,heading=5),'slow_turn':case(eff=.62,slip=.3,track=.115,yaw=46),'quick_turn':case(eff=.9,slip=.12,track=.098,yaw=17),'slow_small':case(scale=.00069,top=.79,fore=54,pitch=14),'fast_large':case(scale=.00081,top=1.08,fore=42,pitch=16),'mixed_a':case(top=.88,eff=.7,slip=.25,bias=.04,rise=70,fall=56,heading=6,offset=4),'mixed_b':case(top=1.03,eff=.82,slip=.23,bias=-.04,yaw=36,fore=51,offset=-5,heading=-4)}
# Fresh, synthetic combinations, frozen before running. Not a real-world validation set.
HOLD={'motor_a':case(rise=76,fall=59,coast=88,yaw=33,top=.9), 'scale_a':case(scale=.00081,top=1.02,fore=46,offset=2), 'bias_a':case(bias=.045,offset=6,heading=-4),'bias_b':case(bias=-.045,offset=-7,heading=4),'turn_a':case(eff=.66,slip=.26,track=.111,yaw=40),'turn_b':case(eff=.86,slip=.15,track=.1,yaw=20),'small_a':case(scale=.00068,top=.82,fore=53,pitch=14),'large_a':case(scale=.00083,top=1.06,fore=43,pitch=16),'mix_a':case(top=.84,eff=.72,slip=.24,bias=.025,rise=66,fall=52,heading=5,offset=5),'mix_b':case(top=1.04,eff=.8,slip=.22,bias=-.03,yaw=31,fore=50,offset=-4,heading=-3),'battery_a':case(top=.74,dead=78,coast=85),'geometry_a':case(scale=.00077,fore=57,track=.113,eff=.73,heading=-6)}
@njit(cache=True)
def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi
@njit(cache=True)
def clip(x,a,b):return min(b,max(a,x))
@njit(cache=True)
def project(x,y,P,D,D2,S,DS,C,L):
    cx=int(math.floor(x/32));cy=int(math.floor(y/32));best=1e30;ss=0.
    if 0<=cy<C.shape[0] and 0<=cx<C.shape[1]:
        for i in C[cy,cx]:
            if i<0:break
            ax=x-P[i,0];ay=y-P[i,1];f=clip((ax*D[i,0]+ay*D[i,1])/D2[i],0.,1.);v=(ax-f*D[i,0])**2+(ay-f*D[i,1])**2
            if v<best:best=v;ss=S[i]+f*DS[i]
        if best<48**2:return ss%L,math.sqrt(best)
    for i in range(len(P)):
        ax=x-P[i,0];ay=y-P[i,1];f=clip((ax*D[i,0]+ay*D[i,1])/D2[i],0.,1.);v=(ax-f*D[i,0])**2+(ay-f*D[i,1])**2
        if v<best:best=v;ss=S[i]+f*DS[i]
    return ss%L,math.sqrt(best)
@njit(cache=True)
def hit(mask,x,y):
    ix=int(math.floor(x+.5));iy=int(math.floor(y+.5));return 0<=ix<mask.shape[1] and 0<=iy<mask.shape[0] and mask[iy,ix]==255
@njit(cache=True)
def interp(a,s,ds):
    q=s/ds; i=int(math.floor(q));f=q-i;return a[i%len(a)]*(1-f)+a[(i+1)%len(a)]*f
@njit(cache=True)
def wheel(v,p,top,dead,gain,rise,fall,coast):
    target=math.copysign(max(0.,(abs(p)-dead)/(399-dead)),p)*top*gain
    g=coast if target==0 else rise if target*v>=0 and abs(target)>abs(v) else fall
    return v+(target-v)*g
@njit(cache=True)
def pwm(v,top,dead):
    if abs(v)<.005:return 0
    return int(round(math.copysign(dead+(399-dead)*min(1.,abs(v)/top),v)))
@njit(cache=True)
def run(cfg,par,path,kappa,caps,P,D,D2,S,DS,C,sensor,race,finish,L,ds,progress_bias,cross_bias,head_bias,record):
    scale,top,track,rise_ms,fall_ms,coast_ms,yaw_ms,eff,slip,bias,fore_mm,pitch_mm,offset,heading,dead=cfg
    look,looktime,speedfac,brake,yawgain,blend,vgain,smooth=par
    # Controller uses a fixed nominal inverse model; true cfg is used ONLY by the plant.
    cs=.00075; ct=.95; cw=.105; ce=.78; cl=.2; cd=65; cf=.048/cs
    fore=fore_mm/1000/scale; pitch=pitch_mm/1000/scale;r=2.2/1000/scale
    rise=1-math.exp(-1/rise_ms);fall=1-math.exp(-1/fall_ms);coast=1-math.exp(-1/coast_ms); yg=1-math.exp(-1/yaw_ms)
    h=np.pi/2+heading*np.pi/180;x=124-offset/1000/scale;y=795-fore;vl=vr=yaw=0.
    req_l=req_r=ap_l=ap_r=0;sgl=sgr=0;offl=offr=-100;rev=viol=0
    armed=False;progress=farthest=travel=0.;prevx=124.;prevy=795.;offat=wrongat=-1;departures=wrong=0;lap=-1;call=-1;callclass=0; maxerr=0.;sumerr=0.;nerr=0; reason=0
    trace=np.empty((8001,17)); ntrace=0;vref=0.;last_s=0.
    for t in range(32001):
        co=math.cos(h);si=math.sin(h);sx=x+fore*co;sy=y+fore*si;v=(vl+vr)/2
        if t%4==0:
            ss,dist=project(sx,sy,P,D,D2,S,DS,C,L);travel+=math.hypot(sx-prevx,sy-prevy);prevx=sx;prevy=sy
            raw=0;onrace=hit(race,sx,sy);onfinish=hit(finish,sx,sy);anyfinish=onfinish
            for j in range(4):
                q=(j-1.5)*pitch;xx=sx-q*si;yy=sy+q*co
                votes=int(hit(sensor,xx,yy))+int(hit(sensor,xx+r,yy))+int(hit(sensor,xx-r,yy))+int(hit(sensor,xx,yy+r))+int(hit(sensor,xx,yy-r))
                if votes>=3:raw|=8>>j
                onrace=onrace or hit(race,xx,yy);anyfinish=anyfinish or hit(finish,xx,yy)
            delta=(ss-progress+L/2)%L-L/2;near=onrace and dist<=32
            if near and abs(delta)<=min(50.,4+2.7*travel):progress+=delta;travel=0.;farthest=max(farthest,progress)
            if not onrace:
                if offat<0:offat=t
                if t-offat>=80:departures=1
            else:offat=-1
            if near and abs(delta)>110:
                if wrongat<0:wrongat=t
                if t-wrongat>=35:wrong=1
            else:wrongat=-1
            finish_approach=farthest>=L*23/24 and progress>=L-64
            if lap<0 and finish_approach and onrace and onfinish and math.cos(h-np.pi/2)*v>0:lap=t
            if t>=150 and raw!=15:armed=True
            if armed and raw==15:
                call=t;callclass=1 if finish_approach and anyfinish else 2 if not finish_approach else 3
                reason=1
            maxerr=max(maxerr,dist);sumerr+=dist;nerr+=1
            if record and ntrace<len(trace):
                trace[ntrace]=np.array([t,x,y,sx,sy,h,progress,raw,req_l,req_r,ap_l,ap_r,vl,vr,yaw,vref,dist]);ntrace+=1
            if call>=0:break
            if departures or wrong:reason=2 if departures else 3;break
            # Oracle has pose, wheel speeds and yaw. Perturb estimated pose and map progress independently.
            eh=h+head_bias*np.pi/180;ex=x-cross_bias*math.sin(h);ey=y+cross_bias*math.cos(h)
            esx=ex+cf*math.cos(eh);esy=ey+cf*math.sin(eh)
            anchor=int(round(last_s/ds)); best=1e30;est=last_s
            for j in range(anchor-45,anchor+66):
                z=j%len(path); dd=(path[z,0]-esx)**2+(path[z,1]-esy)**2
                if dd<best:best=dd;est=j*ds
            last_s=est;lookup=est+progress_bias
            ahead=(look/1000+looktime*max(0.,v))/cs;target_s=lookup+ahead
            gx=interp(path[:,0],target_s,ds);gy=interp(path[:,1],target_s,ds)
            dx=gx-ex;dy=gy-ey;ld=max(.025,math.hypot(dx,dy)*cs);alpha=wrap(math.atan2(dy,dx)-eh)
            k=interp(kappa,lookup,ds)/cs
            qx=interp(path[:,0],lookup+8,ds)-interp(path[:,0],lookup-8,ds);qy=interp(path[:,1],lookup+8,ds)-interp(path[:,1],lookup-8,ds);hd=math.atan2(qy,qx)
            cx0=interp(path[:,0],lookup,ds);cy0=interp(path[:,1],lookup,ds);err=(-(esx-cx0)*math.sin(hd)+(esy-cy0)*math.cos(hd))*cs
            desired_heading=hd-math.atan(cf*cs*k)
            vref=min(ct*.99,interp(caps,lookup,ds)*speedfac)*max(.45,1-abs(err)*12)
            omega_p=2*max(v,.12)*math.sin(alpha)/ld
            omega_h=k*max(v,.12)+10*wrap(desired_heading-eh)-30*err
            omega=clip((1-blend)*omega_p+blend*omega_h,-22.,22.)
            vcmd=clip(vref+vgain*(vref-v),0.,ct)
            slipfactor=ce*(1-cl*min(1.,abs(v)/ct));cmd_yaw=omega+yawgain*(omega-yaw)
            diff=cmd_yaw*cw/(2*max(.12,slipfactor));vcmd=min(vcmd,max(0.,ct-abs(diff)));diff=clip(diff,-ct,ct)
            req_l=pwm(vcmd+diff,ct,cd);req_r=pwm(vcmd-diff,ct,cd)
        nl=req_l;nr=req_r
        if req_l*sgl<0 and (ap_l!=0 or t-offl<10):nl=0
        if req_r*sgr<0 and (ap_r!=0 or t-offr<10):nr=0
        if nl==0 and ap_l!=0:offl=t
        if nr==0 and ap_r!=0:offr=t
        if nl!=0:
            sign=1 if nl>0 else -1
            if sgl and sign!=sgl:rev+=1;viol+=int(t-offl<10)
            sgl=sign
        if nr!=0:
            sign=1 if nr>0 else -1
            if sgr and sign!=sgr:rev+=1;viol+=int(t-offr<10)
            sgr=sign
        ap_l=nl;ap_r=nr
        vl=wheel(vl,ap_l,top,dead,1+bias,rise,fall,coast);vr=wheel(vr,ap_r,top,dead,1-bias,rise,fall,coast)
        f=(vl+vr)/2;targetyaw=eff*(1-slip*min(1.,abs(f)/top))*(vl-vr)/track;yaw+=(targetyaw-yaw)*yg
        mid=h+yaw*.0005;distance=(v+f)/2*.001/scale;x+=distance*math.cos(mid);y+=distance*math.sin(mid);h=wrap(h+yaw*.001)
    valid=int(lap>=0 and callclass==1 and not departures and not wrong)
    return np.array([valid,call if valid else -1,t,farthest/L,reason,callclass,departures,wrong,rev,viol,maxerr,sumerr/max(nerr,1),lap]),trace[:ntrace]
def geometry(sigma):
    path=gaussian_filter1d(xy,sigma/ds,axis=0,mode='wrap');d=gaussian_filter1d(xy,sigma/ds,axis=0,order=1,mode='wrap')/ds;dd=gaussian_filter1d(xy,sigma/ds,axis=0,order=2,mode='wrap')/ds**2
    k=(d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/np.maximum(np.linalg.norm(d,axis=1),1e-6)**3
    return path,k
GEOM={s:geometry(s) for s in (6.,10.,14.,20.,28.)}
def profile(k,brake):
    lo=np.zeros(N);hi=np.full(N,NOM[1]);km=abs(k)/NOM[0]
    for _ in range(28):
        v=(lo+hi)/2;ok=v*(1+km*NOM[2]/(2*NOM[7]*(1-NOM[8]*v/NOM[1])))<=NOM[1];lo=np.where(ok,v,lo);hi=np.where(ok,hi,v)
    a=np.r_[lo,lo[0]];ds_m=ds*NOM[0]
    for i in range(N-1,-1,-1):a[i]=min(a[i],math.sqrt(a[i+1]**2+2*brake*ds_m))
    return a[:-1]
FIELDS=['valid','lap_ms','end_ms','progress','reason','finish_class','departure','wrong_line','reversals','violations','max_distance_px','mean_distance_px','physical_lap_ms']
cache={}
def trial(cfg,p,err=(0.,0.,0.),record=False):
    key=(p[-1],p[3]);g=GEOM[p[-1]]
    if key not in cache:cache[key]=profile(g[1],p[3])
    r,tr=run(cfg,p,*g,cache[key],P,D,D2,S,DS,C,*masks,L,ds,*err,record)
    return dict(zip(FIELDS,r.tolist())),tr
def score(rs):return (-sum(r['valid'] for r in rs),-sum(r['finish_class']==1 and not r['departure'] and not r['wrong_line'] for r in rs),sum(r['end_ms'] if r['finish_class']==1 else 32000+1000*(1-r['progress']) for r in rs))
def csvwrite(p,rows):
    with p.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,default=ROOT/'results');ap.add_argument('--samples',type=int,default=240);args=ap.parse_args();out=args.out;out.mkdir(parents=True,exist_ok=True)
    rng=np.random.default_rng(4014); ps=[np.array([25.,.06,.92,2.,.15,0.,.6,10.])]
    for i in range(args.samples):
        ps.append(np.array([rng.uniform(5,65),rng.uniform(0,.13),rng.uniform(.75,1.40),rng.choice([1.2,1.8,2.4,3.2,4.5]),rng.uniform(0,.8),rng.choice([0.,.15,.35,.6]),rng.uniform(0,1.3),rng.choice(list(GEOM))]))
    rows=[];rank=[]
    for i,p in enumerate(ps):
        r,_=trial(NOM,p);rows.append(dict(candidate=i,case='nominal',**r));rank.append((score([r]),i))
    rank.sort();print('nominal best',rank[:8],flush=True)
    for _,i in rank[:8]:
        for _ in range(10):
            p=ps[i].copy();p[:7]+=rng.normal(0,[5,.015,.07,.25,.1,.08,.12]);p[:7]=np.clip(p[:7],[2,0,.6,.7,0,0,0],[85,.2,1.6,6,1.2,.8,1.8]);j=len(ps);ps.append(p);r,_=trial(NOM,p);rows.append(dict(candidate=j,case='nominal',**r));rank.append((score([r]),j))
    rank.sort();ni=rank[0][1];print('refined nominal',ni,rank[0],ps[ni],flush=True)
    devrank=[]
    for _,i in rank:
        rs=[]
        for name,cfg in DEV.items():
            r,_=trial(cfg,ps[i]);rs.append(r);rows.append(dict(candidate=i,case='dev_'+name,**r))
        devrank.append((score(rs),i))
    devrank.sort();ri=devrank[0][1];print('robust dev',ri,devrank[:5],ps[ri],flush=True)
    csvwrite(out/'development.csv',rows);csvwrite(out/'parameters.csv',[dict(candidate=i,look_mm=p[0],look_s=p[1],speed_factor=p[2],brake=p[3],yaw_feedback=p[4],heading_blend=p[5],speed_feedback=p[6],smooth_px=p[7]) for i,p in enumerate(ps)])
    frozen={'nominal_best':ni,'robust_best':ri,'parameters':{str(i):ps[i].tolist() for i in {ni,ri}},'seed':4014,'dev_cases':{k:v.tolist() for k,v in DEV.items()},'holdout_cases':{k:v.tolist() for k,v in HOLD.items()}}
    (out/'frozen.json').write_text(json.dumps(frozen,indent=2))
    test=[];sens=[]
    for label,i in [('nominal_best',ni),('robust_best',ri)]:
        for name,cfg in {'nominal':NOM,**HOLD}.items():
            r,tr=trial(cfg,ps[i],record=True);test.append(dict(controller=label,case=name,**r))
            if name=='nominal':np.savetxt(out/f'{label}_trace.csv',tr,delimiter=',',header='ms,x,y,sensor_x,sensor_y,heading_rad,progress_px,raw,req_l,req_r,ap_l,ap_r,v_l,v_r,yaw,vref,distance_px',comments='')
        for mag in (0,10,25,50,75):
            for direction in (-1,1):
                if mag==0 and direction==1:continue
                for name,cfg in {'nominal':NOM,**HOLD}.items():
                    for kind,err in [('progress_only',(direction*mag,0,0)),('pose_combined',(direction*mag,direction*mag*.25,direction*mag*.08))]:
                        r,_=trial(cfg,ps[i],err);sens.append(dict(controller=label,case=name,error_type=kind,error_px=mag,sign=direction,**r))
    csvwrite(out/'holdout.csv',test);csvwrite(out/'sensitivity.csv',sens)
    summary=[]
    for lab in ('nominal_best','robust_best'):
        for kind in ('progress_only','pose_combined'):
            for mag in (0,10,25,50,75):
                rs=[r for r in sens if r['controller']==lab and r['error_type']==kind and r['error_px']==mag and r['case']!='nominal'];ts=[r['lap_ms']/1000 for r in rs if r['valid']];summary.append(dict(controller=lab,error_type=kind,error_px=mag,runs=len(rs),valid=len(ts),sub8=sum(t<8 for t in ts),median_s=float(np.median(ts)) if ts else '',min_s=min(ts) if ts else ''))
    csvwrite(out/'sensitivity_summary.csv',summary)
    assert not any(r['violations'] for r in rows+test+sens)
    print('all runs',len(rows)+len(test)+len(sens),'zero simulated reversal violations',flush=True)
if __name__=='__main__':main()
