"""Recreate the plots and endpoint diagnostics from frozen controller parameters."""
import json,csv,hashlib
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import oracle as o
R=Path(__file__).parent/'results'
frozen=json.loads((R/'frozen.json').read_text())
labels=['nominal_best','robust_best'];cases={'nominal':o.NOM,**o.HOLD}
rows=[]
for label in labels:
 p=np.array(frozen['parameters'][str(frozen[label])]);
 for name,cfg in cases.items():
  r,tr=o.trial(cfg,p,record=True)
  ref=pd.read_csv(R/'holdout.csv');rr=ref[(ref.controller==label)&(ref.case==name)].iloc[0]
  for key in ['valid','end_ms','finish_class','wrong_line','violations']:
   assert r[key]==rr[key],(label,name,key)
  last=tr[-1]; sx,sy=last[3:5]; mask=o.masks[2];ys,xs=np.where(mask==255); d=float(np.sqrt(np.min((xs-sx)**2+(ys-sy)**2)))
  rows.append(dict(controller=label,case=name,strict_valid=int(r['valid']),finish_class=int(r['finish_class']),end_ms=int(r['end_ms']),progress_pct=round(r['progress']*100,3),sensor_x=sx,sensor_y=sy,heading_deg=np.rad2deg(last[5]),raw=int(last[7]),center_to_finish_mask_px=d,max_distance_px=r['max_distance_px'],mean_distance_px=r['mean_distance_px'],failure='none' if r['valid'] else 'stripe_center_not_in_mask' if r['finish_class']==1 else 'wrong_line' if r['wrong_line'] else 'departure' if r['departure'] else 'other'))
  if (label,name) in [('robust_best','motor_a'),('robust_best','turn_a'),('robust_best','scale_a'),('nominal_best','nominal')]:
   np.savetxt(R/f'{label}_{name}_trace.csv',tr,delimiter=',',header='ms,x,y,sensor_x,sensor_y,heading_rad,progress_px,raw,req_l,req_r,ap_l,ap_r,v_l,v_r,yaw,vref,distance_px',comments='')
pd.DataFrame(rows).to_csv(R/'endpoint_diagnostics.csv',index=False)
# Plot actual original map, sensor trajectory and speed; no schematic substitute.
fig,ax=plt.subplots(1,3,figsize=(14,8),gridspec_kw={'width_ratios':[1,1,1.65]})
for a,lab,nm,title in [(ax[0],'nominal_best','nominal','Fastest nominal: 4.572 s'),(ax[1],'robust_best','turn_a','Changed turn response: failure')]:
 tr=pd.read_csv(R/f'{lab}_{nm}_trace.csv');pos=tr[['sensor_x','sensor_y']].to_numpy();vel=(tr.v_l+tr.v_r)/2
 a.imshow(o.masks[1],cmap='Greys',vmin=0,vmax=255,alpha=.33);a.plot(o.P[:,0],o.P[:,1],lw=.5,color='#666666',alpha=.6)
 lc=LineCollection(np.stack([pos[:-1],pos[1:]],axis=1),cmap='viridis',norm=plt.Normalize(0,1),linewidth=2.8);lc.set_array(vel.to_numpy()[:-1]);a.add_collection(lc);a.scatter(*pos[0],marker='o',s=28,c='white',edgecolor='black',zorder=5);a.scatter(*pos[-1],marker='x',s=45,c='red',zorder=5);a.set_title(title,fontsize=10);a.set_xlim(0,640);a.set_ylim(1600,0);a.set_aspect('equal');a.axis('off')
cax=fig.add_axes([.075,.065,.31,.018]);fig.colorbar(lc,cax=cax,orientation='horizontal',label='Modeled forward speed (m/s)')
for lab in labels:
 tr=pd.read_csv(R/f'{lab}_trace.csv');ax[2].plot(tr.progress_px,(tr.v_l+tr.v_r)/2,label=lab.replace('_',' '),lw=1.5)
for s in [650,1440,1940,2120,2400,2760,3100,3800]:ax[2].axvline(s,color='gray',alpha=.22,ls=':')
ax[2].set(xlabel='Ordered map progress (px)',ylabel='Modeled speed (m/s)',title='Nominal closed-loop speed',xlim=(0,o.L),ylim=(-.02,1.04));ax[2].legend();ax[2].grid(alpha=.15)
fig.suptitle('Oracle 40 | Original track masks | simulated results only',fontsize=14);fig.subplots_adjust(left=.03,right=.98,top=.88,bottom=.14,wspace=.27);fig.savefig(R/'oracle_trajectory.png',dpi=170,bbox_inches='tight');plt.close(fig)
# Error sensitivity, both signs pooled, separate strict valid from reaching stripe.
x=pd.read_csv(R/'sensitivity.csv');x=x[(x.controller=='robust_best')&(x.case!='nominal')].copy();x['route']=(x.finish_class==1)&(x.departure==0)&(x.wrong_line==0)
agg=x.groupby(['error_type','error_px']).agg(n=('valid','size'),strict=('valid','sum'),route=('route','sum'),wrong=('wrong_line','sum'),departure=('departure','sum')).reset_index();agg.to_csv(R/'route_sensitivity.csv',index=False)
fig,ax=plt.subplots(figsize=(8,4.5))
for name,ls in [('progress_only','-'),('pose_combined','--')]:
 z=agg[agg.error_type==name];ax.plot(z.error_px,z.route/z.n*100,marker='o',ls=ls,label=('Along-track bias' if name=='progress_only' else 'Combined pose bias')+' | stripe reached');ax.plot(z.error_px,z.strict/z.n*100,marker='x',ls=ls,alpha=.7,label=('Along-track' if name=='progress_only' else 'Combined')+' | strict valid')
ax.set(xlabel='Absolute along-track bias (map px)',ylabel='Share of trials (%)',ylim=(-3,103),title='Fixed inverse model, robust-development candidate');ax.grid(alpha=.2);ax.legend(fontsize=8);fig.tight_layout();fig.savefig(R/'oracle_sensitivity.png',dpi=160);plt.close(fig)
print(pd.DataFrame(rows).groupby(['controller','failure']).size().to_string())
print(pd.DataFrame(rows).query("failure=='stripe_center_not_in_mask'")['center_to_finish_mask_px'].describe().to_string())
print('map SHA256',hashlib.sha256((o.ROOT/'track_model/centerline.csv').read_bytes()).hexdigest())
