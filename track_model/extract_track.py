import cv2,numpy as np
from pathlib import Path
p=Path(__file__).resolve().parent; im=cv2.imread(str(p/'source.webp')); s=im.shape[1]/1056
# inner edges of the paper border, top right corner extrapolated just above frame
src=np.array([[330,10],[740,-9],[885,1224],[295,1246]],np.float32)*s
W,H=640,1600
M=cv2.getPerspectiveTransform(src,np.array([[0,0],[W-1,0],[W-1,H-1],[0,H-1]],np.float32)); w=cv2.warpPerspective(im,M,(W,H),borderValue=(220,220,220)); cv2.imwrite(str(p/'rectified_preview.png'),w)
g=cv2.cvtColor(w,cv2.COLOR_BGR2GRAY); print(np.percentile(g,[1,5,10,20,40,60,80,95]));
from skimage.morphology import skeletonize
import networkx as nx
from scipy.ndimage import binary_fill_holes
m=(g<140).astype(np.uint8)
m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
m[:20]=0; m[1580:]=0; m[:,:18]=0; m[:,620:]=0
n,l,stats,_=cv2.connectedComponentsWithStats(m,8); print('components', sorted(stats[1:,4],reverse=True)[:10]); m=(l==(1+np.argmax(stats[1:,4]))).astype(np.uint8)
# Fill tiny holes only; preserve loop interior.
inv=(1-m).astype(np.uint8); n,l,stats,_=cv2.connectedComponentsWithStats(inv,8)
for i in range(1,n):
 if stats[i,4]<=100: m[l==i]=1
# extrapolate short cut-off portion of stripe to inner paper edge based on visible stripe at x=18
m[:,:18]=m[:,18:19]
# remove finish crossing only on left straight; interpolate its measured boundaries across stripe
race=m.copy(); y0,y1=755,835
for y in range(y0,y1+1):
 race[y,:280]=0
 t=(y-y0)/(y1-y0)
 for x in range(round(110+(108-110)*t),round(141+(139-141)*t)): race[y,x]=1
# stripe mask inferred at intersection from visible stripe on either side; preserve original union
finish=m & (1-race); finish[770:820,108:141]=m[770:820,108:141]
finish[:760]=0; finish[830:]=0; finish[:,280:]=0
# repair intersection if interpolated track slightly exceeds observed mask
m = np.maximum(m,race)
# skeleton graph
sk=skeletonize(race>0); coords=set(map(tuple,np.argwhere(sk))); G=nx.Graph();G.add_nodes_from(coords)
for y,x in coords:
 for dy,dx in [(0,1),(1,0),(1,1),(1,-1)]:
  q=(y+dy,x+dx)
  if q not in coords:continue
  if dy and dx and ((y+dy,x) in coords or (y,x+dx) in coords):continue
  G.add_edge((y,x),q)
print('skeleton',len(G), 'degree hist', {d:sum(1 for n in G if G.degree(n)==d) for d in range(5)})
core=nx.k_core(G,k=2);print('core',len(core), 'degree hist',{d:sum(1 for n in core if core.degree(n)==d) for d in range(5)})
cycles=nx.cycle_basis(core); cycle=max(cycles,key=len);print('cycle len',len(cycle),'cycle count',len(cycles))
# rotate sequence to start center of stripe, direction downward
start_i=min(range(len(cycle)),key=lambda i:(cycle[i][0]-795)**2+(cycle[i][1]-124)**2)
cycle=cycle[start_i:]+cycle[:start_i]
if cycle[10][0]<cycle[0][0]:cycle=[cycle[0]]+cycle[:0:-1]
xy=np.array([(x,y) for y,x in cycle],float)
# Arc-length samples at ~2 px, no smoothing or artificial curves
closed=np.vstack([xy,xy[0]]); ss=np.r_[0,np.cumsum(np.linalg.norm(np.diff(closed,axis=0),axis=1))]; samples=np.arange(0,ss[-1],2.0); out=np.c_[samples,np.interp(samples,ss,closed[:,0]),np.interp(samples,ss,closed[:,1])]
print('length',ss[-1], 'start',xy[0], 'next',xy[10])
for name,a in [('sensor_mask',m),('race_line_mask',race),('finish_mask',finish)]:cv2.imwrite(str(p/(name+'.png')),a*255)
np.savetxt(p/'centerline.csv',out,delimiter=',',header='s_px,x_px,y_px',comments='',fmt='%.4f')
# overlay on rectified and source; colors only diagnostic
vis=w.copy(); color=np.zeros_like(w);color[m>0]=(60,190,65);color[finish>0]=(30,140,255); sel=m>0;vis[sel]=cv2.addWeighted(w,.48,color,.52,0)[sel]; cv2.polylines(vis,[np.round(xy).astype(np.int32)],True,(255,230,30),2,cv2.LINE_AA);cv2.circle(vis,tuple(xy[0].astype(int)),7,(40,30,255),-1);cv2.arrowedLine(vis,(124,855),(122,915),(40,30,255),3,tipLength=.25);cv2.imwrite(str(p/'rectified_overlay.png'),vis)
# inverse warp overlay pixels only
invM=np.linalg.inv(M); mask_w=cv2.warpPerspective(m,invM,(im.shape[1],im.shape[0]),flags=cv2.INTER_NEAREST)>0; clr=cv2.warpPerspective(color,invM,(im.shape[1],im.shape[0]),flags=cv2.INTER_NEAREST); orig=im.copy();orig[mask_w]=cv2.addWeighted(im,.48,clr,.52,0)[mask_w]; poly=cv2.perspectiveTransform(xy.astype(np.float32)[None],invM)[0];cv2.polylines(orig,[np.round(poly).astype(np.int32)],True,(255,230,30),3,cv2.LINE_AA);cv2.imwrite(str(p/'source_overlay.png'),orig)
# crop verification of upper turn for easier inspection
cv2.imwrite(str(p/'upper_turn_detail.png'),vis[10:590,70:620]);
# statistics
for name,ys,xs in [('left vertical',range(220,740),slice(60,180)),('right vertical',range(680,900),slice(520,610))]: print(name,np.median([race[y,xs].sum() for y in ys]))
print('bottom width',np.median([race[1510:1580,x].sum() for x in range(250,440)]))
