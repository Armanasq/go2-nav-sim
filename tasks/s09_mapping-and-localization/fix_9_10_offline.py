"""9.10 offline check: score the 901-beam /scan taken at the kidnap pose (results/9.10_map/scan_ne_room.npz, robot at (0.5, 1.5) facing -x
in the north-east room) against the saved rooms map for the true pose and for its mirror image (180 deg about the room centre),
with the likelihood-field sum used by AMCL (sum of pz^3 over 120 beams) and with the beam model (sum of log pz).
usage: /usr/bin/python3 fix_9_10_offline.py   (run from the task directory)"""
import numpy as np, json, math, yaml, sys
from scipy import ndimage
from PIL import Image
sys.path.insert(0,'.')
M='results/9.10_map/'
y=yaml.safe_load(open(M+'rooms.yaml')); im=np.array(Image.open(M+y['image']))
occ = im < 50 if y.get('negate',0)==0 else None
res=y['resolution']; org=y['origin']
dist=ndimage.distance_transform_edt(~occ)*res   # dist to nearest occupied (row 0 is top)
H=im.shape[0]
d=np.load('results/9.10_map/scan_ne_room.npz'); r=d['ranges']; ang=d['amin']+d['inc']*np.arange(len(r))
fit=json.load(open(M+'rooms_score.json'))['fit']
def w2m(p):
    c,s=math.cos(fit[2]),math.sin(fit[2]); dx,dy=p[0]-fit[0],p[1]-fit[1]
    return (c*dx+s*dy, -s*dx+c*dy, p[2]-fit[2])
def score(p, nb=120, zh=0.5, zr=0.5, sig=0.2, rmax=10):
    idx=np.linspace(0,len(r)-1,nb).astype(int); tot=0
    for i in idx:
        if not np.isfinite(r[i]) or r[i]>=rmax: continue   # amcl: skip max range
        a=p[2]+ang[i]; x=p[0]+r[i]*math.cos(a); yy=p[1]+r[i]*math.sin(a)
        col=int((x-org[0])/res); row=H-1-int((yy-org[1])/res)
        dd = 2.0 if not(0<=row<H and 0<=col<im.shape[1]) else min(dist[row,col],2.0)
        pz=zh*math.exp(-dd*dd/(2*sig*sig))+zr/rmax
        tot+=pz**3
    return tot
gt=w2m(d['gt']); print('gt in map',gt)
print('true', score(gt))
cx,cy=4.43,4.9                                   # centre of the north-east room in the map frame
mir=(2*cx-gt[0],2*cy-gt[1],gt[2]+math.pi)
print('mirror',mir, score(mir))
# random poses
rng=np.random.default_rng(0)
free=np.argwhere(im>=250); N=3000; sc=[]
for k in range(N):
    rr,cc=free[rng.integers(len(free))]; p=(org[0]+(cc+.5)*res, org[1]+(H-1-rr+.5)*res, rng.uniform(-math.pi,math.pi)); sc.append((score(p),p))
sc.sort(key=lambda t:-t[0]); print('best random',[round(s,1) for s,_ in sc[:5]], 'median',np.median([s for s,_ in sc]))
print('--- param sweep: true / mirror / best-random / median-random, and true:mirror ratio')
for zh,zr,sig in [(0.5,0.5,0.2),(0.8,0.2,0.2),(0.95,0.05,0.2),(0.95,0.05,0.1),(0.99,0.01,0.1)]:
    t=score(gt,zh=zh,zr=zr,sig=sig); m=score(mir,zh=zh,zr=zr,sig=sig)
    rs=[score(p,zh=zh,zr=zr,sig=sig) for _,p in sc[:300]]; 
    print(zh,zr,sig,'true %.2f mirror %.2f ratio %.2f  best-of-300-top-pre %.2f'%(t,m,t/m,max(rs)))
print('---- local search around true and exact mirror (centre 4.43,4.9)')
g=gt; cx,cy=4.43,4.9
mir=(2*cx-g[0],2*cy-g[1],g[2]+math.pi)
def best(p0,n=120,**k):
    b=(-1,None)
    for dx in np.arange(-.3,.31,.05):
      for dy in np.arange(-.3,.31,.05):
        for da in np.radians(np.arange(-10,11,2.5)):
            p=(p0[0]+dx,p0[1]+dy,p0[2]+da); s=score(p,nb=n,**k)
            if s>b[0]: b=(s,p)
    return b
for nb in (120,901):
    print(nb,'true',best(g,nb)[0],'mirror',best(mir,nb)[0], 'sig.1', best(g,nb,sig=0.1)[0], best(mir,nb,sig=0.1)[0])
print('---- beam model')
def raycast(p,a,maxr=10.0):
    step=res/2; d=0.0
    ca,sa=math.cos(p[2]+a),math.sin(p[2]+a)
    while d<maxr:
        x=p[0]+d*ca; yy=p[1]+d*sa; col=int((x-org[0])/res); row=H-1-int((yy-org[1])/res)
        if not(0<=row<H and 0<=col<im.shape[1]): return maxr
        if occ[row,col]: return d
        d+=step
    return maxr
def beam(p,nb=120,zh=0.85,zs=0.05,zm=0.05,zr=0.05,sig=0.2,lam=0.1,rmax=10.0):
    idx=np.linspace(0,len(r)-1,nb).astype(int); lp=0; bad=0
    for i in idx:
        z=min(r[i],rmax) if np.isfinite(r[i]) else rmax
        e=raycast(p,ang[i],rmax)
        pz=zh*math.exp(-(z-e)**2/(2*sig*sig))                   # as in the Player/Nav2 beam model: unnormalised hit term
        if z<e: pz+=zs*lam*math.exp(-lam*z)
        if z>=rmax: pz+=zm
        if z<rmax: pz+=zr/rmax
        lp+=math.log(pz); bad+= abs(z-e)>0.5
    return lp,bad
bt=best(g,120)[1]; bm=best(mir,120)[1]
print('true', beam(bt), 'mirror', beam(bm))
