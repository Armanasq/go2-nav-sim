import sys, json, pathlib, collections
ROOT=pathlib.Path('/home/arman/project/slam_paper/go2-nav-sim'); ST=ROOT/'tasks/s15_terrain-interaction'
sys.path.insert(0,str(ROOT/'skills')); sys.path.insert(0,str(ST))
import numpy as np, task_TI11 as T, motionlab as ml, sim
from motionlab import skill as sk
entry=json.load(open(ST/'acceptance.json'))['TI11']
def pre(m,d):
    Fz=sim.foot_forces(m,d)[:,2]; ok,why=sk.standing(m,d)
    if ok or Fz[1:].min()>=sk.F_ON: 
        tilt=np.degrees(np.arccos(np.clip(sk.quat_to_R(d.qpos[3:7])[2,2],-1,1))); v,w=sim.base_velocity(d)
        return (tilt<=5 and np.linalg.norm(v)<=0.05 and np.linalg.norm(w)<=0.2), 'tilt/moving'
    return False, why
orig_make=T.make_skill
def make(obj_xy=(T.OBJ_X,T.OBJ_Y),scale=1.0):
    s=orig_make(obj_xy,scale); s.precondition=pre; return s
T.make_skill=make
orig_rts=ml.return_to_stand
def rts():
    k=orig_rts(); k.precondition=pre; return k
ml.return_to_stand=rts
if sys.argv[1]=='mean':
    orig=T.Cube.__call__
    ct=T.ti.contact_wrench
    class W:
        buf=collections.deque(maxlen=T.N_AVG)
    def cw(m,d,geom,other=None):
        F,p=ct(m,d,geom,other)
        if other is None:
            W.buf.append(F); F=np.mean(W.buf,axis=0)
        return F,p
    T.ti.contact_wrench=cw
for s in map(int,sys.argv[2:]):
    r=T.one_seed(s,entry)
    print(sys.argv[1],s,r['status'],{k:(round(r[k],4) if isinstance(r.get(k),float) else r.get(k)) for k in ('mass_kg','push_error_m','peak_object_force_N','object_speed_max_m_s','max_tilt_deg','peak_torque_frac')},flush=True)
