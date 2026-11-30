"""TI11 worst corner of the draw (1.0 kg cube, floor friction 0.6, seed friction scale 1.0) on the tuning seeds, at a given wn: python TI11_corner.py <wn>."""
import sys, json, copy, pathlib
ROOT=pathlib.Path('/home/arman/project/slam_paper/go2-nav-sim'); ST=ROOT/'tasks/s15_terrain-interaction'
sys.path.insert(0,str(ROOT/'skills')); sys.path.insert(0,str(ST))
import task_TI11 as T
entry=json.load(open(ST/'acceptance.json'))['TI11']
wn=float(sys.argv[1]) if len(sys.argv)>1 else 20.0
T.WN=wn
entry=copy.deepcopy(entry); entry['conditions']['friction_scale']=[1.0,1.0]
T.MASS_KG=(1.0,1.0); T.MU_OBJ=(0.6,0.6)
for s in entry['tuning_seeds']:
    r=T.one_seed(s,entry)
    print(wn,s,r['status'],{k:(round(r[k],4) if isinstance(r.get(k),float) else r.get(k)) for k in ('push_error_m','object_lateral_m','peak_object_force_N','object_speed_max_m_s','max_tilt_deg','peak_torque_frac','max_foot_slip_m')},flush=True)
