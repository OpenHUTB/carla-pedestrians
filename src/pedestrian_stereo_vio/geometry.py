"""Frozen optical/body conversion and truth pairing; truth only used by evaluator."""
import json
import numpy as np
def need(x,msg):
 if not x:raise ValueError(msg)


def rig_matrix(cal):
 x=np.asarray(cal['T_body_from_left_sim_RH'],dtype=float);q=np.eye(4);q[:3,:3]=cal['R_body_from_camera_optical'];return x@q

def pose(T):
 a=np.asarray(json.loads(T) if isinstance(T,str) else T,float)
 need(a.shape==(4,4) and np.isfinite(a).all() and np.max(np.abs(a[3]-[0,0,0,1]))<=1e-10 and np.max(np.abs(a[:3,:3].T@a[:3,:3]-np.eye(3)))<=1e-6 and abs(np.linalg.det(a[:3,:3])-1)<=1e-6,'Malformed pose')
 return a

def invert(T):
 v=np.eye(4);v[:3,:3]=T[:3,:3].T;v[:3,3]=-T[:3,:3].T@T[:3,3];return v

def visual_adapter(rows,images,rig):
 need(len(rows)==len(images)==200,'200-frame gate')
 poses=[];obs=[];dv=[];native=[]
 for i,(r,image) in enumerate(zip(rows,images)):
  need(int(r['frame'])==int(image['left_frame'])==int(image['right_frame']) and int(r['index'])==i and float(r['timestamp_s'])==float(image['timestamp_local_s']),'VO frame/time mapping mismatch')
  valid=r['pose_valid']=='1' and r['status'] in ('init','tracked');native.append(valid)
  poses.append(rig@pose(r['T_C0_Ci_json'])@invert(rig) if valid else None)
  if i:
   adjacent=r['reference_frame']==str(images[i-1]['left_frame'])
   dv.append((poses[i-1][:3,:3].T@poses[i][:3,:3]).tolist() if valid and native[i-1] and adjacent else None)
   obs.append(dict(temporal_matches=int(r['temporal_matches']),pnp_correspondences=int(r['pnp_correspondences']),pnp_inliers=int(r['pnp_inliers']),inlier_ratio=float(r['inlier_ratio'])))
 need(native[0],'Missing visual initialization');return poses,dv,obs,native


def clock(rows,field):
 t=np.array([float(x[field]) for x in rows]);need(np.isfinite(t).all() and np.all(np.diff(t)>0),'Invalid/nonfinite/duplicate/backward time');return t

def truth_map(rows,images):
 need(len(rows)==2000 and len(images)==200,'Truth/image row contract')
 t=clock(rows,'timestamp_local_s');need(np.all(np.abs(np.diff(t)-.005)<=5e-6),'Truth cadence')
 keys=[int(r['world_frame']) for r in rows];need(len(set(keys))==2000 and all(b-a==1 for a,b in zip(keys,keys[1:])),'Truth frame sequence')
 transforms=np.array([pose(r['actual_T_WB_RH']) for r in rows]);lookup=dict(zip(keys,range(2000)));selected=[]
 for im in images:
  key=int(im['left_frame']);need(key==int(im['right_frame']) and key in lookup,'Truth/stereo frame mismatch');i=lookup[key]
  need(abs(t[i]-float(im['timestamp_local_s']))<=2e-5 and abs(float(rows[i]['timestamp_world_s'])-float(im['timestamp_world_s']))<=2e-5,'Truth/camera time mismatch')
  selected.append(transforms[i])
 relative=np.array([invert(selected[0])@v for v in selected])
 need(np.max(np.abs(relative[0]-np.eye(4)))<=1e-6,'First truth rotation inconsistent with input orthogonality tolerance')
 return transforms,relative
