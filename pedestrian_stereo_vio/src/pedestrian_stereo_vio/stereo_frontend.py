"""Frozen stereo frontend; only portable IO and identity prior are supplied here."""
import csv,json,math,sys,time
from pathlib import Path
import cv2,numpy as np
DATA=None
OUT=None
PARAM={'nfeatures': 2500, 'fastThreshold': 10, 'ratio': 0.75, 'epipolar_px': 1.5, 'min_disparity_px': 0.5, 'max_depth_m': 80.0, 'max_reprojection_px': 2.0, 'pnp_ransac_px': 2.0, 'pnp_iterations': 100, 'pnp_confidence': 0.999, 'min_correspondences': 30, 'min_inliers': 25, 'min_inlier_ratio': 0.25, 'rpe_interval_s': 1.0, 'trajectory_alignment': 'SE(3) rigid Kabsch; no scale fitting'}
def apply_prior(_a,_b,_K,_obj,_img,R,t,_ids):return R,t


def read_seq(name):
 d=DATA/name; cal=json.loads((d/'calibration.yaml').read_text()); rows=list(csv.DictReader((d/'images.csv').open()))
 K=np.array(cal['K_left'],np.float64); b=float(cal['baseline_m']);w,h=cal['width'],cal['height']
 P1=K@np.hstack((np.eye(3),np.zeros((3,1)))); P2=K@np.hstack((np.eye(3),np.array([[-b],[0],[0.]])))
 return d,cal,rows,K,b,P1,P2,w,h

def orb_features(img,det):
 g=cv2.imread(str(img),cv2.IMREAD_GRAYSCALE)
 if g is None: raise RuntimeError('cannot read '+str(img))
 return g,*det.detectAndCompute(g,None)

def stereo_points(kp1,d1,kp2,d2,K,b,P1,P2):
 if d1 is None or d2 is None:return {},{'features_left':len(kp1),'features_right':len(kp2),'ratio_matches':0,'epipolar_matches':0,'positive_disparity':0,'valid_3d':0}
 pairs=cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(d1,d2,k=2)
 good=[m for pair in pairs if len(pair)==2 for m,n in [pair] if m.distance<PARAM['ratio']*n.distance]
 epi=[m for m in good if abs(kp1[m.queryIdx].pt[1]-kp2[m.trainIdx].pt[1])<=PARAM['epipolar_px']]
 pos=[m for m in epi if kp1[m.queryIdx].pt[0]-kp2[m.trainIdx].pt[0]>=PARAM['min_disparity_px']]
 if not pos:return {},{'features_left':len(kp1),'features_right':len(kp2),'ratio_matches':len(good),'epipolar_matches':len(epi),'positive_disparity':0,'valid_3d':0}
 a=np.array([kp1[m.queryIdx].pt for m in pos],np.float64).T;bpts=np.array([kp2[m.trainIdx].pt for m in pos],np.float64).T
 X4=cv2.triangulatePoints(P1,P2,a,bpts);X=X4[:3]/X4[3]
 q1=K@X;q1=q1[:2]/q1[2]; q2=K@(X+np.array([[-b],[0],[0.]]));q2=q2[:2]/q2[2]
 err=np.sqrt(np.sum((q1-a)**2,axis=0)+np.sum((q2-bpts)**2,axis=0))
 ok=(X[2]>0.5)&(X[2]<PARAM['max_depth_m'])&(err<=PARAM['max_reprojection_px'])
 points={int(pos[j].queryIdx):X[:,j].astype(np.float64) for j in np.flatnonzero(ok)}
 return points,{'features_left':len(kp1),'features_right':len(kp2),'ratio_matches':len(good),'epipolar_matches':len(epi),'positive_disparity':len(pos),'valid_3d':len(points),'positive_depth_ratio':float(np.mean(X[2]>0)),'median_depth_m':float(np.median(X[2][ok])) if np.any(ok) else None,'reprojection_rmse_px':float(np.sqrt(np.mean(err[ok]**2))) if np.any(ok) else None,'vertical_error_median_px':float(np.median([abs(kp1[m.queryIdx].pt[1]-kp2[m.trainIdx].pt[1]) for m in pos]))}

def project_mat(M,K):return K@M[:3,:]

def save_match(img1,kp1,img2,kp2,matches,inliers,path):
 flags=[cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS]
 if inliers is None:vis=cv2.drawMatches(img1,kp1,img2,kp2,matches,None,flags=flags[0])
 else:
  keep=set(int(i) for i in inliers.reshape(-1)); sel=[m for i,m in enumerate(matches) if i in keep]
  vis=cv2.drawMatches(img1,kp1,img2,kp2,sel,None,flags=flags[0])
 cv2.imwrite(str(path),vis)

def process(name):
 d,cal,rows,K,b,P1,P2,w,h=read_seq(name); seqout=OUT/name;seqout.mkdir(parents=True,exist_ok=False)
 det=cv2.ORB_create(nfeatures=PARAM['nfeatures'],fastThreshold=PARAM['fastThreshold'],scaleFactor=1.2,nlevels=8)
 matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
 records=[]; ref=None; T0=np.eye(4); geom=[]; matchdir=seqout/'matches';matchdir.mkdir()
 sample_ix={0,len(rows)//2,len(rows)-1}
 for i,row in enumerate(rows):
  _frame_started=time.perf_counter()
  li=d/row['left_path'];ri=d/row['right_path'];gl,kpl,dl=orb_features(li,det);gr,kpr,dr=orb_features(ri,det)
  Xmap,gm=stereo_points(kpl,dl,kpr,dr,K,b,P1,P2);geom.append(gm)
  fr={'index':i,'frame':int(row['left_frame']),'timestamp_s':float(row['timestamp_local_s']),'left_file':row['left_path'],'right_file':row['right_path']}
  status='init' if i==0 else 'lost';corr=0;inl=0;ratio=0.;T=None;temporal=[];pnp_inliers=None
  if i==0:
   T=T0.copy();status='init'
  elif ref is not None and dl is not None and ref['desc'] is not None:
   pairs=matcher.knnMatch(ref['desc'],dl,k=2); temporal=[m for pair in pairs if len(pair)==2 for m,n in [pair] if m.distance<PARAM['ratio']*n.distance]
   obj=[];imgpts=[];used=[]
   for m in temporal:
    xyz=ref['X'].get(int(m.queryIdx))
    if xyz is not None:
     obj.append(xyz);imgpts.append(kpl[m.trainIdx].pt);used.append(m)
   corr=len(obj)
   if corr>=PARAM['min_correspondences']:
    ok,rv,tv,ids=cv2.solvePnPRansac(np.asarray(obj,np.float32),np.asarray(imgpts,np.float32),K,None,iterationsCount=PARAM['pnp_iterations'],reprojectionError=PARAM['pnp_ransac_px'],confidence=PARAM['pnp_confidence'],flags=cv2.SOLVEPNP_ITERATIVE)
    pnp_inliers=ids;inl=0 if ids is None else len(ids);ratio=inl/max(1,corr)
    if ok and inl>=PARAM['min_inliers'] and ratio>=PARAM['min_inlier_ratio']:
     R,_=cv2.Rodrigues(rv)
     R,t=apply_prior(ref['frame'],fr['frame'],K,obj,imgpts,R,tv.ravel(),ids)
     T_cur_prev=np.eye(4);T_cur_prev[:3,:3]=R;T_cur_prev[:3,3]=t
     T=T0@np.linalg.inv(T_cur_prev);status='tracked'
  if T is not None:T0=T.copy()
  records.append({'index':i,'frame':int(row['left_frame']),'timestamp_s':float(row['timestamp_local_s']),'status':status,'pose_valid':T is not None,'stereo_features_left':gm['features_left'],'stereo_valid_3d':gm['valid_3d'],'temporal_matches':len(temporal),'pnp_correspondences':corr,'pnp_inliers':inl,'inlier_ratio':ratio,'reference_frame':None if ref is None else ref['frame'],'T_C0_Ci':None if T is None else T.tolist()})
  if i in sample_ix:
   pairs=cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(dl,dr,k=2) if dl is not None and dr is not None else []
   sm=[m for pair in pairs if len(pair)==2 for m,n in [pair] if m.distance<PARAM['ratio']*n.distance and abs(kpl[m.queryIdx].pt[1]-kpr[m.trainIdx].pt[1])<=PARAM['epipolar_px'] and kpl[m.queryIdx].pt[0]-kpr[m.trainIdx].pt[0]>=PARAM['min_disparity_px']]
   save_match(gl,kpl,gr,kpr,sm,None,matchdir/f'stereo_frame_{int(row["left_frame"]):06d}.png')
  # Use the latest successfully posed stereo frame as the next reference; never interpolate across lost frames.
  if T is not None and dl is not None:
   ref={'frame':int(row['left_frame']),'desc':dl,'kp':kpl,'X':Xmap,'left_gray':gl}
  if status=='tracked' and i in sample_ix and temporal:
   # Save temporal matches; the reference currently points at prior keyframe.
   used=[m for m in temporal if int(m.queryIdx) in (ref['X'] if ref else {})]
   # The stereo sample images above are the primary correspondence diagnostic.
  records[-1]['runtime_s']=time.perf_counter()-_frame_started
  if i%25==0: print(name,i,'/',len(rows),status,'stereo3d',gm['valid_3d'],'PnP',corr,inl,flush=True)
 # Per-frame output, invalid poses are blank (no interpolation).
 with (seqout/'vo_estimates.csv').open('w',newline='') as f:
  wr=csv.writer(f);wr.writerow(['index','frame','timestamp_s','status','pose_valid','stereo_features_left','stereo_valid_3d','temporal_matches','pnp_correspondences','pnp_inliers','inlier_ratio','reference_frame','T_C0_Ci_json','runtime_s'])
  for r in records:wr.writerow([r['index'],r['frame'],r['timestamp_s'],r['status'],int(r['pose_valid']),r['stereo_features_left'],r['stereo_valid_3d'],r['temporal_matches'],r['pnp_correspondences'],r['pnp_inliers'],r['inlier_ratio'],r['reference_frame'],'' if r['T_C0_Ci'] is None else json.dumps(r['T_C0_Ci'],separators=(',',':')),r['runtime_s']])
 (seqout/'geometry_summary.json').write_text(json.dumps({'samples':geom,'parameters':PARAM},indent=2))
 summary={'sequence':name,'frames':len(records),'tracked':sum(r['pose_valid'] for r in records),'coverage':sum(r['pose_valid'] for r in records)/len(records),'lost_indices':[r['index'] for r in records if not r['pose_valid']],'parameters':PARAM,'estimator_inputs':'left/right image bytes, frame IDs, image timestamps, calibration only'}
 (seqout/'vo_summary.json').write_text(json.dumps(summary,indent=2));return summary
