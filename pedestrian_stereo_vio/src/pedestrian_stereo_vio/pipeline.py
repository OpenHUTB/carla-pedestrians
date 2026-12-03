"""Portable IO around frozen mathematics; truth appears only in evaluate()."""
import csv,hashlib,json,math
from pathlib import Path
import numpy as np
from . import rotation,imu_preprocess as imu,imu_quality as quality,metrics,geometry,ablation
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text(encoding='utf-8'))
def write(p,x):
 with Path(p).open('x',encoding='utf-8') as f:json.dump(x,f,indent=2,allow_nan=False)
def rows(p):
 with Path(p).open(newline='') as f:return list(csv.DictReader(f))
def require(x,msg):
 if not x:raise ValueError(msg)
def new_output(out,inputs=()):
 out=Path(out).resolve();require(not out.exists(),'Output exists')
 for value in inputs:
  p=Path(value).resolve();require(out!=p and p not in out.parents and out not in p.parents,'Input/output overlap')
 out.mkdir(parents=True,exist_ok=False);return out
def freeze(out):
 files={p.relative_to(out).as_posix():sha(p) for p in sorted(out.rglob('*')) if p.is_file() and p.name!='MANIFEST.json'}
 write(out/'MANIFEST.json',{'files':files});return sha(out/'MANIFEST.json')
def verify(out,expected):
 root=Path(out);require(sha(root/'MANIFEST.json')==expected,'Manifest hash mismatch');m=read(root/'MANIFEST.json')
 for n,h in m['files'].items():
  p=Path(n);require(not p.is_absolute() and '..' not in p.parts and ':' not in n,'Unsafe manifest path');require(sha(root/p)==h,'File hash mismatch')
 return m
def prepare(capture,vo,config,out,vo_sha256):
 capture=Path(capture);vo=Path(vo);cfg=read(config);require(sha(vo)==vo_sha256,'VO hash mismatch');images=rows(capture/'images.csv');cal=read(capture/'calibration.yaml');visual=rows(vo)
 require(len(images)==len(visual)==200,'200-frame gate');poses,dv,obs,native=geometry.visual_adapter(visual,images,geometry.rig_matrix(cal));require(all(native) and all(v is not None for v in dv),'Pure visual reference incomplete; no gyro replacement allowed')
 times=np.array([float(r['timestamp_local_s']) for r in images]);require(np.isfinite(times).all() and np.all(np.diff(times)>0),'Camera time failure')
 raw=(capture/'imu_synthetic_noisy.csv').read_bytes();_,rr=quality.table(raw,quality.RAW_FIELDS);ids,t,w=quality.observations(rr,quality.RAW_FIELDS);require(len(rr)==2000 and np.isfinite(w).all() and np.all(np.diff(t)>0) and np.all(np.diff(ids)==1),'IMU contract failure')
 by_frame={int(r[1]):r for r in rr}
 for im in images:
  frame=int(im['left_frame']);require(frame in by_frame and abs(float(by_frame[frame][3])-float(im['timestamp_local_s']))<=2e-5,'IMU/camera frame/time mismatch')
 R=np.asarray(cal['T_body_from_synthetic_imu_RH'])[:3,:3];deltas=[]
 for a,b in zip(times[:-1],times[1:]):
  span,error=imu.window_bounds(t,a,b,cfg['detection_policy']['max_support_gap_s']);require(error is None,'IMU interval not covered');D,_=imu.integrate_window(t,w,a,b,span);deltas.append((R@D@R.T).tolist())
 lo,hi=cfg['detection_policy']['local_analysis_interval_s'];selected=[r for r,tm in zip(rr,t) if lo<=tm<hi];policy=dict(cfg['detection_policy'],input_rows=len(selected));q=quality.detect_stream(quality.blind_bytes(selected),policy)
 data={'schema':'truth_free_body_observation_arrays_v1','times_s':times.tolist(),'world_frames':[int(x['left_frame']) for x in images],'first_rotation':poses[0][:3,:3].tolist(),'xyz':[p[:3,3].tolist() for p in poses],'visual_deltas':dv,'gyro_deltas':deltas,'visual_observations':obs,'imu_observations':[dict(t_end_s=x['t_end_s'],score=x['high_frequency_score'],available=x['available']) for x in q]}
 target=new_output(out,[capture,vo]);write(target/'formal_input.json',data);write(target/'TRACKING.json',{'native_tracking_rate':sum(native)/200,'failed_frames':[data['world_frames'][i] for i,v in enumerate(native) if not v]});write(target/'INPUT_PROVENANCE.json',{'vo_sha256':vo_sha256,'config_sha256':sha(config),'images_sha256':sha(capture/'images.csv'),'calibration_sha256':sha(capture/'calibration.yaml'),'noisy_imu_sha256':sha(capture/'imu_synthetic_noisy.csv'),'truth_read':False});freeze(target);return target
def fuse(formal,manifest_sha256,config,out,methods=('V','A','B')):
 formal=Path(formal);verify(formal,manifest_sha256);d=read(formal/'formal_input.json');cfg=read(config);require(len(d['times_s'])==200 and len(d['gyro_deltas'])==199,'200/199 gate')
 output,trace=rotation.compose_paths(d['first_rotation'],d['xyz'],d['visual_deltas'],d['gyro_deltas'],d['times_s'],d['visual_observations'],d['imu_observations'],cfg['weight_policy']);target=new_output(out,[formal])
 for m in methods:
  v=output[m];T=np.repeat(np.eye(4)[None],200,axis=0);T[:,:3,:3]=v['rotations'];T[:,:3,3]=v['xyz'];require(np.array_equal(T[:,:3,3],d['xyz']),'XYZ invariant');write(target/(m+'.json'),dict(world_frames=d['world_frames'],times_s=d['times_s'],poses=T.tolist()))
 tracking=read(formal/'TRACKING.json');require(tracking['native_tracking_rate']==1. and not tracking['failed_frames'],'Incomplete native V');write(target/'FRAME_WEIGHTS.json',trace);write(target/'RUN.json',{'methods':methods,'truth_read':False,'formal_manifest_sha256':manifest_sha256,'tracking':tracking,'fallback_sensor_steps':sum(r['reason'] in ('gyro_only_fallback','visual_only_fallback') for r in trace)});freeze(target);return target
def run_ablation(formal,manifest_sha256,config,out):
 formal=Path(formal);verify(formal,manifest_sha256);d=read(formal/'formal_input.json');policy=read(config)['weight_policy'];target=new_output(out,[formal]);base=(Path(__file__).parent/'rotation.py').read_text();methods=('B_full','B_no_quality','B_no_ema','B_no_gate','B_no_hysteresis','A_fixed')
 for name in methods:
  variant,_=ablation.log_variant(base,name if name not in ('B_no_quality','A_fixed') else 'B_full');v,tr=ablation.compose(variant,d,policy);T=ablation.asposes(v['A' if name in ('B_no_quality','A_fixed') else 'B']);require(np.array_equal(T[:,:3,3],d['xyz']),'XYZ invariant')
  write(target/(name+'.json'),dict(world_frames=d['world_frames'],times_s=d['times_s'],poses=T.tolist()));write(target/(name+'_weights.json'),ablation.states(tr,name))
 tracking=read(formal/'TRACKING.json');require(tracking['native_tracking_rate']==1. and not tracking['failed_frames'],'Incomplete native V');write(target/'RUN.json',{'methods':methods,'truth_read':False,'formal_manifest_sha256':manifest_sha256,'tracking':tracking,'fallback_sensor_steps':sum(r['reason'] in ('gyro_only_fallback','visual_only_fallback') for r in tr)});freeze(target);return target
def evaluate(outputs,output_manifest_sha256,images,truth,truth_sha256,out):
 outputs=Path(outputs);verify(outputs,output_manifest_sha256);run=read(outputs/'RUN.json');im=rows(images);keys=[int(r['left_frame']) for r in im];times=[float(r['timestamp_local_s']) for r in im];tracks={m:read(outputs/(m+'.json')) for m in run['methods']}
 for v in tracks.values():require(v['world_frames']==keys and v['times_s']==times and len(v['poses'])==200,'Output frame/time mismatch')
 require(sha(truth)==truth_sha256,'Truth SHA mismatch')
 _,G=geometry.truth_map(rows(truth),im);target=new_output(out,[outputs,Path(truth).parent]);records=[]
 for m,v in tracks.items():
  T=np.asarray(v['poses']);r=metrics.measure(T,G,times,run['tracking']['native_tracking_rate'],0 if m=='V' else run['fallback_sensor_steps']);rot=[metrics.angle(g[:3,:3].T@e[:3,:3]) for g,e in zip(G,T)];r.update(method=m,failed_frame_count=len(run['tracking']['failed_frames']),rotation_first_relative_rmse_deg=float(np.sqrt(np.mean(np.square(rot)))),rotation_first_relative_p95_deg=float(np.percentile(rot,95)),rotation_first_relative_max_deg=float(max(rot)))
  records.append(r)
 with (target/'METRICS.csv').open('x',newline='') as f:w=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n');w.writeheader();w.writerows(records)
 write(target/'SUMMARY.json',{'metrics':records,'truth_opened_only_after_output_validation':True,'scale_fit':False,'pairs':180,'no_position_benefit_claim':True});freeze(target);return target
