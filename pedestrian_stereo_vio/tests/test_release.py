"""Synthetic-only release regression suite; no external datasets or CARLA."""
import csv,json,math,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import numpy as np
from pedestrian_stereo_vio import rotation as r,imu_preprocess as imu,imu_quality as q,metrics,geometry,ablation,pipeline as p
ROOT=Path(__file__).resolve().parents[1]
POLICY=p.read(ROOT/'configs/frozen_config.json')['weight_policy']
class ReleaseTests(unittest.TestCase):
 def data(self):
  times=(np.arange(200)+1)*.05;D=[np.eye(3).tolist() for _ in range(199)]
  return {'schema':'truth_free_body_observation_arrays_v1','times_s':times.tolist(),'world_frames':list(range(10010,12001,10)),'first_rotation':np.eye(3).tolist(),'xyz':np.column_stack((np.arange(200)*.05,np.zeros(200),np.zeros(200))).tolist(),'visual_deltas':D,'gyro_deltas':D,'visual_observations':[dict(temporal_matches=400,pnp_correspondences=100,pnp_inliers=90,inlier_ratio=.9) for _ in D],'imu_observations':[dict(t_end_s=(i+1)*.25,score=.5,available=True) for i in range(40)]}
 def test_rotation_endpoints(self):
  a=np.eye(3);b=r.exp_so3(np.array([0,0,.2]));np.testing.assert_array_equal(r.blend(a,b,0,1e-6),a);np.testing.assert_array_equal(r.blend(a,b,1,1e-6),b)
 def test_rotation_direction(self):
  d=r.exp_so3(np.array([0,0,.2]));np.testing.assert_allclose(r.log_so3(d,1e-6),[0,0,.2],atol=1e-12)
 def test_bad_rotation_rejected(self):
  with self.assertRaises(ValueError):r.checked_rotation(np.ones((3,3)),1e-6)
 def test_zero_gyro(self):
  D,_=imu.integrate_window(np.array([0.,.1,.2]),np.zeros((3,3)),.025,.175,(0,2));np.testing.assert_array_equal(D,np.eye(3))
 def test_nonuniform_midpoint(self):
  t=np.array([0.,.07,.2]);w=np.tile([0,0,.3],(3,1));D,_=imu.integrate_window(t,w,.025,.175,(0,2));np.testing.assert_allclose(D,r.exp_so3(np.array([0,0,.045])),atol=1e-12)
 def test_bracket_missing(self):self.assertIsNotNone(imu.window_bounds(np.array([.1,.2]),0,.2,.2)[1])
 def test_gap_rejection(self):self.assertEqual(imu.window_bounds(np.array([0,.02,.03]),0,.03,.0075)[1],'imu_gap_exceeds_frozen_limit')
 def test_extrinsic_conjugation(self):
  R=r.exp_so3(np.array([math.pi/2,0,0]));D=r.exp_so3(np.array([0,0,.2]));np.testing.assert_allclose(R@D@R.T,r.exp_so3(R@np.array([0,0,.2])),atol=1e-12)
 def test_quality_formula(self):
  v=r.visual_quality(dict(temporal_matches=2500,pnp_correspondences=1250,pnp_inliers=1000,inlier_ratio=.8),POLICY['visual_quality']);self.assertGreater(v,.8);self.assertLessEqual(v,1)
 def test_quality_bad_fraction(self):
  with self.assertRaises(ValueError):r.visual_quality(dict(temporal_matches=400,pnp_correspondences=100,pnp_inliers=90,inlier_ratio=.5),POLICY['visual_quality'])
 def test_gate_hysteresis(self):
  x=[dict(t_end_s=(i+1)*.25,score=v,available=True) for i,v in enumerate([3.,3.,1.,1.])];a=r.imu_quality_series(x,POLICY['imu_quality'],1e-12);self.assertEqual([v[3] for v in a],['clear','rough','rough','clear'])
 def test_quality_unavailable(self):
  a=r.imu_quality_series([dict(t_end_s=.25,score=None,available=False)],POLICY['imu_quality'],1e-12);self.assertIsNone(a[0][2])
 def test_actual_ablations_synthetic(self):
  source=(ROOT/'src/pedestrian_stereo_vio/rotation.py').read_text();mods={k:ablation.log_variant(source,k)[0] for k in ('B_full','B_no_ema','B_no_gate','B_no_hysteresis')}
  d=self.data();d['gyro_deltas']=[r.exp_so3(np.array([0,0,.001])).tolist() for _ in range(199)];v,t=ablation.compose(mods['B_full'],d,POLICY);x,y=ablation.compose(r,d,POLICY);np.testing.assert_array_equal(v['B']['rotations'],x['B']['rotations']);self.assertEqual([q['alpha_B'] for q in t],[q['alpha_B'] for q in y])
 def test_no_ema(self):
  m,_=ablation.log_variant((ROOT/'src/pedestrian_stereo_vio/rotation.py').read_text(),'B_no_ema');_,t=ablation.compose(m,self.data(),POLICY);self.assertTrue(all(v['alpha_B']==v['alpha_B_target'] for v in t if v['alpha_B_target'] is not None))
 def test_no_gate(self):
  m,_=ablation.log_variant((ROOT/'src/pedestrian_stereo_vio/rotation.py').read_text(),'B_no_gate');a=m.imu_quality_series([dict(t_end_s=.25,score=20.,available=True)],POLICY['imu_quality'],1e-12);self.assertEqual(a[0][2],1)
 def test_single_threshold(self):
  m,_=ablation.log_variant((ROOT/'src/pedestrian_stereo_vio/rotation.py').read_text(),'B_no_hysteresis');a=m.imu_quality_series([dict(t_end_s=.25,score=3.,available=True),dict(t_end_s=.5,score=2.2,available=True)],POLICY['imu_quality'],1e-12);self.assertEqual([v[3] for v in a],['rough','clear'])
 def test_180_pairs(self):self.assertEqual(len(metrics.pairs(self.data()['times_s'])),180)
 def test_identical_metrics_zero(self):
  d=self.data();T=np.repeat(np.eye(4)[None],200,axis=0);T[:,:3,3]=d['xyz'];m=metrics.measure(T,T,d['times_s'],1.,0);self.assertLess(m['ate_rmse_m'],1e-12);self.assertEqual(m['rpe_1s_rotation_rmse_deg'],0)
 def test_truth_transform_order(self):
  a=np.eye(4);a[0,3]=3;b=np.eye(4);b[0,3]=5;self.assertEqual((geometry.invert(a)@b)[0,3],2)
 def test_existing_output_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   with self.assertRaises(ValueError):p.new_output(d)
 def test_nested_output_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   with self.assertRaises(ValueError):p.new_output(Path(d)/'child',[d])
 def test_manifest_tamper(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);p.write(root/'a.json',{'x':1});h=p.freeze(root);(root/'a.json').write_text('{}')
   with self.assertRaises(ValueError):p.verify(root,h)
 def test_truth_gate_precedes_truth_open(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d)
   with patch.object(p,'rows',side_effect=AssertionError('Must not read truth or camera')):
    with self.assertRaises(FileNotFoundError):p.evaluate(root,'0'*64,'missing','missing','0'*64,root/'new')
 def test_fusion_and_ablation_pipeline(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);formal=root/'formal';formal.mkdir();p.write(formal/'formal_input.json',self.data());p.write(formal/'TRACKING.json',{'native_tracking_rate':1.,'failed_frames':[]});h=p.freeze(formal)
   v=p.fuse(formal,h,ROOT/'configs/frozen_config.json',root/'vab');p.verify(v,p.sha(v/'MANIFEST.json'));out=p.run_ablation(formal,h,ROOT/'configs/frozen_config.json',root/'ablate');a=p.read(out/'B_no_quality.json');b=p.read(out/'A_fixed.json');self.assertEqual(a['poses'],b['poses'])
 def test_prepare_synthetic_input_without_truth(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);cap=root/'capture';cap.mkdir();cal=p.read(ROOT/'configs/calibration.yaml');p.write(cap/'calibration.yaml',cal);E=geometry.rig_matrix(cal);ims=[];vo=[]
   for i,t in enumerate(self.data()['times_s']):
    frame=10000+(i+1)*10;ims.append(dict(index=i,left_frame=frame,right_frame=frame,timestamp_local_s=t));T=np.eye(4);T[0,3]=i*.05;C=geometry.invert(E)@T@E;vo.append(dict(index=i,frame=frame,timestamp_s=t,pose_valid='1',status='init' if i==0 else 'tracked',reference_frame='' if i==0 else str(frame-10),temporal_matches=400,pnp_correspondences=100,pnp_inliers=90,inlier_ratio=.9,T_C0_Ci_json=json.dumps(C.tolist())))
   for filename,rs in [('images.csv',ims),('vo.csv',vo)]:
    with (cap/filename).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
   fields=[v.decode() for v in q.RAW_FIELDS]
   with (cap/'imu_synthetic_noisy.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(fields)
    for i in range(1,2001):w.writerow([i,10000+i,50+i*.005,i*.005,0,0,9.81,0,0,0,'synthetic_test'])
   out=p.prepare(cap,cap/'vo.csv',ROOT/'configs/frozen_config.json',root/'formal',p.sha(cap/'vo.csv'));self.assertEqual(len(p.read(out/'formal_input.json')['gyro_deltas']),199);self.assertFalse((cap/'evaluation_only').exists())
 def test_high_speed_constant_gyro_not_high_frequency_noise(self):
  rows=[[str(i).encode(),str(i).encode(),str(i*.005).encode(),str(i*.005).encode(),b'0',b'0',b'0',b'0',b'0',b'2',b'test'] for i in range(1,2000)]
  policy=p.read(ROOT/'configs/frozen_config.json')['detection_policy'];result=q.detect_stream(q.blind_bytes(rows),dict(policy,input_rows=len(rows)));self.assertTrue(all(v['high_frequency_score']<1e-10 for v in result if v['available']))
if __name__=='__main__':unittest.main(verbosity=2)
