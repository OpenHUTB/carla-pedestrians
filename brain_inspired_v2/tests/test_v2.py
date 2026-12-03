import unittest,json,hashlib,shutil,tempfile
from pathlib import Path
import numpy as np
from src import baseline_b as b
from src.imu_disturbance_detector import detect,calibrate_normal,DetectorConfig
from src.imu_protection import ProtectiveEMA,ProtectionConfig
from src.v2_fusion import compose_v2,protect_baseline,save_result,baseline_ema_state
ROOT=Path(__file__).resolve().parents[1]
CFG=json.loads((ROOT/'configs/baseline_b_config.json').read_text())
TH=json.loads((ROOT/'configs/normal_thresholds.json').read_text())
REPORT={}
def synthetic(kind='normal'):
    times=np.arange(1,2001)*.005;w=np.tile([0.,0.,.03],(2000,1));mask=(times>=3)&(times<3.5)
    if kind=='spike':w[mask]+=np.array([.8,-.6,1.])
    if kind=='pulse':w[mask]+=np.tile(np.array([1.,-1.])[:,None],(50,3))*np.array([.9,-.7,1.1])
    return times,w

def synthetic_fusion(kind='normal'):
    t,w=synthetic(kind);camera=.01+np.arange(200)*.05
    delta=b.exp_so3(np.array([0.,0.,.03*.05]));dv=[delta.copy() for _ in range(199)];dg=[delta.copy() for _ in range(199)]
    obs=[dict(temporal_matches=700,pnp_correspondences=300,pnp_inliers=270,inlier_ratio=.9) for _ in range(199)]
    q=[dict(t_end_s=.25*i,score=1.,available=True) for i in range(1,41)]
    return compose_v2(np.eye(3),np.zeros((200,3)),dv,dg,camera,obs,q,CFG,t,w,dict(point_residual_rad_s=.05,ratio_threshold=.1))
class V2Tests(unittest.TestCase):
    def test_baseline_source_byte_exact(self):
        pin=json.loads((ROOT/'configs/v2_config.json').read_text())['baseline_b_source_sha256']
        self.assertEqual(hashlib.sha256((ROOT/'src/baseline_b.py').read_bytes()).hexdigest(),pin)
    def test_normal_output_bit_exact(self):
        r=synthetic_fusion();self.assertTrue(np.array_equal(r['rotations'],r['baseline_rotations']));self.assertTrue(all(x['alpha_B']==x['alpha_V2'] and x['baseline_ema_state']==x['baseline_ema_state_reused'] for x in r['logs']));REPORT['normal_max_matrix_diff']=float(np.max(abs(r['rotations']-r['baseline_rotations'])))
    def test_normal_detector_no_trigger(self):
        t,w=synthetic();self.assertEqual(detect(t,w,.05)['events'],[])
    def test_spike_detector_trigger(self):
        t,w=synthetic('spike');e=detect(t,w,.05)['events'];self.assertTrue(e);REPORT['spike_trigger_pass']=True
    def test_continuous_pulse_trigger(self):
        t,w=synthetic('pulse');self.assertTrue(detect(t,w,.05)['events']);REPORT['pulse_trigger_pass']=True
    def test_two_emission_entry(self):
        t,w=synthetic('spike');d=detect(t,w,.05);prev=False;streak=0
        for r in d['records']:
            if r['score_emitted']:
                streak=streak+1 if r['abnormal_ratio']>.1 else 0
                if r['gate_state'] and not prev:self.assertGreaterEqual(streak,2)
                prev=r['gate_state']
    def test_detector_two_normal_recovery(self):
        t,w=synthetic('spike');d=detect(t,w,.05);prev=False;streak=0
        for r in d['records']:
            if r['score_emitted']:
                streak=streak+1 if r['abnormal_ratio']<=.1 else 0
                if prev and not r['gate_state']:self.assertGreaterEqual(streak,2)
                prev=r['gate_state']
    def test_ratio_formula(self):
        t,w=synthetic('pulse');rs=detect(t,w,.05)['records'];i=650
        self.assertEqual(rs[i]['abnormal_ratio'],float(np.mean([r['residual']>.05 for r in rs[i-19:i+1]])))
    def test_detector_is_causal(self):
        t,w=synthetic();a=detect(t,w,.05)['records'];w[1600:]+=1.;z=detect(t,w,.05)['records'];self.assertEqual(a[:1500],z[:1500])
    def test_EMA_parameter(self):
        e=ProtectiveEMA();self.assertEqual(e.update(True),.0625)
    def test_EMA_recovery_clears(self):
        e=ProtectiveEMA();e.update(True)
        for _ in range(100):e.update(False)
        self.assertEqual(e.correction,0.)
    def test_recovery_returns_to_baseline(self):
        r=synthetic_fusion('spike');self.assertTrue(r['baseline_restore_events']);self.assertTrue(np.array_equal(r['rotations'][-1],r['baseline_rotations'][-1]))
    def test_weights_in_bounds(self):
        r=synthetic_fusion('spike');self.assertTrue(all(.1<=x['alpha_V2']<=.9 for x in r['logs']))
    def test_all_rotations_valid(self):
        r=synthetic_fusion('pulse')
        for Q in r['rotations']:b.checked_rotation(Q,1e-6)
    def test_positions_unchanged(self):
        r=synthetic_fusion('pulse');self.assertTrue(np.array_equal(r['xyz'],np.zeros((200,3))))
    def test_single_sensor_baseline_EMA(self):
        record=dict(reason='gyro_only_fallback',alpha_B=1.)
        self.assertEqual(baseline_ema_state(record,CFG),.5)
    def test_duplicate_time_rejected(self):
        t,w=synthetic();t[100]=t[99]
        with self.assertRaises(ValueError):detect(t,w,.05)
    def test_reversed_time_rejected(self):
        t,w=synthetic();t[100]=t[99]-.001
        with self.assertRaises(ValueError):detect(t,w,.05)
    def test_gap_rejected(self):
        t,w=synthetic()
        with self.assertRaises(ValueError):detect(np.delete(t,100),np.delete(w,100,axis=0),.05)
    def test_nonfinite_rejected(self):
        t,w=synthetic();w[100,0]=np.nan
        with self.assertRaises(ValueError):detect(t,w,.05)
    def test_invalid_threshold_rejected(self):
        t,w=synthetic()
        with self.assertRaises(ValueError):detect(t,w,0)
    def test_parameter_drift_rejected(self):
        with self.assertRaises(ValueError):DetectorConfig(enter_windows=3)
        with self.assertRaises(ValueError):ProtectionConfig(ema_beta=.5)
    def test_deterministic(self):
        t,w=synthetic('pulse');self.assertEqual(detect(t,w,.05),detect(t,w,.05))
    def test_output_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as temporary:
            p=Path(temporary)/'out';r=synthetic_fusion();save_result(p,r)
            with self.assertRaises(FileExistsError):save_result(p,r)
