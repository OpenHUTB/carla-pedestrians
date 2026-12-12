"""Truth-free V2 wrapper. Normal outputs are direct copies, not recomputed blends."""
from pathlib import Path
import csv,json
import numpy as np
from . import baseline_b as b
from .imu_disturbance_detector import detect
from .imu_protection import ProtectiveEMA,ProtectionConfig

def baseline_ema_state(record,baseline_cfg):
    if record['reason'] in ('gyro_only_fallback','visual_only_fallback'):return float(baseline_cfg['weight']['initial'])
    if record['reason']=='fixed_missing_quality':return float(baseline_cfg['weight']['missing_quality'])
    return float(record['alpha_B'])

def protect_baseline(baseline_rotations,baseline_trace,visual_deltas,gyro_deltas,camera_times,detection,baseline_cfg,config=ProtectionConfig()):
    B=np.asarray(baseline_rotations,float);times=np.asarray(camera_times,float);n=len(times)
    if B.shape!=(n,3,3) or n<2 or not np.isfinite(times).all() or np.any(np.diff(times)<=0) or len(baseline_trace)!=n-1 or len(visual_deltas)!=n-1 or len(gyro_deltas)!=n-1:raise ValueError('Malformed common inputs')
    for R in B:b.checked_rotation(R,1e-6)
    rec=detection['records'];dt=np.asarray([r['timestamp_s'] for r in rec])
    if len(dt)<2 or np.any(np.diff(dt)<=0) or dt[0]>times[0] or dt[-1]<times[-1]:raise ValueError('Detector clock does not cover camera exposures')
    # Caller supplies frozen RH body-relative increments. Never apply another optical conversion.
    for dv,dg in zip(visual_deltas,gyro_deltas):
        if dv is not None:b.checked_rotation(dv,1e-6)
        if dg is not None:b.checked_rotation(dg,1e-6)
    out=[B[0].copy()];Q=B[0].copy();ema=ProtectiveEMA(config);logs=[];previous_protect=False;restore=[]
    for i,t in enumerate(times[1:]):
        j=int(np.searchsorted(dt,t,side='right'))-1;r=rec[j];gate=bool(r['gate_state']);corr=ema.update(gate);tr=baseline_trace[i];alpha_B=float(tr['alpha_B']);baseline_ema=baseline_ema_state(tr,baseline_cfg)
        if not np.isfinite(alpha_B) or not 0<=alpha_B<=1:raise ValueError('Invalid baseline alpha')
        applied=corr if tr['reason']=='adaptive_quality' and visual_deltas[i] is not None and gyro_deltas[i] is not None else 0.
        alpha=float(np.clip(alpha_B-applied,config.minimum_weight,config.maximum_weight)) if applied>0 else alpha_B
        previous_Q=Q.copy();step_B=B[i].T@B[i+1]
        if applied>0:
            step=b.blend(np.asarray(visual_deltas[i]),np.asarray(gyro_deltas[i]),alpha,baseline_cfg['numerics']['log_pi_guard_rad']);Q=b.checked_rotation(Q@step,1e-6)
            mode='protecting' if gate else 'recovering'
        else:
            # No SO3 fusion, no cumulative update and no new baseline weight in normal state.
            alpha=alpha_B;step=step_B.copy();Q=B[i+1].copy();mode='normal_copy'
        if previous_protect and applied==0:restore.append({'time_s':float(t),'baseline_rotation_difference':float(np.max(abs(Q-B[i+1])))})
        previous_protect=applied>0;out.append(Q.copy());realized=previous_Q.T@Q
        logs.append(dict(step=i+1,timestamp_s=float(t),residual=r['residual'],abnormal_ratio=r['abnormal_ratio'],gate_state=gate,mode=mode,alpha_B=alpha_B,alpha_V2=alpha,baseline_ema_state=baseline_ema,baseline_ema_state_reused=baseline_ema,protection_ema_correction=ema.correction,applied_alpha_delta=alpha-alpha_B,trigger_time_s=r['trigger_time_s'],recovery_time_s=r['recovery_time_s'],trigger_reason=r['trigger_reason'],relative_rotation=step.tolist(),cumulative_rotation=Q.tolist(),realized_relative_rotation=realized.tolist(),reanchor_relative_discrepancy=float(np.max(abs(realized-step)))))
    return {'rotations':np.asarray(out),'baseline_rotations':B.copy(),'logs':logs,'detector_events':detection['events'],'baseline_restore_events':restore}

def compose_v2(first_rotation,xyz,visual_deltas,gyro_deltas,camera_times,visual_observations,old_imu_observations,baseline_cfg,raw_imu_times,raw_gyro,thresholds):
    base,trace=b.compose_paths(first_rotation,xyz,visual_deltas,gyro_deltas,camera_times,visual_observations,old_imu_observations,baseline_cfg)
    det=detect(raw_imu_times,raw_gyro,thresholds['point_residual_rad_s'],thresholds['ratio_threshold'])
    result=protect_baseline(base['B']['rotations'],trace,visual_deltas,gyro_deltas,camera_times,det,baseline_cfg)
    result['xyz']=np.asarray(xyz).copy();result['baseline_trace']=trace;result['detection']=det
    return result

def save_result(out,result):
    out=Path(out)
    if out.exists() or out.is_symlink():raise FileExistsError('Output exists')
    out.mkdir(parents=True)
    with (out/'trajectory.json').open('x') as f:json.dump({'rotations':result['rotations'].tolist()},f,allow_nan=False)
    with (out/'framewise.json').open('x') as f:json.dump(result['logs'],f,allow_nan=False)
