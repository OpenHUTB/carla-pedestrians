"""Raw gyro only. Thresholds are supplied/frozen from NORMAL, never learned online."""
from dataclasses import dataclass
import numpy as np
@dataclass(frozen=True)
class DetectorConfig:
    median_samples:int=51
    ratio_samples:int=20
    stride_samples:int=5
    enter_windows:int=2
    recovery_windows:int=2
    max_gap_s:float=.0075
    def __post_init__(self):
        if (self.median_samples,self.ratio_samples,self.stride_samples,self.enter_windows,self.recovery_windows)!=(51,20,5,2,2):
            raise ValueError('V2 final detector parameters are frozen')
def detect(imu_times,gyro_rad_s,point_threshold_rad_s,ratio_threshold=.1,cfg=DetectorConfig()):
    t=np.asarray(imu_times,float);w=np.asarray(gyro_rad_s,float)
    if t.ndim!=1 or len(t)<70 or w.shape!=(len(t),3) or not np.isfinite(t).all() or not np.isfinite(w).all():raise ValueError('Malformed raw gyro')
    if np.any(np.diff(t)<=0) or np.max(np.diff(t))>cfg.max_gap_s:raise ValueError('Missing/duplicate/reversed IMU samples')
    if not np.isfinite(point_threshold_rad_s) or point_threshold_rad_s<=0 or not np.isfinite(ratio_threshold) or not 0<ratio_threshold<1:raise ValueError('Invalid frozen thresholds')
    active=False;enter=recovery=0;valid=[];records=[];events=[];ep=None;last_recovery=None
    for i in range(len(t)):
        med=np.median(w[i-50:i+1],axis=0) if i>=50 else None
        residual=None if med is None else float(np.linalg.norm(w[i]-med))
        if residual is not None:valid.append(residual)
        ratio=None if len(valid)<20 else float(np.mean(np.asarray(valid[-20:])>point_threshold_rad_s))
        emitted=ratio is not None and (i+1)%5==0
        if emitted:
            bad=ratio>ratio_threshold
            if not active:
                enter=enter+1 if bad else 0
                if enter>=2:
                    active=True;enter=recovery=0;ep={'trigger_time_s':float(t[i]),'recovery_time_s':None,'reason':'two_consecutive_raw_residual_ratio_windows'};events.append(ep)
            else:
                recovery=recovery+1 if not bad else 0
                if recovery>=2:
                    active=False;enter=recovery=0;last_recovery=float(t[i]);ep['recovery_time_s']=last_recovery
        records.append(dict(timestamp_s=float(t[i]),residual=residual,abnormal_ratio=ratio,window_count=20 if ratio is not None else min(len(valid),20),score_emitted=emitted,gate_state=active,trigger_time_s=ep['trigger_time_s'] if active else None,recovery_time_s=last_recovery,trigger_reason='raw_residual_ratio_above_threshold' if active else 'none'))
    return {'records':records,'events':events,'point_threshold_rad_s':float(point_threshold_rad_s),'ratio_threshold':float(ratio_threshold)}
def calibrate_normal(times,gyro):
    # Explicit calibration utility; not called by fusion, no abnormal inputs accepted.
    t=np.asarray(times,float);w=np.asarray(gyro,float)
    if w.shape!=(len(t),3) or len(t)<70 or not np.isfinite(w).all() or not np.isfinite(t).all() or np.any(np.diff(t)<=0):raise ValueError('Invalid NORMAL calibration input')
    residual=[np.linalg.norm(w[i]-np.median(w[i-50:i+1],axis=0)) for i in range(50,len(t))]
    point=1.05*float(max(residual))
    if point<=0:raise ValueError('Degenerate zero NORMAL residual; explicit external sensor threshold required')
    return {'point_residual_rad_s':point,'ratio_threshold':.1,'normal_only':True}
