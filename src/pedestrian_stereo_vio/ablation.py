"""Actual quality ablations; exact extraction of isolated numeric mechanism functions."""
import ast,types
import numpy as np
def need(x,msg):
 if not x:raise ValueError(msg)


def log_variant(source,mode):
 # Add an explicit state field without changing numeric operations.
 need(source.count('alpha_B_target=target,')==1,'EMA log insertion mismatch')
 s=source.replace('alpha_B_target=target,','ema_state=previous_alpha, alpha_B_target=target,')
 if mode=='B_no_ema':
  old='previous_alpha = previous_alpha + beta*(target-previous_alpha)';need(s.count(old)==1,'EMA formula mismatch');s=s.replace(old,'previous_alpha = target')
 elif mode in ('B_no_gate','B_no_hysteresis'):
  node=next(n for n in ast.parse(s).body if isinstance(n,ast.FunctionDef) and n.name=='imu_quality_series');segment=ast.get_source_segment(s,node)
  start=segment.index('        if rough:\n');end=segment.index('        outputs.append((end, score, q, "rough" if rough else "clear"))')
  if mode=='B_no_gate':replacement='        rough, enter, recover = False, 0, 0\n        q = policy["clear_quality"]\n'
  else:
   scale_start=segment.rindex('        if rough:\n')
   replacement='        rough = score >= policy["entry_score_at_least"]\n        enter, recover = 0, 0\n'+segment[scale_start:end]
  s=s.replace(segment,segment[:start]+replacement+segment[end:])
 ast.parse(s);m=types.ModuleType('isolated_'+mode);exec(compile(s,'isolated_'+mode,'exec'),m.__dict__);return m,s

def compose(m,d,policy):return m.compose_paths(d['first_rotation'],d['xyz'],d['visual_deltas'],d['gyro_deltas'],d['times_s'],d['visual_observations'],d['imu_observations'],policy)

def asposes(values):
 T=np.repeat(np.eye(4)[None],len(values['rotations']),axis=0);T[:,:3,:3]=values['rotations'];T[:,:3,3]=values['xyz'];return T

def states(trace,method):
 vals=[];previous_gate=False
 for r in trace:
  fixed=method in ('A_fixed','B_no_quality');alpha=r['alpha_A'] if fixed else r['alpha_B'];state=r['imu_state']
  gate_used=method in ('B_full','B_no_ema','B_no_hysteresis');active=gate_used and state=='rough'
  entered=active and not previous_gate;restored=previous_gate and gate_used and state=='clear';previous_gate=active
  vals.append({'step':r['step'],'t_start_s':r['t_start_s'],'timestamp_s':r['t_end_s'],'q_v':r['q_v'],'q_g':r['q_g'],'imu_quality_end_s':r['imu_quality_end_s'],'imu_score':r['imu_score'],'alpha_target':(.5 if fixed else r['alpha_B_target']),'alpha_actual':alpha,'visual_weight':1-alpha,'ema_state':(None if fixed or method=='B_no_ema' else r['ema_state']),'ema_used':not fixed and method!='B_no_ema','gate_state':state if gate_used else ('disabled' if method=='B_no_gate' else 'not_used'),'imu_state_diagnostic':state,'gate_active':active,'gate_entered':entered,'gate_recovered':restored,'fallback_state':r['reason'],'quality_used_for_weight':not fixed})
 return vals

def trace_metrics(trace):
 a=np.array([r['alpha_actual'] for r in trace]);delta=np.diff(a);tol=1e-12
 return {'gyro_weight_mean':float(a.mean()),'gyro_weight_std':float(a.std(ddof=1)),'gyro_weight_min':float(a.min()),'gyro_weight_max':float(a.max()),'visual_weight_mean':float((1-a).mean()),'visual_weight_std':float((1-a).std(ddof=1)),'visual_weight_min':float((1-a).min()),'visual_weight_max':float((1-a).max()),'weight_change_count':int(np.sum(abs(delta)>tol)),'weight_jitter_reversal_count':int(np.sum((abs(delta[:-1])>tol)&(abs(delta[1:])>tol)&(delta[:-1]*delta[1:]<0))),'gate_enter_count':sum(r['gate_entered'] for r in trace),'gate_recover_count':sum(r['gate_recovered'] for r in trace),'gate_active_steps':sum(r['gate_active'] for r in trace),'fallback_sensor_steps':sum(r['fallback_state'] in ('gyro_only_fallback','visual_only_fallback') for r in trace),'fallback_missing_quality_steps':sum(r['fallback_state']=='fixed_missing_quality' for r in trace),'fallback_total_steps':sum(r['fallback_state'] in ('gyro_only_fallback','visual_only_fallback','fixed_missing_quality') for r in trace)}
