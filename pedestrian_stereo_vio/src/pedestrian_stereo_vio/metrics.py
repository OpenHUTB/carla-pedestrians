"""Pure-array diagnostics. The caller must freeze trajectories before loading truth."""
import numpy as np

def inverse(T):
    Q=np.eye(4);Q[:3,:3]=T[:3,:3].T;Q[:3,3]=-Q[:3,:3]@T[:3,3];return Q
def angle(R):return float(np.degrees(np.arctan2(np.linalg.norm([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])/2,(np.trace(R)-1)/2)))
def pairs(times,tolerance_s=.00002):
    t=np.asarray(times);rows=[]
    if t.shape!=(200,) or not np.isfinite(t).all() or np.any(np.diff(t)<=0):raise ValueError('Time gate')
    for i in range(len(t)):
        j=int(np.searchsorted(t,t[i]+1))
        options=[k for k in (j-1,j) if i<k<len(t)]
        if options:
            k=min(options,key=lambda k:(abs(t[k]-t[i]-1),k))
            if abs(t[k]-t[i]-1)<=tolerance_s:rows.append((i,k))
    if len(rows)!=180:raise ValueError('Not 180 one-second pairs')
    return rows
def measure(estimated,truth,times,native_tracking_rate,fallback_steps):
    e=np.asarray(estimated);g=np.asarray(truth)
    if e.shape!=g.shape or e.shape!=(200,4,4) or not np.isfinite(e).all() or not np.isfinite(g).all():raise ValueError('Invalid complete pose arrays')
    for v in (e,g):
        if not np.allclose(v[:,3,:],[0,0,0,1],atol=1e-10,rtol=0) or not np.allclose(v[:,:3,:3].transpose(0,2,1)@v[:,:3,:3],np.eye(3),atol=1e-6,rtol=0) or not np.allclose(np.linalg.det(v[:,:3,:3]),1,atol=1e-6,rtol=0):raise ValueError('Invalid rigid poses')
    x=e[:,:3,3];y=g[:,:3,3];xc=x-x.mean(0);yc=y-y.mean(0)
    u,_,vt=np.linalg.svd(xc.T@yc);D=np.eye(3);D[2,2]=np.linalg.det(vt.T@u.T);R=vt.T@D@u.T
    err=np.linalg.norm(xc@R.T-yc,axis=1)
    translation=[];rotation=[]
    for i,j in pairs(times):
        E=inverse(inverse(g[i])@g[j])@(inverse(e[i])@e[j]);translation.append(np.linalg.norm(E[:3,3]));rotation.append(angle(E[:3,:3]))
    rmse=lambda a:float(np.sqrt(np.mean(np.square(a))))
    return dict(ate_rmse_m=rmse(err),ate_p95_m=float(np.percentile(err,95)),rpe_1s_translation_rmse_m=rmse(translation),rpe_1s_rotation_rmse_deg=rmse(rotation),rpe_rotation_p95_deg=float(np.percentile(rotation,95)),rpe_rotation_max_deg=float(np.max(rotation)),native_tracking_rate=float(native_tracking_rate),fallback_steps=int(fallback_steps),output_valid_rate=1.,pairs=180)
def seed_statistics(values):
    a=np.asarray(values,dtype=float)
    if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('All three fixed seeds required')
    sd=float(a.std(ddof=1));mean=float(a.mean());half=4.302652729911275*sd/np.sqrt(3)
    return dict(mean=mean,std=sd,median=float(np.median(a)),ci95=[mean-half,mean+half])
