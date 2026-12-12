"""Frozen blind gyro HF residual scorer. No injection, labels or truth."""
import math
import numpy as np
AXES = (b'gyro_x_rad_s', b'gyro_y_rad_s', b'gyro_z_rad_s')
RAW_FIELDS = (b'sample_index', b'world_frame', b'timestamp_world_s', b'timestamp_local_s', b'accel_x_m_s2', b'accel_y_m_s2', b'accel_z_m_s2', b'gyro_x_rad_s', b'gyro_y_rad_s', b'gyro_z_rad_s', b'source')
BLIND_FIELDS = (b'sample_index', b'timestamp_local_s', b'gyro_x_rad_s', b'gyro_y_rad_s', b'gyro_z_rad_s')


def require(ok, detail):
    if not ok:
        raise ValueError(detail)

def table(blob, fields):
    lines=blob.splitlines(keepends=True)
    require(lines and tuple(lines[0].rstrip(b"\r\n").split(b","))==fields,"Unexpected CSV header")
    data=[line.rstrip(b"\r\n").split(b",") for line in lines[1:]]
    require(all(len(r)==len(fields) and b'"' not in b",".join(r) for r in data),"Unexpected CSV quoting or column count")
    return lines,data

def observations(data, fields):
    c=fields.index(b"timestamp_local_s")
    g=fields.index(AXES[0])
    return (np.asarray([int(r[0]) for r in data]), np.asarray([float(r[c]) for r in data]),
            np.asarray([[float(v) for v in r[g:g+3]] for r in data]))

def blind_bytes(data):
    header=b",".join(BLIND_FIELDS)+b"\n"
    return header+b"".join(b",".join((r[0],r[3],*r[7:10]))+b"\n" for r in data)

def detect_stream(blob,cfg):
    _,rows=table(blob,BLIND_FIELDS)
    ids,t,w=observations(rows,BLIND_FIELDS)
    low,high=cfg["local_analysis_interval_s"]
    duration=cfg["window_s"]
    require(len(t)==cfg["input_rows"] and np.isfinite(t).all() and np.all(np.diff(t)>0),
            "Blind stream timestamp/load prerequisite failed")
    require(t[0]>=low and t[-1]<high,"Blind timestamp outside frozen analysis interval")
    count=round((high-low)/duration)
    require(math.isclose(high-low,count*duration),"Frozen window grid is not integral")
    streak=0
    results=[]
    for j in range(count):
        a=low+j*duration
        b=a+duration
        lo,hi=np.searchsorted(t,(a,b),side="left")
        ts=t[lo:hi]
        gyro=w[lo:hi]
        support=t[max(0,lo-1):hi]
        support_ids=ids[max(0,lo-1):hi]
        good=bool(len(ts)>=cfg["min_samples_in_window"] and np.isfinite(gyro).all() and
                  np.all(np.diff(support)<=cfg["max_support_gap_s"]) and np.all(np.diff(support_ids)==1) and
                  ts[0]-a<=cfg["max_support_gap_s"] and b-ts[-1]<=cfg["max_support_gap_s"])
        score=speed=None
        if good:
            q=(ts[1:-1]-ts[:-2])/(ts[2:]-ts[:-2])
            difference=gyro[1:-1]-(1-q[:,None])*gyro[:-2]-q[:,None]*gyro[2:]
            scales=cfg["nominal_axis_noise_rad_s"]*np.sqrt(1+(1-q)**2+q**2)
            score=float(np.sqrt(np.mean((difference/scales[:,None])**2)))
            speed=float(np.linalg.norm(np.mean(gyro,axis=0)))
        above=score is not None and score>=cfg["score_threshold"]
        streak=streak+1 if above else 0
        results.append(dict(window=j,t_start_s=a,t_end_s=b,samples=int(len(ts)),available=good,
                            high_frequency_score=score,mean_gyro_vector_norm_rad_s=speed,
                            alarm=bool(streak>=cfg["consecutive_windows"])))
    return results
