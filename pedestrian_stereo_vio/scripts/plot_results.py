"""Regenerate compact per-scene rotation RPE plots from published metric tables."""
import argparse,csv,math,statistics,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from pedestrian_stereo_vio.pipeline import new_output
def run(metrics,out):
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 with Path(metrics).open() as f:rows=list(csv.DictReader(f))
 scenes=sorted({r['scene'] for r in rows});methods=list(dict.fromkeys(r['method'] for r in rows));target=new_output(out,[Path(metrics).parent]);fig,axes=plt.subplots(1,len(scenes),figsize=(3.6*len(scenes),3.5),squeeze=False)
 for ax,scene in zip(axes[0],scenes):
  means=[];half=[]
  for method in methods:
   v=[float(r['rpe_1s_rotation_rmse_deg']) for r in rows if r['scene']==scene and r['method']==method]
   if len(v)!=3:raise ValueError('Exactly three frozen seeds required')
   means.append(statistics.mean(v));half.append(4.302652729911275*statistics.stdev(v)/math.sqrt(3))
  ax.bar(range(len(methods)),means,yerr=half,capsize=3);ax.set_xticks(range(len(methods)),methods,rotation=30,ha='right');ax.set_title(scene);ax.set_ylabel('1-s rotation RPE RMSE (deg)')
 fig.tight_layout()
 for ext in ('svg','pdf'):fig.savefig(target/('rotation_rpe.'+ext),bbox_inches='tight')
 plt.close(fig)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--metrics',required=True);p.add_argument('--out',required=True);a=p.parse_args();run(a.metrics,a.out)
