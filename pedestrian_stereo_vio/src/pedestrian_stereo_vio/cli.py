"""Explicit offline command dispatch. No capture, download or automatic experiment."""
import argparse,csv,json
from pathlib import Path
from . import pipeline as p
def main(action):
 parser=argparse.ArgumentParser();parser.add_argument('--out',required=True)
 if action=='prepare':
  for n in ('capture','vo','vo-sha256','config'):parser.add_argument('--'+n,required=True)
 elif action in ('fuse','ablate'):
  for n in ('formal','manifest-sha256','config'):parser.add_argument('--'+n,required=True)
 elif action=='evaluate':
  for n in ('outputs','output-manifest-sha256','images','truth','truth-sha256'):parser.add_argument('--'+n,required=True)
 elif action=='stereo':
  parser.add_argument('--data-root',required=True);parser.add_argument('--sequence',required=True);parser.add_argument('--seed',type=int,choices=(0,11,23),required=True)
 else:raise ValueError('Unknown command')
 a=parser.parse_args()
 if action=='prepare':result=p.prepare(a.capture,a.vo,a.config,a.out,a.vo_sha256)
 elif action=='fuse':result=p.fuse(a.formal,a.manifest_sha256,a.config,a.out)
 elif action=='ablate':result=p.run_ablation(a.formal,a.manifest_sha256,a.config,a.out)
 elif action=='evaluate':result=p.evaluate(a.outputs,a.output_manifest_sha256,a.images,a.truth,a.truth_sha256,a.out)
 else:
  from . import stereo_frontend as est
  seq=Path(a.sequence);p.require(len(seq.parts)==1 and not seq.is_absolute() and a.sequence not in ('.','..'),'Sequence must be a literal directory name')
  data=Path(a.data_root).resolve()
  for row in p.rows(data/seq/'images.csv'):
   for key in ('left_path','right_path'):
    q=Path(row[key]);p.require(not q.is_absolute() and '..' not in q.parts,'Unsafe image path')
  out=p.new_output(a.out,[data]);est.DATA=data;est.OUT=out;est.cv2.setRNGSeed(a.seed);result=est.process(a.sequence);p.write(out/'parameters.json',est.PARAM);p.freeze(out)
 print(result)
