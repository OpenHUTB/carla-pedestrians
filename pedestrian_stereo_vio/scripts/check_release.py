"""Offline content audit; reports filenames only, never prints suspected values."""
from pathlib import Path
import argparse,ast,hashlib,json,re
ROOT=Path(__file__).resolve().parents[1]
def check(require_manifest=False):
 issues=[];count=0;total=0
 forbidden=('/ro'+'ot/','/ho'+'me/','C:'+chr(92)+'Users'+chr(92),'connect.'+'cqa1','seeta'+'cloud','gli'+'kh','auto'+'dl-tmp')
 secrets=[re.compile(r'-----BEGIN [A-Z ]*PRIVATE KEY-----'),re.compile(r'\b(?:gh[pousr]_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|AKIA[0-9A-Z]{16}|sk-[A-Za-z0-9]{24,})\b'),re.compile(r'''(?i)(?:password|api_key|access_token|secret_key)\s*[:=]\s*["'][^"'\n]{6,}["']''')]
 for p in sorted(ROOT.rglob('*')):
  if p.is_symlink():issues.append({'file':p.relative_to(ROOT).as_posix(),'reason':'symlink'});continue
  if not p.is_file():continue
  name=p.relative_to(ROOT).as_posix();size=p.stat().st_size;count+=1;total+=size
  if size>1024*1024:issues.append({'file':name,'reason':'over1MiB'})
  if p.suffix.lower() in ('.npz','.mat','.bag','.db3','.tar','.gz','.zip','.pem','.key','.pyc'):issues.append({'file':name,'reason':'raw/archive/key/cache forbidden'})
  if p.suffix in ('.pdf','.png','.jpg'):continue
  try:text=p.read_text(encoding='utf-8')
  except UnicodeDecodeError:issues.append({'file':name,'reason':'unexpected binary'});continue
  for term in forbidden:
   if term in text:issues.append({'file':name,'reason':'private absolute path or host marker'})
  if any(x.search(text) for x in secrets):issues.append({'file':name,'reason':'potential secret; value redacted'})
  if p.suffix=='.py':
   try:ast.parse(text,filename=name)
   except SyntaxError:issues.append({'file':name,'reason':'syntax error'})
 if require_manifest:
  ledger=ROOT/'RELEASE_SHA256.txt'
  if not ledger.is_file():issues.append({'file':'RELEASE_SHA256.txt','reason':'missing ledger'})
  else:
   for line in ledger.read_text().splitlines():
    h,n=line.split('  ',1);q=Path(n)
    if q.is_absolute() or '..' in q.parts or not (ROOT/q).is_file() or hashlib.sha256((ROOT/q).read_bytes()).hexdigest()!=h:issues.append({'file':n,'reason':'hash/path mismatch'})
 return {'status':'RELEASE_CONTENT_CHECK_PASS' if not issues else 'RELEASE_CONTENT_CHECK_FAILED','files':count,'bytes':total,'issues':issues,'scans':['syntax','paths','secrets','symlinks','large_files','raw_data','hashes' if require_manifest else 'hashes_pending_final_manifest']}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--require-manifest',action='store_true');a=p.parse_args();v=check(a.require_manifest);print(json.dumps(v));raise SystemExit(0 if not v['issues'] else 2)
