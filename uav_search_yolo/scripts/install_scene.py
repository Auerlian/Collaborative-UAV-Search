#!/usr/bin/env python3
"""Install the separately obtained MA52 scene after validating all known hashes."""
import argparse,hashlib,json,shutil,sys,tempfile,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
EXPECTED='ebcc021bf3ab383ce8908ccf2bea790215a710566e263c71894cf01814aebc6d'
def sha(p):
 h=hashlib.sha256()
 with p.open('rb')as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return h.hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--source',type=Path,required=True);args=ap.parse_args();source=args.source.resolve();manifest=source/'checksums.json';target=ROOT/'Ma_EnvGen_52People_20261115'
 if target.exists():raise SystemExit(f'{target} already exists: refusing to replace it')
 if not manifest.is_file()or sha(manifest)!=EXPECTED:raise SystemExit('Scene checksum manifest is missing or has an unexpected SHA-256')
 entries=json.loads(manifest.read_text(encoding='utf-8'))
 with tempfile.TemporaryDirectory(prefix='.ma52-install-',dir=ROOT)as temporary:
  stage=Path(temporary)/'scene';stage.mkdir()
  for name,expected in entries.items():
   rel=Path(name)
   if rel.is_absolute()or '..'in rel.parts:raise SystemExit(f'Unsafe manifest path: {name}')
   raw=source/rel
   if any((source/Path(*rel.parts[:i])).is_symlink()for i in range(1,len(rel.parts)+1)):raise SystemExit(f'Symlink rejected: {name}')
   if not raw.is_file()or not raw.resolve().is_relative_to(source)or sha(raw)!=expected:raise SystemExit(f'Missing or modified scene file: {name}')
   dst=stage/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(raw,dst)
   if sha(dst)!=expected:raise SystemExit(f'Copy verification failed: {name}')
  shutil.copyfile(manifest,stage/'checksums.json')
  if target.exists():raise SystemExit('Scene target appeared during installation')
  os.rename(stage,target)
 print(f'Installed {len(entries)} verified scene files to {target}')
if __name__=='__main__':main()
