"""Validate immutable evidence files, ZIP CRCs and Git inclusion; no actuation."""
import argparse,hashlib,json,subprocess,zipfile
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('directory',type=Path)
parser.add_argument('--write',action='store_true')
args=parser.parse_args();root=args.directory.resolve()
manifest=root/'sha256.json'
files={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
       for p in sorted(root.rglob('*')) if p.is_file() and p!=manifest}
if args.write:
 assert not manifest.exists(),'refuse to overwrite archived manifest'
 manifest.write_text(json.dumps(files,indent=2)+'\n',encoding='utf-8')
else:
 assert json.loads(manifest.read_text())==files,'artifact hash/file set mismatch'
 repo=Path(subprocess.check_output(['git','rev-parse','--show-toplevel'],cwd=root,text=True).strip())
 tracked=set(subprocess.check_output(['git','ls-files','-z','--',str(root)],cwd=repo).decode().split('\0'))
 for p in root.rglob('*'):
  if p.is_file():assert p.relative_to(repo).as_posix() in tracked,f'untracked evidence: {p}'
for path in root.rglob('*.zip'):
 with zipfile.ZipFile(path) as z:
  assert z.testzip() is None,path
  assert all(not Path(n).is_absolute() and '..' not in Path(n).parts for n in z.namelist())
print(json.dumps(dict(files=len(files),zip_files=len(list(root.rglob('*.zip'))),
                     total_bytes=sum(p.stat().st_size for p in root.rglob('*') if p.is_file()),
                     written=args.write,hashes_verified=True,git_inclusion_verified=not args.write)))
