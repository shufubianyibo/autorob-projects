"""Create a final archive separately from the historical checkpoint artifacts."""
import hashlib
import tarfile
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
ENTRIES=['.cargo','Cargo.toml','Cargo.lock','Makefile','README.md','src','vendor',
         'tests','test_support','robots_副本','spec','docs','agent-notes']


def keep(info):
    if any(p in {'__pycache__','.build','.DS_Store'} for p in Path(info.name).parts) or info.name.endswith(('.pyc','.pyo')):
        return None
    if not (info.isfile() or info.isdir()):raise ValueError(f'Unexpected archive entry: {info.name}')
    info.uid=info.gid=0;info.uname=info.gname=''
    return info


def main():
    output=ROOT/'final-submission';output.mkdir(exist_ok=True)
    archive=output/'submission.tar.gz';temporary=output/'submission.tar.gz.tmp'
    with tarfile.open(temporary,'w:gz') as out:
        for entry in ENTRIES:out.add(ROOT/entry,arcname=entry,filter=keep)
    with tarfile.open(temporary,'r:gz') as source:
        names=source.getnames()
        for name in ['Makefile','Cargo.toml','Cargo.lock','.cargo/config.toml','src/ik.rs','vendor/roxmltree/Cargo.toml']:
            assert name in names,name
        assert not any(n.startswith(('target/','final-submission/')) or n.endswith('.tar.gz') for n in names)
    temporary.replace(archive)
    digest=hashlib.sha256(archive.read_bytes()).hexdigest()
    (output/'submission.sha256').write_text(f'{digest}  submission.tar.gz\n')
    print(f'{archive}: {archive.stat().st_size} bytes; SHA256 {digest}',flush=True)

if __name__=='__main__':main()
