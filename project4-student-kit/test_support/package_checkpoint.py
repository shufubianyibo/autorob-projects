"""Package the Rust checkpoint without build output or old C++ reference copies."""
import hashlib
from pathlib import Path
import tarfile

ROOT=Path(__file__).resolve().parents[1]
ENTRIES=['.cargo','Cargo.toml','Cargo.lock','Makefile','README.md','src','vendor',
         'tests','test_support','robots_副本','spec','docs','agent-notes']
archive=ROOT/'submission.tar.gz'
temporary=ROOT/'submission.tar.gz.tmp'
def keep(info):
    parts=Path(info.name).parts
    if any(p in {'__pycache__','.build','.DS_Store'} for p in parts) or info.name.endswith(('.pyc','.pyo')):
        return None
    if info.issym() or info.islnk():
        raise ValueError(f'Unexpected link in submission: {info.name}')
    return info
with tarfile.open(temporary,'w:gz') as out:
    for entry in ENTRIES:
        out.add(ROOT/entry,arcname=entry,filter=keep)
with tarfile.open(temporary,'r:gz') as check:
    names=check.getnames()
    for required in ['Makefile','Cargo.toml','Cargo.lock','.cargo/config.toml','src/main.rs','src/ik.rs','tests/run_tests.py']:
        assert required in names,required
    assert not any(n.startswith(('target/','build/')) for n in names)
temporary.replace(archive)
digest=hashlib.sha256(archive.read_bytes()).hexdigest()
(ROOT/'submission.sha256').write_text(f'{digest}  submission.tar.gz\n')
print(f'{archive}: {archive.stat().st_size} bytes; SHA256 {digest}')
