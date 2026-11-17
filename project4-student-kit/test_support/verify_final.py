"""Validate a fresh extraction with an empty Cargo home, including live TCP tests."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tarfile
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]


def main():
    archive=ROOT/'final-submission/submission.tar.gz'
    expected=(archive.parent/'submission.sha256').read_text().split()[0]
    assert hashlib.sha256(archive.read_bytes()).hexdigest()==expected
    temp=Path(tempfile.mkdtemp(prefix='autorob-final-'));project=temp/'project';project.mkdir()
    home=temp/'cargo-home';home.mkdir();env=dict(os.environ,CARGO_HOME=str(home),TESTS='-v')
    started=time.monotonic()
    with tarfile.open(archive) as source:
        for entry in source.getmembers():
            assert not Path(entry.name).is_absolute() and '..' not in Path(entry.name).parts
            assert entry.isfile() or entry.isdir()
        source.extractall(project,filter='data')
    checks=[]
    def run(command):
        start=time.monotonic()
        subprocess.run(command,cwd=project,env=env,check=True)
        elapsed=time.monotonic()-start
        checks.append({'command':command,'status':'PASS','seconds':round(elapsed,3)})
        print(f'PASS {command}: {elapsed:.3f}s',flush=True)
    run(['make','build'])
    print(f'Extraction + clean offline build: {time.monotonic()-started:.3f}s',flush=True)
    run(['cargo','test','--offline','--locked'])
    run(['make','clean']);assert not (project/'target').exists()
    run(['make','build'])
    run(['python3','test_support/check_checkpoint.py'])
    # Verify every archived file matches current workspace and the tested extraction.
    count=0
    with tarfile.open(archive) as source:
        for entry in source.getmembers():
            if entry.isfile():
                data=source.extractfile(entry).read()
                assert data==(ROOT/entry.name).read_bytes()==(project/entry.name).read_bytes(),entry.name
                count+=1
    assert not (home/'registry').exists(), 'unexpected registry access'
    print(f'PASS {count} archived files match source/tested extraction; no registry cache. Extraction: {project}',flush=True)
    report={'status':'PASS','archive_sha256':expected,'file_count':count,'checks':checks,
            'source_and_extraction_match':True,'empty_cargo_home':str(home),'extraction':str(project),
            'platform':subprocess.check_output(['uname','-sm'],text=True).strip(),
            'rustc':subprocess.check_output(['rustc','--version'],text=True).strip()}
    (archive.parent/'verification.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':main()
