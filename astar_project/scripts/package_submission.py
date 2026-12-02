#!/usr/bin/env python3
"""Package only source/build/test files under one course submission root."""
from pathlib import Path
import os
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'submission.tar.gz'


def main():
    files = [ROOT / name for name in ('Makefile', 'CMakeLists.txt', 'README.md',
             'Dockerfile.mbot', '.dockerignore', 'requirements-mbot.txt',
             'launch_mbot_docker.bash')]
    files.extend(ROOT / 'agent-notes' / name for name in
                 ('MBOT_EXPLORATION_DESIGN.md', 'MBOT_EXPLORATION_IMPLEMENTATION.md'))
    for folder in ('src', 'include', 'scripts', 'tests', 'local_tests'):
        for path in sorted((ROOT / folder).rglob('*')):
            if '__pycache__' in path.parts or path.name.startswith('.'):
                continue
            if path.is_symlink():
                raise ValueError(f'Refusing to package symlink: {path}')
            if path.is_file() and path.suffix in ('.cpp', '.hpp', '.sh', '.bash', '.py', '.md'):
                files.append(path)
    fd, temporary = tempfile.mkstemp(prefix='.submission-', suffix='.tar.gz', dir=ROOT)
    os.close(fd)
    try:
        with tarfile.open(temporary, 'w:gz', format=tarfile.PAX_FORMAT) as archive:
            for path in files:
                archive.add(path, arcname=str(Path('astar_project') / path.relative_to(ROOT)), recursive=False)
        os.replace(temporary, OUTPUT)
    finally:
        Path(temporary).unlink(missing_ok=True)
    print(f'Created {OUTPUT.name} ({len(files)} files, one astar_project/ root)')


if __name__ == '__main__':
    main()
