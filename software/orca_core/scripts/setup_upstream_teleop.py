"""Reproduce the isolated Conda stack from pinned official GitHub sources."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
import runpy
from pathlib import Path
import shutil
import subprocess
import urllib.request


def blob_hash(data):
    return hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest()


def download_sources(root, config):
    cache = root / '.cache' / 'upstream'
    for repo, revision in config['revisions'].items():
        url = f'https://api.github.com/repos/orcahand/{repo}/git/trees/{revision}?recursive=1'
        with urllib.request.urlopen(url, timeout=40) as response:
            tree = json.load(response)
        if tree.get('truncated'):
            raise RuntimeError(f'Incomplete Git tree: {repo}')
        entries = []
        for entry in tree['tree']:
            path = entry['path']
            wanted = path in ('LICENSE', 'pyproject.toml', 'README.md')
            wanted |= repo == 'orca_core' and path.startswith('orca_core/')
            wanted |= repo == 'orca_teleop' and path.startswith('src/')
            wanted |= repo == 'orcahand_description' and path in (
                'v2/models/urdf/orcahand_right.urdf',)
            if wanted and entry['type'] == 'blob':
                entries.append(entry)

        def fetch(entry):
            dest = (cache / repo / entry['path']).resolve()
            if not dest.is_relative_to((cache / repo).resolve()):
                raise ValueError('Invalid upstream path')
            if dest.exists() and blob_hash(dest.read_bytes()) == entry['sha']:
                return
            url = f'https://raw.githubusercontent.com/orcahand/{repo}/{revision}/{entry["path"]}'
            with urllib.request.urlopen(url, timeout=60) as response:
                data = response.read()
            if blob_hash(data) != entry['sha']:
                raise ValueError(f'Git blob checksum mismatch: {repo}/{entry["path"]}')
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(data)

        with ThreadPoolExecutor(max_workers=6) as pool:
            list(pool.map(fetch, entries))
        print(f'{repo}@{revision}: verified {len(entries)} files', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, help='Dedicated orca_teleop Conda environment path')
    parser.add_argument('--download-only', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root / 'upstream_teleop.json').read_text(encoding='utf-8'))
    local_path = root / 'orca_environment.local.json'
    local = json.loads(local_path.read_text(encoding='utf-8')) if local_path.exists() else {}
    download_sources(root, config)
    if args.download_only:
        return
    if config.get('gesture_model_path'):
        assets = runpy.run_path(str(root / 'orca_core/vision/assets.py'))
        gesture_model = root / config['gesture_model_path']
        if (not gesture_model.is_file() or hashlib.sha256(gesture_model.read_bytes()).hexdigest()
                != assets['GESTURE_MODEL_SHA256']):
            assets['download_gesture_model'](gesture_model)
    prefix = args.prefix or local.get('teleop_conda_prefix')
    if not prefix:
        parser.error('Pass --prefix for the dedicated Conda environment')
    prefix = Path(prefix).resolve()
    if str(prefix).lower() == str(Path(local.get('conda_prefix', root)).resolve()).lower():
        parser.error('The teleop environment must differ from the driver environment')
    if not (prefix / 'conda-meta').is_dir():
        conda = os.environ.get('CONDA_EXE') or shutil.which('conda.exe') or shutil.which('conda')
        if not conda:
            parser.error('Activate Conda first')
        subprocess.run([conda, 'create', '--prefix', str(prefix), 'python=3.10', 'pip', '-y'], check=True)
    python = prefix / ('python.exe' if os.name == 'nt' else 'bin/python')
    cache = root / '.cache' / 'upstream'
    command = [str(python), '-m', 'pip', 'install', str(cache / 'orca_core'),
               str(cache / 'orca_teleop') + '[mediapipe]']
    lock = root / 'requirements-upstream.txt'
    if lock.is_file():
        command += ['-r', str(lock)]
    subprocess.run(command, check=True)
    subprocess.run([str(python), '-m', 'pip', 'check'], check=True)
    subprocess.run([str(python), '-I', str(root / 'scripts/upstream_teleop_worker.py'),
                    '--settings', str(root / 'upstream_teleop.json'), '--check'], check=True)
    local['teleop_conda_prefix'] = str(prefix)
    local_path.write_text(json.dumps(local, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
