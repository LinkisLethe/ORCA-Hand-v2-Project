"""Download pinned official collision assets and V1000 geometry for comparison.

The v2.1 description is a reference, NOT a certified match to V1000 hardware.
No device is opened. Git blob hashes are checked before writing each asset.
"""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import urllib.request
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[1]
PRINT_URL = ('https://raw.githubusercontent.com/LinkisLethe/ORCA-Hand-v2-Project/'
             'main/hardware/3d_print/ORCA_v1000_NB_Right_P1S.3mf')
PRINT_SHA256 = '171ad400a1ba0e77d8f041ed5ae839aece36db245faa61bb1d9d2773335bb2ea'


def download_print_project():
    """Require the audited bytes even if the upstream branch changes."""
    path = ROOT / '.cache/collision_reference/ORCA_v1000_NB_Right_P1S.3mf'
    if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == PRINT_SHA256:
        return path
    with urllib.request.urlopen(PRINT_URL, timeout=120) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != PRINT_SHA256:
        raise ValueError('Print project checksum mismatch; refusing to replace the audited geometry')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


def download(repo, revision, destination, wanted):
    url = f'https://api.github.com/repos/{repo}/git/trees/{revision}?recursive=1'
    with urllib.request.urlopen(url, timeout=60) as response:
        tree = json.load(response)
    if tree.get('truncated'):
        raise ValueError('Incomplete source tree')
    entries = [e for e in tree['tree'] if e['type'] == 'blob' and wanted(e['path'])]

    def fetch(entry):
        path = (destination / entry['path']).resolve()
        if not path.is_relative_to(destination.resolve()):
            raise ValueError('Invalid source path')
        def valid(data):
            return hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest() == entry['sha']
        if path.is_file() and valid(path.read_bytes()):
            return
        with urllib.request.urlopen(f'https://raw.githubusercontent.com/{repo}/{revision}/{quote(entry["path"])}', timeout=60) as response:
            data = response.read()
        if not valid(data):
            raise ValueError(f'Checksum mismatch: {entry["path"]}')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    with ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(fetch, entries))
    return dict(repository=repo, revision=revision, files={e['path']: e['sha'] for e in entries})


def main():
    revision = json.loads((ROOT / 'upstream_teleop.json').read_text())['revisions']['orcahand_description']
    description = download('orcahand/orcahand_description', revision,
        ROOT / '.cache/upstream/orcahand_description',
        lambda p: p in ('README.md', 'LICENSE', 'v2/models/urdf/orcahand_right.urdf') or
        p.startswith('v2/models/assets/right/') and p.endswith('.stl'))
    hardware = download('LinkisLethe/orcahand-hardware', 'a5743dc54612371127ba8503d928ba3a6436c2d8',
        ROOT / '.cache/collision_reference/v1000',
        lambda p: p == 'LICENSE' or p.startswith('orca_v2/base/01_Fingers/') and p.endswith('.stl') or
        p.startswith('orca_v2/base/STEP Files/Hand/') and p.endswith('.step') or
        p == 'orca_v2/base/02_Carpals/R-Carpals.stl')
    manifest = dict(description=description, print_geometry=hardware,
        print_file='https://github.com/LinkisLethe/ORCA-Hand-v2-Project/blob/main/hardware/3d_print/ORCA_v1000_NB_Right_P1S.3mf',
        hardware_match_verified=False,
        note='V1000 print source and newer official description differ in revision; verify geometry and joint frames before hardware use.')
    download_print_project()
    manifest['print_sha256'] = PRINT_SHA256
    path = ROOT / '.cache/collision_reference/manifest.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    print(f'Verified {len(description["files"])} description files and {len(hardware["files"])} V1000 files. Hardware match not assumed.')


if __name__ == '__main__':
    main()
