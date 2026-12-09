"""Fetch the official right-hand display model and its visual meshes."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from urllib.request import urlopen
from xml.etree import ElementTree as ET


def main():
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root / 'upstream_teleop.json').read_text(encoding='utf-8'))
    revision = config['revisions']['orcahand_description']
    package = root / '.cache' / 'upstream' / 'orcahand_description'
    model = root / config['models']['Right']['urdf']
    base = f'https://raw.githubusercontent.com/orcahand/orcahand_description/{revision}/'

    def fetch(path):
        if path.is_file():
            return
        with urlopen(base + path.relative_to(package).as_posix(), timeout=45) as response:
            data = response.read()
        path.parent.mkdir(parents=True, exist_ok=True)
        temp = path.with_suffix(path.suffix + '.part')
        temp.write_bytes(data)
        temp.replace(path)

    fetch(model)
    meshes = {
        package / mesh.attrib['filename'].removeprefix('package://orcahand_description/')
        for mesh in ET.parse(model).findall('.//visual/geometry/mesh')
    }
    with ThreadPoolExecutor(max_workers=5) as pool:
        list(pool.map(fetch, sorted(meshes)))
    print(f'ORCA right-hand display model ready: {len(meshes)} meshes')


if __name__ == '__main__':
    main()
