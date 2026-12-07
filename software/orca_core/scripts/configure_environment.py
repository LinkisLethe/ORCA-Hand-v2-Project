"""Register the active Conda environment for the desktop launchers; no hardware I/O."""
import json
from pathlib import Path
import sys


def main():
    prefix = Path(sys.prefix).resolve()
    if not (prefix / 'conda-meta').is_dir() or (prefix / 'condabin').is_dir():
        raise SystemExit('Activate the project Conda environment first (conda activate robot_project).')
    path = Path(__file__).resolve().parents[1] / 'orca_environment.local.json'
    data = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
    data['conda_prefix'] = str(prefix)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'Desktop environment: {prefix}\nSaved local settings: {path}')


if __name__ == '__main__':
    main()
