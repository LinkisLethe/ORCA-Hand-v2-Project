"""Double-click entry point using the project's Conda environment."""
from pathlib import Path
import json
import os
import runpy
import sys


def main():
    root = Path(__file__).resolve().parent
    os.chdir(root)
    current = Path(sys.prefix).resolve()
    settings = root / 'orca_environment.local.json'
    if settings.is_file():
        environment = Path(json.loads(settings.read_text(encoding='utf-8'))['conda_prefix']).resolve()
    elif (current / 'conda-meta').is_dir() and not (current / 'condabin').is_dir():
        environment = current
    else:
        environment = root / '.conda'
    executable = environment / 'pythonw.exe'
    if not executable.is_file():
        raise RuntimeError('Project Conda environment not found. Follow the README to create it.')
    if os.environ.get('ORCA_GUI_PARENT_PIPE') != '1':
        env = os.environ.copy()
        paths = [environment, environment / 'Library' / 'bin', environment / 'Scripts']
        env['PATH'] = os.pathsep.join(map(str, paths)) + os.pathsep + env.get('PATH', '')
        env['PYTHONUTF8'] = '1'
        # Bootstrap must also work in a Python without this project's packages.
        run_gui = runpy.run_path(str(root / 'orca_core' / 'utils' / 'process_lifetime.py'))['run_gui']
        return run_gui([str(executable), str(Path(__file__).resolve())], cwd=root, env=env)
    sys.path.insert(0, str(root))
    from orca_core.launcher import main as launch
    sys.argv = [sys.argv[0], '--debug-settings', str(root / 'servo_debug.json')]
    return launch()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as exc:
        import tkinter as tk
        from tkinter import messagebox
        window = tk.Tk()
        window.withdraw()
        messagebox.showerror('ORCA startup failed', f'{exc}\n\nCheck the project Conda environment and dependencies.', parent=window)
        window.destroy()
        raise SystemExit(1)
