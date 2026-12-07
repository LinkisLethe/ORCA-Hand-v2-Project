"""Exercise interrupt cleanup in real GUI processes, without hardware."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('bootstrap', [False, True])
def test_ctrl_c_closes_gui_and_runs_cleanup(tmp_path, bootstrap):
    marker = tmp_path / 'closed.txt'
    child = tmp_path / 'gui.py'
    child.write_text(
        'import signal, sys, tkinter as tk\n'
        'from pathlib import Path\n'
        f'sys.path.insert(0, {str(ROOT)!r})\n'
        'from orca_core.launcher import LauncherWindow\n'
        'from orca_core.utils.tk_lifecycle import run_window\n'
        'root = tk.Tk()\nroot.withdraw()\n'
        f'window = LauncherWindow(root, {str(ROOT / "servo_debug.json")!r}, auto_connect=False, preload_vision=False)\n'
        'window.show_joints()\n'
        'def close():\n'
        '    window.close()\n'
        '    assert window.controller.snapshot()[0] == "closed"\n'
        f'    Path({str(marker)!r}).write_text("cleaned")\n'
        + ('' if bootstrap else 'root.after(200, lambda: signal.raise_signal(signal.SIGINT))\n')
        + 'run_window(root, close)\n', encoding='utf-8')
    if bootstrap:
        # Model Ctrl+C in the environment-switching parent, with a pythonw child.
        executable = Path(sys.executable).with_name('pythonw.exe') if os.name == 'nt' else Path(sys.executable)
        code = (
            'import os, sys, threading, _thread\n'
            f'sys.path.insert(0, {str(ROOT)!r})\n'
            'from orca_core.utils.process_lifetime import run_child\n'
            'threading.Timer(1, _thread.interrupt_main).start()\n'
            f'raise SystemExit(run_child({[str(executable), str(child)]!r}, cwd={str(ROOT)!r}, env=os.environ.copy()))\n'
        )
        command = [sys.executable, '-X', 'utf8', '-c', code]
    else:
        command = [sys.executable, '-X', 'utf8', str(child)]
    process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        out, err = process.communicate(timeout=20)
        assert process.returncode == 0, (out, err)
        assert marker.read_text() == 'cleaned'
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5)
