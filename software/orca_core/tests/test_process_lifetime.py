"""Real subprocess checks: closing a GUI and terminating its launcher."""
import ctypes
from ctypes import wintypes
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest


pytestmark = pytest.mark.skipif(os.name != 'nt', reason='Windows job ownership')
HELPER = Path(__file__).resolve().parents[1] / 'orca_core' / 'utils' / 'process_lifetime.py'


def test_reload_starts_fresh_child_without_auto_connection(tmp_path):
    marker = tmp_path / 'runs.txt'
    child = tmp_path / 'child.py'
    child.write_text(
        'import os\nfrom pathlib import Path\n'
        f'marker = Path({str(marker)!r})\n'
        'if os.environ.get("ORCA_RELOADED") != "1":\n'
        '    marker.write_text("first stopped")\n'
        '    raise SystemExit(75)\n'
        'assert marker.read_text() == "first stopped"\n'
        'marker.write_text("second started without automatic connection")\n',
        encoding='utf-8',
    )
    code = (
        'import os, runpy\n'
        f'run = runpy.run_path({str(HELPER)!r})["run_gui"]\n'
        f'raise SystemExit(run({[sys.executable, str(child)]!r}, cwd={str(tmp_path)!r}, env=os.environ))\n'
    )
    env = os.environ.copy()
    env.pop('ORCA_RELOADED', None)
    result = subprocess.run([sys.executable, '-S', '-c', code], env=env, capture_output=True, timeout=12)
    assert result.returncode == 0, result.stderr
    assert marker.read_text() == 'second started without automatic connection'


@pytest.mark.parametrize('terminate_parent', [False, True])
def test_gui_and_launcher_have_one_lifetime(tmp_path, terminate_parent):
    pid_file = tmp_path / 'pid.txt'
    child = tmp_path / 'child.py'
    child.write_text(
        'import os, tkinter as tk\nfrom pathlib import Path\n'
        'root = tk.Tk()\nroot.withdraw()\n'
        f'Path({str(pid_file)!r}).write_text(str(os.getpid()))\n'
        + ('' if terminate_parent else 'root.after(700, root.destroy)\n')
        + 'root.mainloop()\n', encoding='utf-8')
    code = ('import os, runpy\n'
            f'run = runpy.run_path({str(HELPER)!r})["run_child"]\n'
            f'raise SystemExit(run({[sys.executable, str(child)]!r}, cwd={str(tmp_path)!r}, env=os.environ.copy()))\n')
    parent = subprocess.Popen([sys.executable, '-S', '-c', code], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    handle = None
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    kernel.WaitForSingleObject.restype = wintypes.DWORD
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    try:
        deadline = time.monotonic() + 8
        while not pid_file.exists() and parent.poll() is None and time.monotonic() < deadline:
            time.sleep(0.02)
        assert pid_file.exists(), parent.communicate(timeout=2)
        handle = kernel.OpenProcess(0x100000, False, int(pid_file.read_text()))
        assert handle
        if terminate_parent:
            parent.terminate()
        parent.wait(timeout=8)
        if not terminate_parent:
            assert parent.returncode == 0, parent.communicate()
        assert kernel.WaitForSingleObject(handle, 5000) == 0, 'GUI child outlived launcher'
    finally:
        if parent.poll() is None:
            parent.kill()
            parent.wait(timeout=5)
        if handle:
            kernel.CloseHandle(handle)
