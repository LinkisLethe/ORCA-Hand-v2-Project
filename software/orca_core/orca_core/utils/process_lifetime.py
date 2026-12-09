"""Keep a Conda GUI child in the launching process's Windows lifetime."""
import ctypes
from ctypes import wintypes
import os
import subprocess
import time


RELOAD_GUI = 75

# Retain the job handle until process termination. Explicitly closing it would
# terminate this process too, since the launcher is a member of its own job.
_jobs = []


def contain_process_tree():
    if os.name != 'nt' or _jobs:
        return

    class BasicLimits(ctypes.Structure):
        _fields_ = [('process_time', ctypes.c_int64), ('job_time', ctypes.c_int64),
                    ('flags', wintypes.DWORD), ('min_working_set', ctypes.c_size_t),
                    ('max_working_set', ctypes.c_size_t), ('active_processes', wintypes.DWORD),
                    ('affinity', ctypes.c_size_t), ('priority', wintypes.DWORD),
                    ('scheduling', wintypes.DWORD)]

    class IoCounters(ctypes.Structure):
        _fields_ = [(name, ctypes.c_uint64) for name in
                    ('read_ops', 'write_ops', 'other_ops', 'read_bytes', 'write_bytes', 'other_bytes')]

    class ExtendedLimits(ctypes.Structure):
        _fields_ = [('basic', BasicLimits), ('io', IoCounters),
                    ('process_memory', ctypes.c_size_t), ('job_memory', ctypes.c_size_t),
                    ('peak_process_memory', ctypes.c_size_t), ('peak_job_memory', ctypes.c_size_t)]

    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.CreateJobObjectW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR]
    kernel.CreateJobObjectW.restype = wintypes.HANDLE
    kernel.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
    kernel.SetInformationJobObject.restype = wintypes.BOOL
    kernel.AssignProcessToJobObject.argtypes = [wintypes.HANDLE, wintypes.HANDLE]
    kernel.AssignProcessToJobObject.restype = wintypes.BOOL
    kernel.GetCurrentProcess.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    job = kernel.CreateJobObjectW(None, None)
    if not job:
        raise ctypes.WinError(ctypes.get_last_error())
    limits = ExtendedLimits()
    limits.basic.flags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
    if not kernel.SetInformationJobObject(job, 9, ctypes.byref(limits), ctypes.sizeof(limits)):
        error = ctypes.WinError(ctypes.get_last_error())
        kernel.CloseHandle(job)
        raise error
    # Descendants inherit membership from birth, avoiding a spawn/assign race.
    if not kernel.AssignProcessToJobObject(job, kernel.GetCurrentProcess()):
        error = ctypes.WinError(ctypes.get_last_error())
        kernel.CloseHandle(job)
        raise error
    _jobs.append(job)


def run_child(command, *, cwd, env):
    contain_process_tree()
    env = dict(env, ORCA_GUI_PARENT_PIPE='1')
    child = subprocess.Popen(command, cwd=cwd, env=env, stdin=subprocess.PIPE)
    try:
        try:
            # Poll rather than repeatedly raising TimeoutExpired inside the
            # Windows wait API: Python must get a chance to dispatch SIGINT.
            while child.poll() is None:
                time.sleep(0.1)
            return child.returncode
        except KeyboardInterrupt:
            try:
                child.stdin.write(b'shutdown\n')
                child.stdin.flush()
            except (BrokenPipeError, OSError):
                pass
            try:
                return child.wait(timeout=12)
            except (subprocess.TimeoutExpired, KeyboardInterrupt):
                return 130
    finally:
        try:
            child.stdin.close()
        except OSError:
            pass
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def run_gui(command, *, cwd, env):
    """Start the next GUI only after the previous process has exited."""
    code = run_child(command, cwd=cwd, env=env)
    while code == RELOAD_GUI:
        env = dict(env, ORCA_RELOADED='1')
        code = run_child(command, cwd=cwd, env=env)
    return code
