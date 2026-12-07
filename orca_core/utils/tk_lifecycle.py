"""Turn console interrupts and bootstrap shutdown into normal Tk cleanup."""
import os
import signal
import sys
import threading


def run_window(root, close):
    """Keep Python responsive to Ctrl+C without raising inside a Tk callback."""
    requested = threading.Event()
    previous = {}
    timer = None

    def request_shutdown(signum=None, frame=None):
        requested.set()

    def poll():
        nonlocal timer
        timer = None
        if requested.is_set():
            close()
        else:
            timer = root.after(100, poll)

    def watch_parent():
        # The bootstrap owns this private pipe; EOF also means the parent exited.
        sys.stdin.readline()
        requested.set()

    if os.environ.get('ORCA_GUI_PARENT_PIPE') == '1' and sys.stdin is not None:
        threading.Thread(target=watch_parent, daemon=True, name='orca-parent-watch').start()
    try:
        for name in ('SIGINT', 'SIGTERM', 'SIGBREAK'):
            sig = getattr(signal, name, None)
            if sig is not None:
                previous[sig] = signal.signal(sig, request_shutdown)
        timer = root.after(100, poll)
        root.mainloop()
    finally:
        if timer is not None:
            try:
                root.after_cancel(timer)
            except Exception:
                pass
        try:
            close()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
