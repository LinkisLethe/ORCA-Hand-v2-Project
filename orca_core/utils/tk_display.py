"""Windows DPI setup for standalone Tk entry points."""
import sys


def enable_high_dpi():
    """Call before creating the first Tk window; leave host-app settings intact."""
    if sys.platform != 'win32':
        return
    import ctypes
    try:
        set_awareness = ctypes.windll.user32.SetProcessDpiAwarenessContext
        set_awareness.argtypes = [ctypes.c_void_p]
        set_awareness.restype = ctypes.c_bool
        if set_awareness(ctypes.c_void_p(-4)):
            return
    except (AttributeError, OSError):
        pass
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        ctypes.windll.user32.SetProcessDPIAware()


def display_scale(root):
    return root.winfo_fpixels('1i') / 96.0
