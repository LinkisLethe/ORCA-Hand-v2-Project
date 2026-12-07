"""Windows DPI setup for standalone Tk entry points."""
import sys
import tkinter as tk


def focus_in_window(top):
    """Check Tcl widget ownership, including ttk's Python-less popdown."""
    try:
        focused = str(top.tk.call('focus'))
        if not focused:
            return False
        owner = str(top.tk.call('winfo', 'toplevel', focused))
        while owner:
            if owner == str(top):
                return True
            if not owner.endswith('.popdown'):
                return False
            # A ttk Combobox popdown is its own toplevel. Its parent belongs
            # to the main window, even though nametowidget cannot resolve it.
            parent = str(top.tk.call('winfo', 'parent', owner))
            owner = str(top.tk.call('winfo', 'toplevel', parent)) if parent else ''
        return False
    except tk.TclError:
        # A widget can disappear between the focus and ownership queries.
        return False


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
