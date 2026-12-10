"""English-only display helpers shared by the desktop widgets."""
from tkinter import ttk


def tr(value):
    """Preserve English text and canonical control values unchanged."""
    return value


def display_var(source):
    """Bind labels directly to their English source variable."""
    return source


class DisplayCombobox(ttk.Combobox):
    """Display canonical English choices without translating stored values."""
