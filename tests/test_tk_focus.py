"""Focus checks must support Tcl-only ttk popdown widgets."""
from unittest.mock import Mock
import tkinter as tk

import pytest

from orca_core.utils.tk_display import focus_in_window


@pytest.mark.parametrize('focused,expected', [
    ('.combo.popdown.f.l', True), ('.entry', True), ('.other.entry', False), ('', False),
])
def test_focus_resolves_tcl_popdown_without_python_widget(focused, expected):
    class Top:
        def __str__(self):
            return '.'
    top = Top()
    top.focus_get = Mock(side_effect=KeyError('popdown'))
    responses = {
        ('focus',): focused,
        ('winfo', 'toplevel', '.combo.popdown.f.l'): '.combo.popdown',
        ('winfo', 'parent', '.combo.popdown'): '.combo',
        ('winfo', 'toplevel', '.combo'): '.',
        ('winfo', 'toplevel', '.entry'): '.',
        ('winfo', 'toplevel', '.other.entry'): '.other',
        ('winfo', 'parent', '.other'): '.',
    }
    top.tk = Mock()
    top.tk.call.side_effect = lambda *args: responses[args]
    assert focus_in_window(top) is expected
    top.focus_get.assert_not_called()


def test_destroyed_focus_widget_stops_motion():
    top = Mock()
    top.tk.call.side_effect = tk.TclError('bad window path')
    assert not focus_in_window(top)
