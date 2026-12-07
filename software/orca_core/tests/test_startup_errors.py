"""The console launcher must receive a failing exit status on startup errors."""
import json
from pathlib import Path
import runpy
import tkinter as tk
from tkinter import messagebox
from unittest.mock import Mock

import pytest


def test_missing_conda_environment_reports_failure_and_exits_nonzero(monkeypatch, tmp_path):
    window, alert = Mock(), Mock()
    monkeypatch.setattr(tk, 'Tk', Mock(return_value=window))
    monkeypatch.setattr(messagebox, 'showerror', alert)
    monkeypatch.setattr(json, 'loads', lambda _: {'conda_prefix': str(tmp_path / 'missing-env')})
    # main changes the working directory; restore it after the test.
    monkeypatch.chdir(tmp_path)
    entry = Path(__file__).resolve().parents[1] / 'start_orca.pyw'
    with pytest.raises(SystemExit) as exc:
        runpy.run_path(str(entry), run_name='__main__')
    assert exc.value.code == 1
    alert.assert_called_once()
    window.destroy.assert_called_once()
