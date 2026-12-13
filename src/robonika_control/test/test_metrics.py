"""Regression scoring must reject transient crossings and incomplete trials."""

import importlib.util
from pathlib import Path

import numpy as np
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "tools/stress_report.py"
spec = importlib.util.spec_from_file_location("stress_report", SCRIPT)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


def test_recovery_requires_remaining_within_tolerance():
    t = np.arange(5.) + 29
    assert report.recovery(t, np.array([.3, .04, -.07, .05, 0]), .05) == 3
    assert report.recovery(t, np.array([.3, .04, -.07, .05, .1]), .05) == np.inf
    assert report.recovery(t, np.zeros(5), .05) == 0


def test_incomplete_trace_cannot_pass_by_ending_early(tmp_path):
    path = tmp_path / "short.csv"
    path.write_text("t,mode\n0,DISARMED\n1,HOVER\n")
    with pytest.raises(ValueError, match="Incomplete stress test"):
        report.load_trace(path)
