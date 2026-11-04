"""pyOpt with its SNOPT interface, as Bala's Python servers use it (MIGRATION.md M9 F3): built by
scripts/build_pyopt.sh from the madebr fork (Python 3 port of pyOpt 1.2.0) and the SNOPT 7.5-1.4
source, the SNOPT build his runs used."""

import re

import numpy as np
import pytest

from in_grasp.paths import REPO_ROOT

pyOpt = pytest.importorskip("pyOpt", reason="pyOpt not installed: scripts/build_pyopt.sh")
if not hasattr(pyOpt, "SNOPT"):
    pytest.skip("pyOpt built without SNOPT (scripts/build_pyopt.sh)", allow_module_level=True)

# His options in relocate_finger_kinematic_server.py; pyOpt passes iPrint/iSumm on to SNOPT, which
# doesn't know them (his summary file shows the same "Keyword not recognized" lines).
HIS_OPTIONS = {"Iterations limit": 1000, "Solution": "Yes", "iPrint": 1, "iSumm": 1, "Problem Type": "Minimize"}
HIS_SUMMARY = REPO_ROOT / "grasp_gaits" / "deprecated" / "SNOPT_summary.out"
# Option lines that don't depend on the problem's size.
SIZE_FREE = ("Elastic weight", "Major optimality tol", "Major feasibility tol", "Function precision",
             "Major step limit", "Verify level", "Derivative level", "Crash option", "Scale option",
             "Minor feasibility tol", "Minor optimality  tol", "Proximal Point method", "Linesearch tolerance",
             "Violation limit", "Unbounded step size", "Pivot tolerance", "Hessian updates")  # fmt: skip


def tp37(x):
    """Schittkowski's TP37: min -x1 x2 x3, f* = -3456 at x* = [24, 12, 12]."""
    return -x[0] * x[1] * x[2], [x[0] + 2.0 * x[1] + 2.0 * x[2] - 72.0, -x[0] - 2.0 * x[1] - 2.0 * x[2]], 0


def options(text: str) -> dict[str, str]:
    """SNOPT's option listing (three 40-character "Name....  value" columns per line), size-free only."""
    block = text[text.index(" Parameters") : text.index(" Miscellaneous")]
    out = {}
    for line in block.splitlines():
        for col in (line[1:41], line[41:81], line[81:121]):
            m = re.match(r"(.+?)\.{2,}\s*(\S*)", col.strip())
            if m and m.group(1).strip() in SIZE_FREE:
                out[m.group(1).strip()] = m.group(2)
    return out


def test_snopt_through_pyopt_with_his_options(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)  # SNOPT writes SNOPT_print.out / SNOPT_summary.out here
    prob = pyOpt.Optimization("TP37 Constrained Problem", tp37)
    for name in ("x1", "x2", "x3"):
        prob.addVar(name, "c", lower=0.0, upper=42.0, value=10.0)
    prob.addObj("f")
    prob.addCon("g1", "i")
    prob.addCon("g2", "i")
    fstr, xstr, inform = pyOpt.SNOPT(options=HIS_OPTIONS)(prob, sens_type="FD")
    assert inform["value"][0] == 1
    assert float(np.ravel(fstr)[0]) == pytest.approx(-3456.0, rel=1e-6)
    np.testing.assert_allclose(xstr, [24.0, 12.0, 12.0], atol=1e-4)

    summary = (tmp_path / "SNOPT_summary.out").read_text()
    assert "S N O P T  7.5-1.4  (Dec 2015)" in summary
    assert "Keyword not recognized:         IPRINT" in summary
    assert re.search(r"Problem name\s+SNOPT", summary)
    his = options(HIS_SUMMARY.read_text())
    assert len(his) == len(SIZE_FREE) and options(summary) == his
