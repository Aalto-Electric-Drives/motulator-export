"""
Test the S-function of the synchronous machine with a GradNet current map.

The S-function is compiled with gcc against a mock of the Simulink API
(`tests/simulink_mock`). MATLAB is not needed.

Run from the repository root:

    pytest tests/test_simulink.py

"""

# %%
import ctypes
from math import pi
from pathlib import Path

import motulator.drive.gradnet as gn
import numpy as np
from motulator.common.utils import complex2abc
from motulator.drive import model

from motulator_export.plecs import _sm
from motulator_export.simulink._sfunction import gradnet_machine_sfunction
from tests.c_port import arr
from tests.sfunctions import compile_sfunction, start
from tests.systems import CURRENT_MAP

RTOL = 1e-9  # Rounding errors


def test_gradnet_machine(tmp_path: Path) -> None:
    """The S-function should agree with motulator."""
    gn_machine = compile_sfunction(gradnet_machine_sfunction(), tmp_path)
    current_map = gn.CurrentMapWithHarmonics(gn.load_gradnet(CURRENT_MAP))
    par = model.SpatialSaturatedSynchronousMachinePars(
        n_p=2, R_s=0.63, magnetic_map_fcn=current_map
    )
    machine = model.SynchronousMachine(par)
    g = _sm.export_gradnet(current_map)
    params = [2.0, 0.63, g["k"], *(g[f] for f in _sm.GRADNET_FIELDS)]
    assert start(gn_machine, params) is None
    x = (ctypes.c_double * 2)()
    gn_machine.sfun_states(x, None)
    assert abs(x[0] - par.psi_f) < RTOL * par.psi_f  # Initial state

    rng = np.random.default_rng(1)
    y, dx = (ctypes.c_double * 8)(), (ctypes.c_double * 2)()
    err, scale = np.zeros(3), np.zeros(3)
    for _ in range(200):
        psi = rng.uniform(-0.3, 1.0) + 1j * rng.uniform(-0.8, 0.8)
        theta_M, w_M = rng.uniform(-pi, pi), rng.uniform(-200, 200)
        u_s_ab = complex(rng.uniform(-300, 300), rng.uniform(-300, 300))
        u_a, u_b, u_c = complex2abc(u_s_ab)
        gn_machine.sfun_states(None, arr([psi.real, psi.imag]))
        gn_machine.sfun_step(arr([-(u_a - u_c), -(u_b - u_c), theta_M, w_M]), y)
        gn_machine.sfun_derivatives(dx)
        # motulator
        machine.state.psi_s_dq = psi
        machine.state.theta_m = 2 * theta_M
        machine.inp.u_s_ab, machine.inp.w_M = u_s_ab, w_M
        machine.set_outputs(0.0)
        d_psi = machine.rhs(0.0)[0]
        sl = [np.array(y[2:5]), y[5], dx[0] + 1j * dx[1]]
        py = [complex2abc(machine.out.i_s_ab), machine.out.tau_M, d_psi]
        err = np.maximum(
            err, [np.max(np.abs(a - b)) for a, b in zip(sl, py, strict=True)]
        )
        scale = np.maximum(scale, [np.max(np.abs(b)) for b in py])
    for name, e, s in zip(["i_s_abc", "tau_M", "d_psi_s_dq"], err, scale, strict=True):
        print(f"  {name}: max error {e:.3g} (max value {s:.3g})")
    assert np.all(err <= RTOL * scale)
