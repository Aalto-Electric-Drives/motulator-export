"""
Test the parts of synchronous machine control of the C port against motulator.

The C sources in `motulator_export/c` are compiled into a shared library (requires
gcc), and the root finding, the lookup tables of the reference generator, and the
flux-torque controller are compared with motulator. The complete control systems are
compared in test_control.py and test_native.py.

Run from the repository root:

    pytest tests/test_sm.py

"""

# %%
import ctypes
from math import pi
from typing import Any

import numpy as np
import pytest
from motulator.drive import model
from motulator.drive.control.sm import FluxTorqueController, ObserverOutputs, References
from scipy.optimize import brentq

from tests.c_port import arr, compile_library, d
from tests.systems import LUT_CASES, check_reference_luts, reference_gen

CAPI = r"""
#include "common.c"
#include "gradnet.c"
#include "sm_parameters.c"
#include "sm_control_loci.c"
#include "sm_flux_vector.c"

static double test_function(double x, void *data)
{
    double c = *(double *)data;
    return cos(x) - c * x;
}

double test_brentq(double a, double b, double c)
{
    return brentq(test_function, a, b, &c);
}

void test_luts(const double *p, double i_s_max, double *out)
{
    SynchronousMachinePars par = {p[0], p[1], p[2], p[3], p[4]};
    ReferenceLUTs luts;
    compute_reference_luts(&par, i_s_max, &luts);
    const LUT *all[3] = {&luts.psi_s_mtpa, &luts.tau_M_cl, &luts.tau_M_mtpv};
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < NUM_LUT; k++) {
            int j = (k < all[i]->n) ? k : all[i]->n - 1;
            out[2 * NUM_LUT * i + k] = all[i]->x[j];
            out[2 * NUM_LUT * i + NUM_LUT + k] = all[i]->y[j];
        }
    }
}

void test_flux_torque_ctrl(const double *p, const double *x, double *out)
{
    SynchronousMachinePars par = {p[0], p[1], p[2], p[3], p[4]};
    FluxTorqueController ftc;
    flux_torque_ctrl_init(&ftc, par, x[0], x[1], x[2]);
    ObserverOutputs fbk = {0};
    fbk.psi_s = x[3] + I * x[4];
    fbk.i_s = x[5] + I * x[6];
    fbk.w_m = x[7];
    fbk.tau_M = x[8];
    double complex u_s_ref = flux_torque_ctrl_compute_output(&ftc, x[9], x[10], &fbk);
    out[0] = creal(u_s_ref);
    out[1] = cimag(u_s_ref);
}

"""


@pytest.fixture(scope="module")
def dll(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    lib = compile_library(CAPI, tmp_path_factory.mktemp("sm"))
    lib.test_brentq.restype = ctypes.c_double
    lib.test_brentq.argtypes = [ctypes.c_double] * 3
    return lib


# %%
def test_brentq(dll: ctypes.CDLL) -> None:
    """Brent's method should give the same root as SciPy."""
    for c in (0.1, 0.5, 1.0, 3.0):
        root_c = dll.test_brentq(0.0, 2.0, c)
        root_py = brentq(lambda x, c=c: np.cos(x) - c * x, 0.0, 2.0)
        assert root_c == root_py, (c, root_c, root_py)


@pytest.mark.parametrize("case", LUT_CASES)
def test_luts(dll: ctypes.CDLL, case: str) -> None:
    """The lookup tables should match those of the reference generator."""
    par, i_s_max = LUT_CASES[case]
    out = (ctypes.c_double * (6 * 111))()
    dll.test_luts(arr(list(par.values())), d(i_s_max), out)
    rg = reference_gen(model.SynchronousMachinePars(**par), i_s_max)
    check_reference_luts(np.array(out).reshape(6, 111).T, rg, 1e-12)


# PM-assisted synchronous reluctance machine, in which the torque becomes
# uncontrollable at a high flux and a small load angle
PAR_PMSYRM = {"n_p": 2, "R_s": 0.54, "L_d": 0.0062, "L_q": 0.041, "psi_f": 0.098}


def test_flux_torque_ctrl(dll: ctypes.CDLL) -> None:
    """The flux-torque controller should agree with motulator, also if c_tau < 0."""
    par = model.SynchronousMachinePars(**PAR_PMSYRM)
    alpha_tau, alpha_psi, alpha_i = 2 * pi * 200, 2 * pi * 100, 2 * pi * 10
    out = (ctypes.c_double * 2)()
    names = ["u_s_zoh", "w_c", "w_M", "theta_c", "theta_m"]
    unused: dict[str, Any] = dict.fromkeys(names, 0.0)
    err, n_neg = 0.0, 0
    for r in np.linspace(0.2, 1.5, 14):
        for a in np.linspace(-pi, pi, 37):
            psi_s = r * np.exp(1j * a)
            i_s = complex(par.i_s_dq(psi_s))
            ftc = FluxTorqueController(par, alpha_tau, alpha_psi, alpha_i)
            fbk = ObserverOutputs(psi_s=psi_s, i_s=i_s, w_m=300.0, tau_M=2.0, **unused)
            ref = References(tau_M=5.0, psi_s=0.8)
            u_s_ref = ftc.compute_output(ref, fbk)
            c_tau = (ftc._i_a * psi_s.conjugate()).real
            n_neg += c_tau < 0 and psi_s.real > 0
            x = [alpha_tau, alpha_psi, alpha_i, psi_s.real, psi_s.imag]
            x += [i_s.real, i_s.imag, fbk.w_m, fbk.tau_M, 0.8, 5.0]
            dll.test_flux_torque_ctrl(arr(list(PAR_PMSYRM.values())), arr(x), out)
            err = max(err, abs(out[0] + 1j * out[1] - u_s_ref))
    assert n_neg > 0  # The flux reduction is tested
    assert err < 1e-9 * 300.0, err
