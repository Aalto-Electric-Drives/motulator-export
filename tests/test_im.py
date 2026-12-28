"""
Test the reference generator of induction machine control of the C port against
motulator.

Run from the repository root (requires gcc):

    pytest tests/test_im.py

"""

# %%
import ctypes
from math import pi
from typing import cast

import motulator.drive.control.im as control
import numpy as np
import pytest

from tests.c_port import arr, compile_library

CAPI = r"""
#include "common.c"
#include "im_current_vector.c"

void reference_gen(const double *p, const double *x, double *out)
{
    InductionMachinePars par = {p[0], p[1], p[2], p[3], p[4]};
    IMCurrentReferenceGenerator gen;
    im_reference_gen_init(&gen, par, x[0], x[1], x[2], x[3], NAN);
    IMObserverOutputs fbk = {0};
    fbk.psi_s = x[4] + I * x[5];
    fbk.i_s = x[6] + I * x[7];
    fbk.psi_r = x[8] + I * x[9];
    double complex i_s_ref;
    im_reference_gen_compute_current_ref(&gen, x[10], &fbk, &i_s_ref, &out[2]);
    out[0] = creal(i_s_ref);
    out[1] = cimag(i_s_ref);
}
"""

PAR = control.InductionMachineInvGammaPars(
    n_p=2, R_s=3.7, R_R=2.1, L_sgm=0.021, L_M=0.224
)
# Γ-model parameters, which the controllers use, in the order of the C struct
GAMMA_PAR = PAR.gamma_pars()
P = [GAMMA_PAR.n_p, GAMMA_PAR.R_s, cast(float, GAMMA_PAR.R_r), GAMMA_PAR.L_ell]
P += [cast(float, GAMMA_PAR.L_s)]


@pytest.fixture(scope="module")
def dll(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    return compile_library(CAPI, tmp_path_factory.mktemp("im"))


def test_reference_generator(dll: ctypes.CDLL) -> None:
    """
    The current reference should be that of motulator also if the inverse-Γ rotor
    flux points against the rotor flux estimate, as at the start of the
    magnetization of a machine with deep rotor bars, and at zero rotor flux.
    """
    psi_s_nom, i_s_max, w_s_nom, k_u, tau_M_ref = 0.9, 10.0, 2 * pi * 50, 0.95, 5.0
    gen = control.CurrentReferenceGenerator(
        GAMMA_PAR, psi_s_nom, i_s_max, w_s_nom, k_u, None
    )
    e = np.exp(0.3j)
    out = (ctypes.c_double * 3)()
    names = ["u_s_zoh", "tau_M", "w_c", "w_s", "w_m", "w_M", "theta_c", "R_s"]
    unused = dict.fromkeys(names, 0.0)
    # The flux aligned with the current, the stator flux below L_sgm*i_s, and zero
    for psi_s, psi_r in [(0.5 * e, 0.4 * e), (0.02 * e, 0.01 * e), (0j, 0j)]:
        fbk = control.ObserverOutputs(psi_s=psi_s, i_s=3.0 * e, psi_r=psi_r, **unused)
        ref = gen.compute_current_ref(tau_M_ref, fbk)
        x = [psi_s_nom, i_s_max, w_s_nom, k_u, psi_s.real, psi_s.imag]
        x += [fbk.i_s.real, fbk.i_s.imag, psi_r.real, psi_r.imag, tau_M_ref]
        dll.reference_gen(arr(P), arr(x), out)
        assert list(out) == pytest.approx(
            [ref.i_s.real, ref.i_s.imag, ref.tau_M], rel=1e-12, abs=1e-12
        )
