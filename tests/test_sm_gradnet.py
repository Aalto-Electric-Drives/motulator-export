"""
Test the GradNet maps of the C port against motulator.

The maps are those of the example
examples/drive/flux_vector/plot_6kw_pmsyrm_gn_fvc_fem_harm.py of motulator: the flux
map of the control system, the lookup tables computed from it, and the current map with
spatial harmonics of the machine model. The C port and motulator evaluate the GradNets
in double precision, so the results agree to the rounding errors.

Run from the repository root (requires gcc):

    pytest tests/test_sm_gradnet.py

"""

# %%
import ctypes
from math import pi
from typing import Any

import motulator.drive.control.sm as control
import motulator.drive.gradnet as gn
import numpy as np
import pytest
from motulator.drive import model as mdl_model
from motulator.drive import utils

from motulator_export.plecs._sm import export_gradnet
from tests.c_port import arr, compile_library, d
from tests.systems import CURRENT_MAP, FLUX_MAP, check_reference_luts, reference_gen

CAPI = r"""
#include "common.c"
#include "gradnet.c"
#include "sm_parameters.c"
#include "sm_machine.c"
#include "sm_control_loci.c"
#include "sm_flux_vector.c"

static GradNet net;
static SynchronousMachinePars par;
static SpatialSaturatedSynchronousMachinePars plant_par;

void set_net(int m, int mu_dim, int n, const double *W, const double *b,
             const double *mu_log, const double *bias, int activation,
             double beta_log, int p, double in_base, double out_base)
{
    net.in_dim = m;
    net.mu_dim = mu_dim;
    net.embed_dim = n;
    for (int j = 0; j < n; j++) {
        for (int k = 0; k < m; k++) {
            net.W[j][k] = W[m * j + k];
        }
        net.b[j] = b[j];
    }
    for (int k = 0; k < m; k++) {
        net.mu_log[k] = (k < mu_dim) ? mu_log[k] : 0.0;
        net.bias[k] = bias[k];
    }
    net.activation = (GradNetActivation)activation;
    net.beta_log = beta_log;
    net.p = p;
    net.in_base = in_base;
    net.out_base = out_base;
}

void set_plant(double n_p, double R_s, int k, double *out)
{
    plant_par = spatial_saturated_synchronous_machine_pars(n_p, R_s, &net, k);
    out[0] = plant_par.psi_f;
}

void eval_plant(double psi_d, double psi_q, double theta_M, double w_M,
                double u_a, double u_b, double *out)
{
    double complex i_s_dq;
    double tau_M;
    double complex psi = psi_d + I * psi_q;
    machine_magnetic_map(&plant_par, psi, plant_par.n_p * theta_M, &i_s_dq, &tau_M);
    double complex d_psi =
        machine_flux_rhs(&plant_par, u_a + I * u_b, psi, theta_M, w_M);
    double o[5] = {creal(i_s_dq), cimag(i_s_dq), tau_M, creal(d_psi), cimag(d_psi)};
    for (int k = 0; k < 5; k++) {
        out[k] = o[k];
    }
}

void set_par(double n_p, double R_s, double *out)
{
    par = saturated_synchronous_machine_pars(n_p, R_s, &net);
    out[0] = par.psi_f;
}

void eval(double i_d, double i_q, double *out)
{
    double complex i_s = i_d + I * i_q;
    double complex psi_s = psi_s_dq(&par, i_s);
    IncrIndMat L = incr_ind_mat(&par, i_s);
    out[0] = creal(psi_s);
    out[1] = cimag(psi_s);
    out[2] = L.L_dd;
    out[3] = L.L_dq;
    out[4] = L.L_qq;
}

void luts(double i_s_max, double *out)
{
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

"""


@pytest.fixture(scope="module")
def dll(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    return compile_library(CAPI, tmp_path_factory.mktemp("sm_gradnet"))


def set_net(dll: ctypes.CDLL, g: dict[str, Any]) -> None:
    """Set the GradNet of the C port."""
    dll.set_net(
        g["in_dim"],
        g["mu_dim"],
        len(g["b"]),
        arr(g["W"]),
        arr(g["b"]),
        arr(g["mu_log"]),
        arr(g["bias"]),
        g["activation"],
        d(g["beta_log"]),
        g["p"],
        d(g["in_base"]),
        d(g["out_base"]),
    )


# %%
# Machine models of the example
nom = utils.NominalValues(U=460, I=8.8, f=60, P=5.6e3, tau=29.7)
base = utils.BaseValues.from_nominal(nom, n_p=2)
RTOL = 1e-9  # Rounding errors, e.g., of the root finding of the loci


def setup(dll: ctypes.CDLL) -> Any:
    """Load the flux map in motulator and in the C port."""
    flux_map = gn.FluxMap(gn.load_gradnet(FLUX_MAP))
    est_par = control.SaturatedSynchronousMachinePars(
        n_p=2, R_s=0.63, psi_s_dq_fcn=flux_map
    )
    set_net(dll, export_gradnet(flux_map))
    out = (ctypes.c_double * 1)()
    dll.set_par(d(2), d(0.63), out)
    print(f"  psi_f: C {out[0]}, Python {est_par.psi_f}")
    return est_par


def test_machine_model(dll: ctypes.CDLL) -> None:
    """Flux linkage and incremental inductances."""
    est_par = setup(dll)
    out = (ctypes.c_double * 5)()
    err_psi, err_L = 0.0, 0.0
    for i_d in np.linspace(-20, 20, 9):
        for i_q in np.linspace(-25, 25, 11):
            dll.eval(d(i_d), d(i_q), out)
            i_s = i_d + 1j * i_q
            psi_py = complex(est_par.psi_s_dq(i_s))
            L_py = est_par.incr_ind_mat(i_s)
            err_psi = max(err_psi, abs(out[0] + 1j * out[1] - psi_py) / abs(psi_py))
            L_c = np.array([[out[2], out[3]], [out[3], out[4]]])
            err_L = max(err_L, np.max(np.abs(L_c - L_py)) / np.max(np.abs(L_py)))
    print(f"  psi_s_dq: max relative error {err_psi:.3g}")
    print(f"  incr_ind_mat: max relative error {err_L:.3g}")
    assert err_psi < RTOL
    assert err_L < RTOL


def test_luts(dll: ctypes.CDLL) -> None:
    """Lookup tables of the reference generator."""
    est_par = setup(dll)
    out = (ctypes.c_double * (6 * 111))()
    dll.luts(d(2 * base.i), out)
    rg = reference_gen(est_par, 2 * base.i)
    check_reference_luts(np.array(out).reshape(6, 111).T, rg, RTOL)


def test_plant(dll: ctypes.CDLL) -> None:
    """Machine model with the GradNet current map with spatial harmonics."""
    current_map = gn.CurrentMapWithHarmonics(gn.load_gradnet(CURRENT_MAP))
    par = mdl_model.SpatialSaturatedSynchronousMachinePars(
        n_p=2, R_s=0.63, magnetic_map_fcn=current_map
    )
    machine = mdl_model.SynchronousMachine(par)
    set_net(dll, export_gradnet(current_map))
    out = (ctypes.c_double * 5)()
    dll.set_plant(d(2), d(0.63), 6, out)
    print(f"  psi_f: C {out[0]:.12f}, Python {par.psi_f:.12f}")
    assert abs(out[0] - par.psi_f) < RTOL * par.psi_f

    rng = np.random.default_rng(1)
    err, scale = np.zeros(3), np.zeros(3)
    for _ in range(200):
        psi = rng.uniform(-0.3, 1.0) + 1j * rng.uniform(-0.8, 0.8)
        theta_M, w_M = rng.uniform(-pi, pi), rng.uniform(-200, 200)
        u_s_ab = complex(rng.uniform(-300, 300), rng.uniform(-300, 300))
        dll.eval_plant(
            d(psi.real),
            d(psi.imag),
            d(theta_M),
            d(w_M),
            d(u_s_ab.real),
            d(u_s_ab.imag),
            out,
        )
        # motulator
        machine.state.psi_s_dq = psi
        machine.state.theta_m = 2 * theta_M
        machine.inp.u_s_ab, machine.inp.w_M = u_s_ab, w_M
        machine.set_outputs(0.0)
        d_psi = machine.rhs(0.0)[0]
        c = [out[0] + 1j * out[1], out[2], out[3] + 1j * out[4]]
        py = [machine.out.i_s_dq, machine.out.tau_M, d_psi]
        err = np.maximum(err, np.abs(np.subtract(c, py)))
        scale = np.maximum(scale, np.abs(py))
    names = ["i_s_dq", "tau_M", "d_psi_s_dq"]
    for name, e, s in zip(names, err, scale, strict=True):
        print(f"  {name}: max error {e:.3g} (max value {s:.3g})")
    assert np.all(err <= RTOL * scale)
