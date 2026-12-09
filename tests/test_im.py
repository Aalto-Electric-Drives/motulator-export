"""
Test the C port of induction machine current-vector control against motulator.

The 2.2-kW induction machine drive (see im_2kw_cvc.py) is simulated in closed loop
with the control system of motulator and with the C port (in the sensorless and
sensored modes, with the dead time and the threshold voltage of the converter and
their compensation, also with single update, with the gates blocked at the start
and during the operation, and with the direct discrete-time current controller, also
at the bandwidth and the sampling period of plot_2kw_im_cvc_discrete.py of
motulator), and the controller signals are compared at the sampling instants.
The closed-loop test is used, since replaying recorded measurements to a sensorless
flux observer is an open loop, which amplifies rounding differences. PLECS is not
needed.

Run from the repository root (requires gcc):

    pytest tests/test_im.py

"""

# %%
import ctypes
from collections.abc import Sequence
from math import inf, pi
from types import SimpleNamespace
from typing import Any, cast

import motulator.drive.control.im as control
import numpy as np
import pytest
from motulator.common.control._base import ControlSystem, TimeSeries
from motulator.common.utils import complex2abc
from motulator.drive import model, utils
from motulator.drive.utils._parameters import inv_gamma_pars

from tests.c_port import arr, compile_library, d

CAPI = r"""
#include "common.c"
#include "im_current_vector.c"

static IMVectorControlSystem ctrl;

void init(const double *p, const double *c, const double *s)
{
    InductionMachinePars par = {p[0], p[1], p[2], p[3], p[4]};
    IMCurrentVectorControllerCfg cfg = im_current_vector_controller_cfg(c[0], c[1]);
    cfg.alpha_c = c[2];
    cfg.alpha_i = c[3];
    cfg.alpha_o = c[4];
    cfg.w_s_nom = c[5];
    cfg.k_u = c[6];
    cfg.k_fw = c[7];
    cfg.J = c[8];
    cfg.sensorless = (int)c[9];
    cfg.T_s = c[10];
    cfg.discrete = (int)c[11];
    PIController speed_ctrl = speed_controller(s[0], s[1], s[2], s[3]);
    im_vector_control_system_init(&ctrl, par, &cfg, speed_ctrl);
    pwm_set_nonlinearity(&ctrl.pwm, s[4], s[5], s[6], (int)s[7]);
    pwm_set_single_update(&ctrl.pwm, (int)s[8]);
}

void step(const double *i_s_abc, double u_dc, double w_M, double w_M_ref,
          double enabled, double *out)
{
    IMMeasurements meas = {abc2complex(i_s_abc), u_dc, w_M};
    im_vector_control_system_compute_output(&ctrl, &meas, w_M_ref, (int)enabled);
    /* Current reference in estimated rotor flux coordinates and the angle of these
     * coordinates, as in the post-processed results of motulator */
    double complex i_s_ref = cexp(-I * carg(ctrl.fbk.psi_r)) * ctrl.ref.i_s;
    double theta_c = wrap(ctrl.fbk.theta_c + carg(ctrl.fbk.psi_r));
    double o[10] = {ctrl.ref.d_abc[0], ctrl.ref.d_abc[1], ctrl.ref.d_abc[2],
                    ctrl.fbk.w_M,      ctrl.fbk.tau_M,    ctrl.ref.tau_M,
                    cabs(ctrl.fbk.psi_r), theta_c,        creal(i_s_ref),
                    cimag(i_s_ref)};
    for (int k = 0; k < 10; k++) {
        out[k] = o[k];
    }
    im_vector_control_system_update(&ctrl);
}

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
    im_reference_gen_compute_output(&gen, x[10], &fbk, &i_s_ref, &out[2]);
    out[0] = creal(i_s_ref);
    out[1] = cimag(i_s_ref);
}
"""

NAMES = ["d_a", "d_b", "d_c", "w_M", "tau_M", "tau_M_ref", "psi_r", "theta_c"]
NAMES += ["i_sd_ref", "i_sq_ref"]
NOM = utils.NominalValues(U=400, I=5, f=50, P=2.2e3, tau=14.6)
BASE = utils.BaseValues.from_nominal(NOM, n_p=2)
PAR = control.InductionMachineInvGammaPars(
    n_p=2, R_s=3.7, R_R=2.1, L_sgm=0.021, L_M=0.224
)
# Γ-model parameters, which the controllers use, in the order of the C struct
GAMMA_PAR = PAR.gamma_pars()
P = [GAMMA_PAR.n_p, GAMMA_PAR.R_s, cast(float, GAMMA_PAR.R_r), GAMMA_PAR.L_ell]
P += [cast(float, GAMMA_PAR.L_s)]
SPEED_CTRL = {"J": 0.015, "alpha_s": 2 * pi * 4}
T_D = 2e-6  # Dead time (s)
U_TH = 1.0  # Threshold voltage (V)
I_0 = 0.5  # Current scale (A) of sign = tanh(i/i_0) in the dead-time compensation


@pytest.fixture(scope="module")
def dll(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    return compile_library(CAPI, tmp_path_factory.mktemp("im"))


def build_system(
    sensorless: bool,
    t_d: float = 0.0,
    u_th: float = 0.0,
    i_0: float = 0.0,
    single_update: bool = False,
    blocked: bool = False,
    discrete: bool = False,
    fast: bool = False,
) -> tuple[model.Drive, control.VectorControlSystem]:
    """
    Build the drive system of the 2.2-kW example, optionally with the dead time and
    the threshold voltage, with single update, with the gates blocked at the start
    and during the operation (`blocked`), and with the direct discrete-time current
    controller (`discrete`), also with the bandwidth and the sampling period of its
    example (`fast`).

    The compensation uses `sign = tanh(i/i_0)`, or `np.sign` if `i_0` is zero.

    """
    mdl = model.Drive(
        model.InductionMachine(PAR),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(
            u_dc=540,
            modulator=model.ZOH(t_d=t_d, single_update=single_update),
            u_th=u_th,
        ),
        sensors=None if sensorless else model.DriveSensors(w_M=model.Sensor()),
    )
    mdl.mechanics.set_external_load_torque(lambda t: (t > 0.3) * NOM.tau)
    cfg = control.CurrentVectorControllerCfg(
        psi_s_nom=BASE.psi,
        i_s_max=1.5 * BASE.i,
        J=0.015,
        sensorless=sensorless,
        discrete=discrete,
    )
    if fast:  # The bandwidth and the sampling period of the example
        cfg.alpha_c, cfg.T_s = 2 * pi * 700, 200e-6
    sign = np.sign if i_0 == 0 else lambda i: np.tanh(i / i_0)
    d_err = None
    if t_d > 0 or u_th > 0:
        d_err = control.InverterNonlinearity(t_d, u_th, sign)
    ctrl = control.VectorControlSystem(
        control.CurrentVectorController(PAR, cfg),
        control.SpeedController(**SPEED_CTRL),
        control.PWM(d_err=d_err, single_update=single_update),
    )
    ctrl.set_speed_ref(lambda t: (t > 0.1) * 0.5 * BASE.w_M)
    if blocked:
        ctrl.set_enable(lambda t: 0.02 <= t < 0.35 or t >= 0.38)
    return mdl, ctrl


class CControlSystem(control.VectorControlSystem):
    """Control system running the C port, for closed-loop simulations."""

    def __init__(
        self,
        ctrl: control.VectorControlSystem,
        dll: ctypes.CDLL,
        t_d: float,
        u_th: float,
        i_0: float,
    ) -> None:
        super().__init__(ctrl.inner_ctrl, ctrl.speed_ctrl)  # For the measurements
        self.ext_ref = ctrl.ext_ref
        self.set_enable(ctrl._enable)
        cfg = cast(control.CurrentVectorController, ctrl.inner_ctrl).cfg
        self.T_s = cfg.T_s
        self.dll = dll
        # The defaults (None in motulator) are resolved in C from NaN: alpha_i,
        # alpha_o, k_fw, and the speed controller alpha_i
        c = [cfg.psi_s_nom, cfg.i_s_max, cfg.alpha_c, np.nan, np.nan]
        c += [cfg.w_s_nom, cfg.k_u, np.nan, cast(float, cfg.J), cfg.sensorless]
        c += [cfg.T_s, cfg.discrete]
        s = [*SPEED_CTRL.values(), np.nan, inf, t_d, u_th, i_0, ctrl.pwm.feedforward]
        s += [ctrl.pwm.single_update]
        self.dll.init(arr(P), arr(c), arr(s))
        self.out = (ctypes.c_double * len(NAMES))()

    def run_control_loop(self, mdl: model.Drive) -> tuple[float, Sequence[float]]:
        meas = self.get_measurement(mdl)
        w_M_ref = cast(Any, self.ext_ref.w_M)(self.t)
        i_abc = complex2abc(meas.i_c_ab)
        w_M = meas.w_M or 0.0  # Measured only in the sensored mode
        self.dll.step(
            arr(i_abc), d(meas.u_dc), d(w_M), d(w_M_ref), d(self.enabled), self.out
        )
        out = np.array(self.out)
        self.save(self.t, out=SimpleNamespace(**dict(zip(NAMES, out, strict=True))))
        self.t = (self.t + self.T_s) % 1e9
        return self.T_s, list(out[:3])

    def post_process(self) -> TimeSeries:
        return ControlSystem.post_process(self)  # Only the saved C outputs


# Arguments of build_system
CASES: dict[str, dict[str, Any]] = {
    "sensorless": {"sensorless": True},
    "sensored": {"sensorless": False},
    "dead_time": {"sensorless": True, "t_d": T_D},
    "dead_time_tanh": {"sensorless": True, "t_d": T_D, "i_0": I_0},
    "u_th_single": {
        "sensorless": True,
        "t_d": T_D,
        "u_th": U_TH,
        "i_0": I_0,
        "single_update": True,
    },
    "blocked": {"sensorless": True, "blocked": True},
    # Without the dead time: after the currents have decayed through the diodes, the
    # first blanking intervals depend on the sign of a zero current in the converter
    # model, i.e., on the rounding errors
    "sensored_u_th_blocked": {
        "sensorless": False,
        "u_th": U_TH,
        "i_0": I_0,
        "blocked": True,
    },
    "discrete": {"sensorless": True, "discrete": True},
    "discrete_sensored": {"sensorless": False, "discrete": True},
    "discrete_dead_time": {
        "sensorless": True,
        "t_d": T_D,
        "i_0": I_0,
        "discrete": True,
    },
    "discrete_blocked": {"sensorless": True, "blocked": True, "discrete": True},
    "discrete_fast": {"sensorless": True, "discrete": True, "fast": True},
}


@pytest.mark.parametrize("case", CASES)
def test_control_system(dll: ctypes.CDLL, case: str) -> None:
    """Closed-loop simulation of the 2.2-kW drive with motulator and with the C port."""
    args = CASES[case]
    t_d, u_th, i_0 = (args.get(name, 0.0) for name in ("t_d", "u_th", "i_0"))
    mdl, ctrl = build_system(**args)
    res_py = model.Simulation(mdl, ctrl).simulate(t_stop=0.5)
    fbk, ref = res_py.ctrl.fbk, res_py.ctrl.ref
    py = np.column_stack(
        [
            *cast(Any, ref.d_abc).T,
            fbk.w_M,
            fbk.tau_M,
            ref.tau_M,
            np.abs(fbk.psi_r),
            fbk.theta_c,
            ref.i_s.real,
            ref.i_s.imag,
        ]
    )
    mdl, ctrl = build_system(**args)
    res_c = model.Simulation(mdl, CControlSystem(ctrl, dll, t_d, u_th, i_0)).simulate(
        t_stop=0.5
    )
    c = np.column_stack([getattr(res_c.ctrl.out, name) for name in NAMES])
    assert np.allclose(res_py.ctrl.t, res_c.ctrl.t)
    err = np.max(np.abs(c - py), axis=0)
    scale = np.max(np.abs(py), axis=0)
    for name, e, s in zip(NAMES, err, scale, strict=True):
        print(f"  {name}: max error {e:.3g} (max value {s:.3g})")
    assert np.all(err <= 1e-8 * np.maximum(scale, 1.0))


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
    # The flux aligned with the current, the stator flux below L_sgm*i_s, and zero
    for psi_s, psi_r in [(0.5 * e, 0.4 * e), (0.02 * e, 0.01 * e), (0j, 0j)]:
        fbk = control.ObserverOutputs(psi_s=psi_s, i_s=3.0 * e, psi_r=psi_r)
        op_par = inv_gamma_pars(GAMMA_PAR, GAMMA_PAR.cage, abs(psi_s))
        i_s_ref, tau_M_lim = gen.compute_output(tau_M_ref, fbk, op_par)
        x = [psi_s_nom, i_s_max, w_s_nom, k_u, psi_s.real, psi_s.imag]
        x += [fbk.i_s.real, fbk.i_s.imag, psi_r.real, psi_r.imag, tau_M_ref]
        dll.reference_gen(arr(P), arr(x), out)
        assert list(out) == pytest.approx(
            [i_s_ref.real, i_s_ref.imag, tau_M_lim], rel=1e-12, abs=1e-12
        )
