"""
Test the control systems, in which each class of motulator is a block.

The C blocks are S-functions, compiled with gcc against the mock of the Simulink
API and executed as Simulink executes the model (`tests/netlist.py`). Their
parameters are computed from the model initialization (`init_script`) through the
masks, as Simulink and PLECS compute them (`tests/matlab.py`). The control systems
are compared with motulator in closed-loop simulations. The layouts of the subsystems
are checked for crossing wires. MATLAB and PLECS are not needed.

Run from the repository root:

    pytest tests/test_control.py

"""

# %%
import ctypes
import re
from collections.abc import Callable, Iterator
from typing import Any, cast

import motulator.drive.control.im as im_control
import motulator.drive.control.sm as sm_control
import numpy as np
import pytest
from motulator.drive import model
from motulator.drive.control.sm import VectorControlSystem
from motulator.grid import control as grid_control
from motulator.grid import model as grid_model
from motulator.grid.control._gfm_observer import DisturbanceObserver

from motulator_export.plecs import (
    _grid,
    _grid_control,
    _im,
    _im_control,
    _im_fvc_control,
    _im_open_loop_vhz_control,
    _im_vhz_control,
    _sm,
    _sm_control,
    _sm_cvc_control,
    _sm_vhz_control,
)
from motulator_export.plecs._common import ControlBlock
from motulator_export.plecs._control import init_script
from motulator_export.plecs._netlist import PLECS, SIMULINK, Subsystem, layout, problems
from tests.c_port import arr
from tests.matlab import block_params
from tests.netlist import Netlist
from tests.sfunctions import (
    GFL_INPUTS,
    GFM_INPUTS,
    IM_INPUTS,
    SM_INPUTS,
    VHZ_INPUTS,
    check_dc_bus_limit,
    compare,
    compile_sfunction,
    drive_sfun,
    gradnet_inputs,
    grid_sfun,
    start,
)
from tests.systems import (
    BASE,
    IM_FVC_RTOL,
    IM_PAR,
    IM_SPEED,
    SM_CVC_D_MIN,
    SM_KEYS,
    SM_PAR,
    SM_SPEED,
    SM_VHZ_CASES,
    SM_VHZ_IDS,
    VHZ_CASES,
    VHZ_IDS,
    VHZ_RTOL,
    gfl_system,
    gfm_system,
    gradnet_control_system,
    im_fvc_system,
    im_system,
    sm_cvc_system,
    sm_system,
    sm_vhz_system,
    torque_system,
    vhz_system,
)

# Control systems
SYSTEMS: dict[str, ControlBlock] = {
    "fvc": _sm_control.FVC_BLOCK,
    "smcvc": _sm_cvc_control.CVC_BLOCK,
    "cvc": _im_control.CVC_BLOCK,
    "imfvc": _im_fvc_control.FVC_BLOCK,
    "vhz": _im_vhz_control.VHZ_BLOCK,
    "olvhz": _im_open_loop_vhz_control.VHZ_BLOCK,
    "smvhz": _sm_vhz_control.VHZ_BLOCK,
    "gfl": _grid_control.GFL_BLOCK,
    "gfm": _grid_control.GFM_BLOCK,
    "fvc_torque": _sm_control.FVC_TORQUE_BLOCK,
    "smcvc_torque": _sm_cvc_control.CVC_TORQUE_BLOCK,
    "cvc_torque": _im_control.CVC_TORQUE_BLOCK,
    "imfvc_torque": _im_fvc_control.FVC_TORQUE_BLOCK,
}


def subsystems(sub: Subsystem) -> Iterator[Subsystem]:
    """A subsystem and its subsystems."""
    yield sub
    for b in sub.blocks:
        if isinstance(b, Subsystem):
            yield from subsystems(b)


@pytest.mark.parametrize("geo", [PLECS, SIMULINK], ids=["plecs", "simulink"])
@pytest.mark.parametrize(
    "sub",
    [s for block in SYSTEMS.values() for s in subsystems(block.netlist())],
    ids=lambda s: s.name,
)
def test_layout(sub: Subsystem, geo: Any) -> None:
    """The wires should not cross each other or go through blocks."""
    assert problems(layout(sub, geo)) == []


# %%
class Compiled:
    """The compiled control systems, compiled when needed."""

    def __init__(self, tmp_path_factory: pytest.TempPathFactory) -> None:
        self.tmp = tmp_path_factory
        self.cache: dict[str, Netlist] = {}

    def __call__(self, key: str) -> Netlist:
        if key not in self.cache:
            folder = self.tmp.mktemp(key)
            net = Netlist(SYSTEMS[key].netlist(), folder, compile_sfunction)
            self.cache[key] = net
        return self.cache[key]


@pytest.fixture(scope="module")
def compiled(tmp_path_factory: pytest.TempPathFactory) -> Compiled:
    return Compiled(tmp_path_factory)


def check(
    compiled: Compiled,
    key: str,
    values: dict[str, Any],
    run: Callable[[Netlist], Any],
    dc_bus_inputs: list[float] | None = None,
) -> None:
    """
    Start the control system with the parameters of its masks, and compare it with
    motulator by `run`. Then, check the lower limit of the measured DC-bus voltage with
    the constant inputs `dc_bus_inputs`. The parameters are the same with the scoping
    of the masks in PLECS and in Simulink.
    """
    net, block = compiled(key), SYSTEMS[key]
    init = init_script([], values, "")
    params = block_params(net.top, init, block)
    np.testing.assert_equal(block_params(net.top, init, block, plecs=True), params)

    def restart() -> None:
        assert net.start(params, start) is None

    restart()
    run(net)
    if dc_bus_inputs is not None:
        check_dc_bus_limit(net, block, dc_bus_inputs, restart)
    net.sfun_terminate()


# %%
@pytest.mark.parametrize(
    ("sensorless", "t_d", "blocked", "c_q"),
    [
        (True, 0.0, False, 1.0),
        (False, 0.0, False, 1.0),
        (True, 2e-6, False, 1.0),
        (True, 0.0, True, 1.0),
        (True, 0.0, False, 0.95),
    ],
    ids=["sensorless", "sensored", "dead_time", "blocked", "c_q"],
)
def test_flux_vector_control(
    compiled: Compiled, sensorless: bool, t_d: float, blocked: bool, c_q: float
) -> None:
    """Flux-vector control, also with the gates blocked and with the q-axis factor of
    the observer."""
    build, signals = sm_system(sensorless, t_d, blocked, c_q=c_q)
    values = _sm.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, _sm_control.FVC_BLOCK)
        compare(build, model.Simulation, sfun, signals, 0.3)

    check(compiled, "fvc", values, run, SM_INPUTS)


def test_interrupted_flying_start(compiled: Compiled) -> None:
    """A new blocking of the gates right after their release postpones the catch of the
    flying start."""
    build, signals = sm_system(True, 0.0)

    def build_interrupted() -> tuple[Any, Any]:
        mdl, ctrl = build()
        # The gates are released for one sampling period at 0.11 s
        ctrl.set_enable(lambda t: not 0.1 <= t < 0.12 or 0.10995 < t < 0.11005)
        return mdl, ctrl

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, SYSTEMS["fvc"])
        compare(build_interrupted, model.Simulation, sfun, signals, 0.2)

    check(compiled, "fvc", _sm.export_values(build()[1]), run)


def test_gradnet_flux_vector_control(compiled: Compiled) -> None:
    """Flux-vector control with a GradNet flux map."""
    ctrl = gradnet_control_system()
    ctrl.set_speed_ref(lambda t: 50.0 if t > 0.05 else 0.0)
    names = ["d_a", "d_b", "d_c", *SYSTEMS["fvc"].signals]
    compared = ["d_a", "d_b", "d_c", "w_M", "tau_M_ref", "psi_s_ref", "psi_s"]

    def run(net: Netlist) -> None:
        y = (ctypes.c_double * len(names))()
        res, res_py = [], []
        for meas, u in gradnet_inputs(ctrl, 1600):
            fbk = cast(Any, ctrl.get_feedback(meas))
            ref = cast(Any, ctrl.compute_output(fbk))
            ctrl.update(ref, fbk)
            res_py.append([*ref.d_abc, fbk.w_M, ref.tau_M, ref.psi_s, abs(fbk.psi_s)])
            u[1] = ref.w_M  # The speed reference sampled as in motulator
            net.sfun_step(arr(u), y)
            out = dict(zip(names, y, strict=True))
            res.append([out[name] for name in compared])
        err = np.max(np.abs(np.subtract(res, res_py)), axis=0)
        assert np.all(err <= 1e-9 * np.maximum(np.max(np.abs(res_py), axis=0), 1.0))

    check(compiled, "fvc", _sm.export_values(ctrl), run)


@pytest.mark.parametrize(
    ("sensorless", "t_d", "i_0", "u_th", "single_update", "blocked", "discrete"),
    [
        (True, 0.0, 0.0, 0.0, False, False, False),
        (False, 0.0, 0.0, 0.0, False, False, False),
        (True, 2e-6, 0.5, 0.0, False, False, False),
        (True, 2e-6, 0.5, 1.0, True, False, False),
        (True, 0.0, 0.5, 1.0, False, True, False),
        (True, 2e-6, 0.5, 0.0, False, False, True),
        (True, 0.0, 0.5, 1.0, False, True, True),
    ],
    ids=[
        "sensorless",
        "sensored",
        "dead_time_tanh",
        "u_th_single",
        "u_th_blocked",
        "discrete_dead_time",
        "discrete_blocked",
    ],
)
def test_current_vector_control(
    compiled: Compiled,
    sensorless: bool,
    t_d: float,
    i_0: float,
    u_th: float,
    single_update: bool,
    blocked: bool,
    discrete: bool,
) -> None:
    """Current-vector control, also with the threshold voltage, single update, the gates
    blocked, and the direct discrete-time current controller."""
    build, signals = im_system(
        sensorless, t_d, i_0, u_th, single_update, blocked, discrete
    )
    values = _im.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, _im_control.CVC_BLOCK)
        compare(build, model.Simulation, sfun, signals, 0.3)

    check(compiled, "cvc", values, run, IM_INPUTS)


# Cases of flux-vector control of induction machines: the arguments of
# `im_fvc_system` (sensorless, t_d, blocked, d_min, alpha_i)
IM_FVC_CASES = {
    "sensorless": (True, 0.0, False, 0.0, None),
    "sensored": (False, 0.0, False, 0.0, None),
    "no_integral": (True, 0.0, False, 0.0, 0.0),
    "dead_time_min_pulse": (True, 2e-6, False, 0.2, None),
    "blocked": (True, 0.0, True, 0.0, None),
}


@pytest.mark.parametrize("case", IM_FVC_CASES)
def test_im_flux_vector_control(compiled: Compiled, case: str) -> None:
    """Flux-vector control of an induction machine drive, also with the dead time and
    its compensation, the minimum pulses, and the gates blocked."""
    args = IM_FVC_CASES[case]
    build, signals = im_fvc_system(*args)
    values = _im.export_values(build()[1])
    rtol = IM_FVC_RTOL if args[2] else None  # With the gates blocked

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, _im_fvc_control.FVC_BLOCK)
        compare(build, model.Simulation, sfun, signals, 0.3, rtol)

    check(compiled, "imfvc", values, run, IM_INPUTS)


@pytest.mark.parametrize(
    ("open_loop", "t_d", "d_min", "blocked"), VHZ_CASES, ids=VHZ_IDS
)
def test_vhz_control(
    compiled: Compiled, open_loop: bool, t_d: float, d_min: float, blocked: bool
) -> None:
    """Observer-based or open-loop V/Hz control."""
    build, signals = vhz_system(open_loop, t_d, d_min, blocked)
    values = _im.export_values(build()[1])
    key = "olvhz" if open_loop else "vhz"

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, SYSTEMS[key])
        compare(build, model.Simulation, sfun, signals, 1.0, VHZ_RTOL)

    check(compiled, key, values, run, VHZ_INPUTS)


@pytest.mark.parametrize(
    ("sensorless", "t_d", "blocked", "discrete", "d_min"),
    [
        (True, 0.0, False, False, 0.0),
        (False, 0.0, False, False, 0.0),
        (True, 2e-6, False, False, 0.0),
        (True, 0.0, True, False, 0.0),
        (True, 2e-6, False, True, 0.0),
        (True, 0.0, False, True, SM_CVC_D_MIN),
        (True, 0.0, True, True, 0.0),
    ],
    ids=[
        "sensorless",
        "sensored",
        "dead_time",
        "blocked",
        "discrete_dead_time",
        "discrete_min_pulse",
        "discrete_blocked",
    ],
)
def test_sm_current_vector_control(
    compiled: Compiled,
    sensorless: bool,
    t_d: float,
    blocked: bool,
    discrete: bool,
    d_min: float,
) -> None:
    """Current-vector control of a synchronous machine drive, also with the direct
    discrete-time current controller."""
    build, signals = sm_cvc_system(sensorless, t_d, blocked, discrete, d_min)
    values = _sm.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, _sm_cvc_control.CVC_BLOCK)
        compare(build, model.Simulation, sfun, signals, 0.3)

    check(compiled, "smcvc", values, run, SM_INPUTS)


@pytest.mark.parametrize(
    ("key", "sensorless"),
    [
        ("fvc", True),
        ("fvc", False),
        ("smcvc", True),
        ("cvc", True),
        ("cvc", False),
        ("imfvc", True),
    ],
    ids=["fvc", "fvc_sensored", "smcvc", "cvc", "cvc_sensored", "imfvc"],
)
def test_torque_control(compiled: Compiled, key: str, sensorless: bool) -> None:
    """The vector control systems in the torque-control mode (without the speed
    controller), with the external rotor speed."""
    build, signals = torque_system(key, sensorless)
    ctrl = build()[1]
    values = (_sm if key in SM_KEYS else _im).export_values(ctrl)
    block = SYSTEMS[f"{key}_torque"]

    def run(net: Netlist) -> None:
        compare(build, model.Simulation, drive_sfun(net, block), signals, 0.3)

    check(
        compiled,
        f"{key}_torque",
        values,
        run,
        SM_INPUTS if key in SM_KEYS else IM_INPUTS,
    )


@pytest.mark.parametrize(("t_d", "d_min", "blocked"), SM_VHZ_CASES, ids=SM_VHZ_IDS)
def test_sm_vhz_control(
    compiled: Compiled, t_d: float, d_min: float, blocked: bool
) -> None:
    """Observer-based V/Hz control of a synchronous machine drive."""
    build, signals = sm_vhz_system(t_d, d_min, blocked)
    values = _sm.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = drive_sfun(net, _sm_vhz_control.VHZ_BLOCK)
        compare(build, model.Simulation, sfun, signals, 1.0, VHZ_RTOL)

    check(compiled, "smvhz", values, run, VHZ_INPUTS)


@pytest.mark.parametrize("blocked", [False, True], ids=["enabled", "blocked"])
def test_grid_following_control(compiled: Compiled, blocked: bool) -> None:
    """Grid-following control, also with the gates blocked."""
    build, signals = gfl_system(blocked)
    values = _grid.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = grid_sfun(net, _grid_control.GFL_BLOCK)
        compare(build, grid_model.Simulation, sfun, signals, 0.06)

    check(compiled, "gfl", values, run, GFL_INPUTS)


@pytest.mark.parametrize(
    ("sag", "blocked"),
    [(False, False), (True, False), (True, True)],
    ids=["normal", "sag", "sag_blocked"],
)
def test_grid_forming_control(compiled: Compiled, sag: bool, blocked: bool) -> None:
    """Grid-forming control, also with the gates blocked."""
    build, signals = gfm_system(sag, blocked)
    values = _grid.export_values(build()[1])

    def run(net: Netlist) -> None:
        sfun = grid_sfun(net, _grid_control.GFM_BLOCK)
        compare(build, grid_model.Simulation, sfun, signals, 0.25)

    check(compiled, "gfm", values, run, GFM_INPUTS)


def test_parameter_errors(compiled: Compiled) -> None:
    """Missing or invalid parameters should be reported by the blocks."""
    net = compiled("fvc")
    build, _ = sm_system(True, 0.0)
    values = _sm.export_values(build()[1])
    init = init_script([], values, "")
    for name, value, message in [
        ("speed_ctrl.J", "[]", "SpeedController: J must be a scalar."),
        ("pwm.d_min", "[]", "PWM/compute_output: d_min must be a scalar."),
        ("vector_ctrl.observer.k_o", "[1 2 3]", "k_o must be [k0 k1]."),
        ("vector_ctrl.observer.c_q", "1.5", "c_q must be in the range 0 < c_q <= 1."),
        ("vector_ctrl.par.L_d", "[]", "L_d, L_q, and psi_f needed without a flux map."),
    ]:
        init_error = f"{init}{name} = {value};\n"
        err = net.start(block_params(net.top, init_error, _sm_control.FVC_BLOCK), start)
        assert err is not None and err.endswith(message), err
    net.sfun_terminate()


@pytest.mark.parametrize(
    ("changed", "message"),
    [
        ({"psi_f": 0.0}, "psi_s_min must be positive for machines without PMs."),
        (
            {"L_d": SM_PAR["L_q"], "L_q": SM_PAR["L_d"]},
            "No MTPA solution found. Check the alignment of the d axis",
        ),
        ({"L_d": -0.01}, "Characteristic current not found from the flux map."),
    ],
    ids=["psi_s_min", "mtpa", "characteristic_current"],
)
def test_reference_generator_errors(
    compiled: Compiled, changed: dict[str, float], message: str
) -> None:
    """
    The block ReferenceGenerator should report the errors that ReferenceGenerator of
    motulator raises: a machine without PMs needs a positive psi_s_min (the default
    psi_f being zero), the MTPA locus needs a solution (here, the inductances of a PM
    machine swapped), and the MTPV locus needs the characteristic current (here, the
    d-axis inductance is negative).
    """
    net = compiled("fvc")
    build, _ = sm_system(True, 0.0)
    values = _sm.export_values(build()[1])
    pars: dict[str, Any] = {**SM_PAR, **changed}
    vector_ctrl = values["vector_ctrl"]
    with pytest.raises(ValueError, match=re.escape(message)):
        sm_control.ReferenceGenerator(
            model.SynchronousMachinePars(**pars),
            vector_ctrl["reference_gen"]["i_s_max"],
        )
    vector_ctrl["par"] = pars
    vector_ctrl["reference_gen"]["psi_s_min"] = None
    init = init_script([], values, "")
    err = net.start(block_params(net.top, init, _sm_control.FVC_BLOCK), start)
    assert err is not None and message in err, err
    net.sfun_terminate()


def test_current_reference_generator_error(compiled: Compiled) -> None:
    """
    The block CurrentReferenceGenerator should report the error that
    CurrentReferenceGenerator of motulator raises, when the current limit is less than
    the magnetizing current.
    """
    message = "i_s_max is less than the magnetizing current at psi_s_nom"
    net = compiled("cvc")
    build, _ = im_system(True, 0.0, 0.0)
    values = _im.export_values(build()[1])
    reference_gen = values["vector_ctrl"]["reference_gen"]
    reference_gen["i_s_max"] = 1.0
    with pytest.raises(ValueError, match=message):
        im_control.CurrentReferenceGenerator(
            model.InductionMachineInvGammaPars(**IM_PAR),
            reference_gen["psi_s_nom"],
            reference_gen["i_s_max"],
        )
    init = init_script([], values, "")
    err = net.start(block_params(net.top, init, _im_control.CVC_BLOCK), start)
    assert err is not None and message in err, err
    net.sfun_terminate()


@pytest.mark.parametrize("J", [None, 0.015], ids=["without_J", "with_J"])
@pytest.mark.parametrize("sensorless", [True, False], ids=["sensorless", "sensored"])
def test_observer_gains(sensorless: bool, J: float | None) -> None:
    """The masks should give the observer gains of motulator, with the default speed
    estimation poles matched to the sampling period."""
    # Flux-vector control of a synchronous machine
    sm_par = model.SynchronousMachinePars(**SM_PAR)
    obs = sm_control.SpeedFluxObserver(sm_par, sensorless, J=J)
    fvc = sm_control.FluxVectorController(
        sm_par, sm_control.ReferenceGenerator(sm_par, i_s_max=6.5), observer=obs
    )
    ctrl = VectorControlSystem(fvc, sm_control.SpeedController(**SM_SPEED))
    values = _sm.export_values(ctrl)
    params = block_params(
        _sm_control.FVC_BLOCK.netlist(),
        init_script([], values, ""),
        _sm_control.FVC_BLOCK,
    )
    path = "FluxVectorController/SpeedFluxObserver/"
    assert params[path + "FluxObserver"][0] == pytest.approx(
        obs.flux_observer.k_theta, rel=1e-14
    )
    k = params[path + "SpeedObserver"][:2]
    assert k == pytest.approx(
        [obs.speed_observer.k_w, obs.speed_observer.k_tau], rel=1e-14
    )

    # Current-vector control of an induction machine
    im_par = model.InductionMachineInvGammaPars(**IM_PAR)
    gen = im_control.CurrentReferenceGenerator(im_par, psi_s_nom=1.04, i_s_max=10.6)
    obs = im_control.SpeedFluxObserver(im_par, sensorless, J=J)
    cvc = im_control.CurrentVectorController(im_par, gen, observer=obs)
    ctrl = VectorControlSystem(cvc, im_control.SpeedController(**IM_SPEED))
    values = _im.export_values(ctrl)
    params = block_params(
        _im_control.CVC_BLOCK.netlist(),
        init_script([], values, ""),
        _im_control.CVC_BLOCK,
    )
    k = params["CurrentVectorController/SpeedFluxObserver/SpeedObserver"][:2]
    assert k == pytest.approx(
        [obs.speed_observer.k_w, obs.speed_observer.k_tau], rel=1e-14
    )


def test_init_script() -> None:
    """The model initialization should define the parameters as in motulator."""
    build, _ = gfl_system()
    init = init_script([], _grid.export_values(build()[1]), "")
    assert f"inner_ctrl.current_ctrl.L = {0.073 * BASE.L:.15g}" in init
    assert "inner_ctrl.observer.alpha_pll = 2*pi*20;\n" in init
    assert "inner_ctrl.T_s = 0.0001;\n" in init


@pytest.mark.parametrize("k_v", [None, 0.7], ids=["default_k_v", "k_v"])
def test_gfm_arguments(k_v: float | None) -> None:
    """
    The parameters of grid-forming control should be its arguments, also after a
    simulation has changed the state of its observer, and the masks should give the
    gains of motulator.
    """
    gfm = grid_control.ObserverBasedGridFormingController(
        i_max=1.3 * BASE.i,
        L=0.35 * BASE.L,
        R=0.05 * BASE.Z,
        u_nom=BASE.u,
        w_nom=BASE.w,
        k_v=k_v,
        alpha_o=2 * np.pi * 37.5,
    )
    ctrl = grid_control.GridConverterControlSystem(gfm)
    ctrl.set_power_ref(0.5 * BASE.p)
    ctrl.set_ac_voltage_ref(BASE.u)
    mdl = grid_model.GridConverterSystem(
        grid_model.VoltageSourceConverter(u_dc=650),
        grid_model.LFilter(L_f=0.15 * BASE.L, L_g=0.74 * BASE.L),
        grid_model.ThreePhaseSource(w_g=BASE.w, e_g=BASE.u),
    )
    grid_model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.01)
    assert gfm.observer.u_g != BASE.u  # The initial estimate has changed
    params = block_params(
        _grid_control.GFM_BLOCK.netlist(),
        init_script([], _grid.export_values(ctrl), ""),
        _grid_control.GFM_BLOCK,
    )
    path = "ObserverBasedGridFormingController/"
    u_nom, w_nom, L, R, alpha_o, T_s = params[path + "DisturbanceObserver"]
    observer = DisturbanceObserver(u_nom, w_nom, L, R, alpha_o, T_s)
    assert (u_nom, observer.k_o) == (BASE.u, gfm.observer.k_o)
    assert params[path + "compute_output"] == [gfm.k_v, gfm.k_c]
