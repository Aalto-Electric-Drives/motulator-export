"""
Test the checks of the inputs of the exports: the step signals, the references, and
the supported systems, and the build scripts of the Simulink models of the examples.
PLECS and MATLAB are not needed.

Run from the repository root:

    pytest tests/test_export.py

"""

# %%
import os
import re
from dataclasses import replace
from math import inf, pi
from operator import attrgetter
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

import motulator.drive.control.im as im_control
import motulator.drive.control.sm as sm_control
import motulator.drive.gradnet as gn
import motulator.grid.control as grid_control
import motulator.grid.model as grid_model
import numpy as np
import pytest
from motulator.common.control import PWM
from motulator.common.model import (
    CompositeModel,
    DiodeBridge,
    Sensor,
    Subsystem,
    ThreePhaseSource,
)
from motulator.common.utils import complex2abc
from motulator.drive import model

from motulator_export import StepSignal, native, plecs, simulink
from motulator_export._common import add_space_vectors, sampled_step
from motulator_export.plecs._common import LIBRARY
from motulator_export.plecs._drive import _add_mechanics
from motulator_export.plecs._schematic import _Schematic
from motulator_export.simulink._export import model_path
from motulator_export.simulink._render import CODES
from motulator_export.simulink._script import _value
from tests.systems import (
    BASE,
    CURRENT_MAP,
    EXAMPLE_SYSTEMS,
    EXAMPLES,
    IM_BASE,
    SM_PAR,
    example_system,
    gamma_pars,
    im_system,
    sm_system,
    torque_system,
    vhz_system,
)

TOOLS = [(plecs, "model.plecs"), (simulink, "model.slx")]
T_STOP = 0.3


@pytest.mark.parametrize(
    ("time", "after"),
    [
        ([0.1, 0.2], [1.0]),
        (0.1, [1.0, 2.0]),
        ([0.2, 0.1], [1.0, 2.0]),
        ([], []),
        (inf, 1.0),
        (0.1, np.nan),
    ],
    ids=["missing_level", "extra_level", "decreasing", "empty", "inf_time", "nan"],
)
def test_step_signal_errors(time: object, after: object) -> None:
    """The step times and the levels should match, the times increasing, and all
    finite."""
    with pytest.raises(ValueError, match="step"):
        StepSignal(time, after)  # type: ignore[arg-type]


def test_step_signal() -> None:
    """Several steps sum their increments."""
    sig = StepSignal([0.1, 0.2], [1.0, 3.0], before=-1.0)
    assert [sig(t) for t in (0.0, 0.15, 0.3)] == [-1.0, 1.0, 3.0]


@pytest.mark.parametrize("T_s", [0.0, -1e-4, inf])
def test_sampled_step_errors(T_s: float) -> None:
    """The sampling period should be positive and finite."""
    with pytest.raises(ValueError, match="T_s"):
        sampled_step(StepSignal(0.1, 1.0), T_s)


@pytest.mark.parametrize("time", [inf, np.nan, 1e9])
def test_sampled_step_time_errors(time: float) -> None:
    """The step time should be finite, and not too far away."""
    with pytest.raises(ValueError, match="step times"):
        sampled_step(StepSignal(time, 1.0), 1e-4)


def test_space_vectors() -> None:
    """The results of simulate should have the space vectors of the phase signals."""
    i_c_ab = np.array([3 + 4j, -1j])
    phases = dict(zip(["i_c_a", "i_c_b", "i_c_c"], complex2abc(i_c_ab), strict=True))
    signals = add_space_vectors({"t": np.zeros(2), **phases})
    assert np.allclose(signals["i_c_ab"], i_c_ab)
    assert "i_s_ab" not in signals
    assert "i_g_ab" not in signals


def test_simulink_model_path() -> None:
    """simulink.simulate should take the path of the model or of its build script."""
    assert model_path("models/build_ipmsm.m") == Path("models/ipmsm.slx")
    assert model_path("models/ipmsm.slx") == Path("models/ipmsm.slx")


def _grid_model(lcl: bool) -> grid_model.GridConverterSystem:
    """Grid converter system with an LCL or an L filter."""
    if lcl:
        ac_filter = grid_model.LCLFilter(
            L_fc=0.073 * BASE.L, L_fg=0.073 * BASE.L, C_f=0.043 * BASE.C
        )
    else:
        ac_filter = grid_model.LFilter(L_f=0.15 * BASE.L)
    return grid_model.GridConverterSystem(
        grid_model.VoltageSourceConverter(
            u_dc=650, modulator=grid_model.CarrierComparison()
        ),
        ac_filter,
        grid_model.ThreePhaseSource(w_g=BASE.w, e_g=BASE.u),
    )


def _grid_ctrl(gfl: bool, refs: bool = True) -> grid_control.GridConverterControlSystem:
    """
    Grid-following or grid-forming control system, with the active power reference
    and, if `refs`, the reactive power reference or the AC voltage reference.
    """
    if gfl:
        ctrl = grid_control.GridConverterControlSystem(
            grid_control.CurrentVectorController(
                grid_control.CurrentReferenceGenerator(i_max=1.5 * BASE.i),
                grid_control.CurrentController(L=0.073 * BASE.L),
                T_s=100e-6,
            )
        )
        if refs:
            ctrl.set_reactive_power_ref(StepSignal(0.04, 4e3))
    else:
        ctrl = grid_control.GridConverterControlSystem(
            grid_control.ObserverBasedGridFormingController(
                i_max=1.3 * BASE.i,
                L=0.35 * BASE.L,
                R=0.05 * BASE.Z,
                u_nom=BASE.u,
                w_nom=BASE.w,
                R_a=0.2 * BASE.Z,
            )
        )
        if refs:
            ctrl.set_ac_voltage_ref(BASE.u)
    ctrl.set_power_ref(StepSignal(0.02, 5e3))
    return ctrl


def _grid(gfl: bool) -> tuple[Any, Any]:
    """Grid converter system and its control system with their usual filter."""
    return _grid_model(lcl=gfl), _grid_ctrl(gfl)


@pytest.mark.parametrize("gfl", [True, False], ids=["gfl_l_filter", "gfm_lcl_filter"])
def test_unsupported_grid_filter(tmp_path: Path, gfl: bool) -> None:
    """Grid-following control needs the LCL filter (the PCC voltage measured after
    it), and grid-forming control the L filter."""
    mdl, ctrl = _grid_model(lcl=not gfl), _grid_ctrl(gfl)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="LCLFilter"):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("gfl", [True, False], ids=["gfl", "gfm"])
def test_missing_reference(tmp_path: Path, gfl: bool) -> None:
    """Grid-following control needs the reactive power reference, and grid-forming
    control the AC voltage reference, which are checked before anything is written,
    so an existing model is kept."""
    mdl, ctrl = _grid_model(lcl=gfl), _grid_ctrl(gfl, refs=False)
    match = "reactive power reference" if gfl else "AC voltage reference"
    for tool, path in TOOLS:
        with pytest.raises(ValueError, match=match):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


def _drive(sm: bool, dc_bus: bool = False) -> tuple[Any, Any]:
    """
    Drive with carrier comparison and its control system, with the speed reference
    and the load torque. The DC bus is stiff, or a capacitor feeding the converter if
    `dc_bus` is True.
    """
    if sm:
        mdl, ctrl = sm_system(True, 0.0)[0]()
    else:
        mdl, ctrl = im_system(True, 0.0, 0.0)[0]()
    converter = mdl.converter
    converter.modulator = model.CarrierComparison()
    bus = None
    if dc_bus:
        converter = model.VoltageSourceConverter(modulator=model.CarrierComparison())
        bus = model.DCBus(C_dc=235e-6, u_dc=540)
    drive = model.Drive(mdl.machine, mdl.mechanics, converter, dc_bus=bus)
    ctrl.set_speed_ref(StepSignal(0.1, 50.0))
    drive.mechanics.set_external_load_torque(StepSignal(0.2, 5.0))
    return drive, ctrl


@pytest.mark.parametrize("sm", [True, False], ids=["sm", "im"])
def test_mechanical_sensor(tmp_path: Path, sm: bool) -> None:
    """The measured rotor angle (synchronous machine) or speed (induction machine) is
    connected to the control system only from a sensor of the system model, which
    sensored control needs."""
    mdl, ctrl = _drive(sm)
    name = "theta_M" if sm else "w_M"
    probe = rf'Type\s+PlecsProbe\s+Name\s+"{name}"'  # The source of the measurement
    path = tmp_path / "model.plecs"
    plecs.write_model(path, mdl, ctrl, T_STOP)
    assert not re.search(probe, path.read_text(encoding="utf-8"))
    script = simulink.write_model(tmp_path / "model.slx", mdl, ctrl, T_STOP)
    assert "DriveSensors" not in script.read_text(encoding="utf-8")
    sensors = model.DriveSensors(**{name: model.Sensor()})
    sensored = model.Drive(mdl.machine, mdl.mechanics, mdl.converter, sensors=sensors)
    plecs.write_model(path, sensored, ctrl, T_STOP)
    assert re.search(probe, path.read_text(encoding="utf-8"))
    script = simulink.write_model(tmp_path / "model.slx", sensored, ctrl, T_STOP)
    assert f"sensors = DriveSensors({name}=Sensor());" in script.read_text("utf-8")
    # Sensored control without the sensor
    if sm:
        sensored_ctrl = sm_system(False, 0.0)[0]()[1]
    else:
        sensored_ctrl = im_system(False, 0.0, 0.0)[0]()[1]
    sensored_ctrl.set_speed_ref(StepSignal(0.1, 50.0))
    for tool, file in TOOLS:
        with pytest.raises(ValueError, match="sensor"):
            tool.write_model(tmp_path / file, mdl, sensored_ctrl, T_STOP)


@pytest.mark.parametrize("system", ["sm", "im", "grid"])
def test_references(tmp_path: Path, system: str) -> None:
    """
    The references and the load torque are read from the control system and the
    mechanics: constants (Constant blocks) or step signals (Step blocks, the
    references of the control system switching at the same sampling instants as in
    motulator). A function of time is not supported, and nothing is written.
    """
    if system == "grid":
        mdl, ctrl = _grid(gfl=False)
        ctrl.set_power_ref(2e3)  # Constant
        ctrl.set_ac_voltage_ref(StepSignal(0.03, 0.9 * BASE.u, before=BASE.u))
        set_bad = ctrl.set_power_ref
    else:
        mdl, ctrl = _drive(sm=system == "sm")
        ctrl.set_speed_ref(50.0)  # Constants
        mdl.mechanics.set_external_load_torque(3.0)
        set_bad = mdl.mechanics.set_external_load_torque
    plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, 0.1)
    simulink.write_model(tmp_path / "model.slx", mdl, ctrl, 0.1)
    text = (tmp_path / "model.plecs").read_text(encoding="utf-8")
    script = (tmp_path / "build_model.m").read_text(encoding="utf-8")
    constant = r'Type\s+Constant\s+Name\s+"%s"[^}]*Value\s+"%s"'
    if system == "grid":
        # The step of the AC voltage reference switches at the sample 240 (0.03 s)
        # of T_s = 125 us, i.e., halfway between the samples 239 and 240
        step = r'Type\s+Step\s+Name\s+"v_c_ref"[^}]*"Time"\s+Value\s+"0\.0299375'
        assert re.search(step, text)
        assert re.search(constant % ("p_g_ref", r"2000\.0"), text)
        # The Simulink model samples the step as the motulator objects of the script
        assert "ctrl.set_ac_voltage_ref(StepSignal(time=0.03, after=" in script
        assert "ctrl.set_power_ref(2000);" in script
    else:
        assert re.search(constant % ("w_M_ref", r"50\.0"), text)
        assert re.search(constant % ("tau_L", r"3\.0"), text)
        assert "ctrl.set_speed_ref(50);" in script
        assert "mdl.mechanics.set_external_load_torque(3);" in script
    files = set(tmp_path.iterdir())
    for bad, error in [(lambda t: 1.0, NotImplementedError), (inf, ValueError)]:
        set_bad(bad)
        for tool, path in TOOLS:
            with pytest.raises(
                error, match="StepSignal" if bad is not inf else "finite"
            ):
                tool.write_model(tmp_path / f"other_{path}", mdl, ctrl, 0.1)
    assert set(tmp_path.iterdir()) == files  # Nothing is written


def test_sampled_references(tmp_path: Path) -> None:
    """
    The step signals of the control system (the speed reference) switch at the same
    sampling instant as in motulator (halfway between the samples), while the load
    torque of the mechanics acts in continuous time at its step time. The script of
    the Simulink model has the step signals of motulator, which the model samples
    (StepSignal.sampled of the MATLAB classes).
    """
    mdl, ctrl = _drive(sm=True)  # Steps at 0.1 s and 0.2 s, T_s = 125 us
    plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, T_STOP)
    simulink.write_model(tmp_path / "model.slx", mdl, ctrl, T_STOP)
    text = (tmp_path / "model.plecs").read_text(encoding="utf-8")
    script = (tmp_path / "build_model.m").read_text(encoding="utf-8")
    step = r'Type\s+Step\s+Name\s+"%s"[^}]*"Time"\s+Value\s+"%s"'
    assert re.search(step % ("w_M_ref", r"0\.0999375"), text)
    assert re.search(step % ("tau_L", r"0\.2"), text)
    assert "ctrl.set_speed_ref(StepSignal(time=0.1, after=50));" in script
    assert (
        "mdl.mechanics.set_external_load_torque(StepSignal(time=0.2, after=5));"
        in script
    )


def test_unsupported_system(tmp_path: Path) -> None:
    """Only the drives and the grid converter systems with their control systems are
    supported, and the code of the Simulink blocks is "c" or "matlab". Nothing is
    written otherwise."""
    mdl, ctrl = _drive(sm=True)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="GridConverterSystem"):
            tool.write_model(tmp_path / path, mdl.mechanics, ctrl, 0.1)
        with pytest.raises(NotImplementedError, match="VectorControlSystem"):
            tool.write_model(tmp_path / path, mdl, _grid_ctrl(gfl=True), 0.1)
    with pytest.raises(ValueError, match="code"):
        simulink.write_model(tmp_path / "model.slx", mdl, ctrl, 0.1, code="python")
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("several", [False, True], ids=["one_step", "two_steps"])
def test_load_torque_steps(several: bool) -> None:
    """In PLECS, several steps of the load torque should be summed by a Gain block in
    front of the load, as the steps of the references."""
    sch = _Schematic()
    tau_L = StepSignal([0.1, 0.2], [3.0, 7.0]) if several else StepSignal(0.1, 3.0)
    _add_mechanics(sch, tau_L, inertia=True)
    load = [(("Load", 2), [])]
    if several:
        assert sch.connections[(("tau_L", 1), "Signal")] == [(("tau_L sum", 1), [])]
        assert sch.connections[(("tau_L sum", 2), "Signal")] == load
        gain = next(item for item in sch.items if '"tau_L sum"' in item)
        assert re.search(r'Variable\s+"K"\s+Value\s+"\[1\.0 1\.0\]"', gain), gain
    else:
        assert sch.connections[(("tau_L", 1), "Signal")] == load


def test_initial_mechanics(tmp_path: Path) -> None:
    """The initial speed and angle of the mechanics should be exported."""
    mdl, ctrl = _drive(sm=True)
    mdl.mechanics.state.w_M = 50.0 + 0j
    mdl.mechanics.state.theta_M = 0.25 + 0j
    # The rotor angle of the machine model corresponds to that of the mechanics,
    # modulo 2*pi
    mdl.machine.state.theta_m = 0.25 * mdl.machine.par.n_p - 2 * pi
    plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    simulink.write_model(tmp_path / "drive.slx", mdl, ctrl, T_STOP)
    model_plecs = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    assert "mechanics.w_M0 = 50;" in model_plecs
    assert "mechanics.theta_M0 = 0.25;" in model_plecs
    assert '"mechanics.w_M0"' in model_plecs  # The initial speed of the machine
    script = (tmp_path / "build_drive.m").read_text(encoding="utf-8")
    assert "mechanics.state.w_M = 50;" in script
    assert "mechanics.state.theta_M = 0.25;" in script


@pytest.mark.parametrize("sm", [True, False], ids=["sm", "im"])
def test_torque_control(tmp_path: Path, sm: bool) -> None:
    """
    In the torque-control mode (without the speed controller), the control system is the
    block of the torque-control mode, whose torque reference is sampled as the speed
    reference, also with the initial speed estimate of the observer
    (`vector_ctrl.observer.w_M`). The external rotor speed (ExternalRotorSpeed, whose
    initial angle is exported) is the input of a speed source in PLECS. A function of
    time is not supported, and nothing is written.
    """
    mdl, ctrl = torque_system("fvc" if sm else "cvc", True)[0]()
    mdl.converter.modulator = model.CarrierComparison()
    mdl = model.Drive(mdl.machine, mdl.mechanics, mdl.converter)
    ctrl.set_torque_ref(StepSignal(0.1, 5.0))  # T_s = 125 us
    mech = mdl.mechanics
    assert isinstance(mech, model.ExternalRotorSpeed)
    mech.w_M = StepSignal(0.05, 50.0)
    cast(Any, ctrl.inner_ctrl).observer.w_M = 25.0  # Initial speed estimate
    mech.state.theta_M = 0.25
    if sm:  # The rotor angle of the machine model, that of the mechanics
        cast(Any, mdl.machine.state).theta_m = 0.25 * mdl.machine.par.n_p
    plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, T_STOP)
    simulink.write_model(tmp_path / "model.slx", mdl, ctrl, T_STOP)
    text = (tmp_path / "model.plecs").read_text(encoding="utf-8")
    name = "Flux-vector control (torque)" if sm else "Current-vector control (torque)"
    assert f'Name          "{name}"' in text
    assert "speed_ctrl" not in text
    step = r'Type\s+Step\s+Name\s+"%s"[^}]*"Time"\s+Value\s+"%s"'
    assert re.search(step % ("tau_M_ref", r"0\.0999375"), text)
    assert re.search(step % ("w_M ext", r"0\.05"), text)
    assert re.search(r'Type\s+ControlledRotationalSpeed\s+Name\s+"Load"', text)
    assert "mechanics.theta_M0 = 0.25;" in text
    assert "vector_ctrl.observer.w_M = 25;" in text
    script = (tmp_path / "build_model.m").read_text(encoding="utf-8")
    assert "speed_ctrl" not in script
    assert "ctrl = VectorControlSystem(vector_ctrl);" in script
    assert "ctrl.set_torque_ref(StepSignal(time=0.1, after=5));" in script
    assert "mechanics = ExternalRotorSpeed(StepSignal(time=0.05, after=50));" in script
    assert "vector_ctrl.observer.w_M = 25;" in script
    assert "mechanics.state.theta_M = 0.25;" in script
    files = set(tmp_path.iterdir())
    mech.w_M = lambda t: 50.0
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="StepSignal"):
            tool.write_model(tmp_path / f"other_{path}", mdl, ctrl, T_STOP)
    assert set(tmp_path.iterdir()) == files  # Nothing is written


def test_modified_speed_controller(tmp_path: Path) -> None:
    """The gains of the speed controller should be those of its arguments, which the
    exported controller has. Modified gains are rejected before anything is written."""
    mdl, ctrl = _drive(sm=True)
    ctrl.speed_ctrl.k_p *= 2
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="gains"):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("alpha_i", [None, 10.0], ids=["default", "given"])
def test_speed_controller(tmp_path: Path, alpha_i: float | None) -> None:
    """The arguments of the speed controller should be exported from the controller,
    the default integral action bandwidth as [] (None), so that the exported
    controller computes the same gains as motulator."""
    mdl, ctrl = _drive(sm=True)
    ctrl.speed_ctrl = sm_control.SpeedController(
        J=0.02, alpha_s=30.0, alpha_i=alpha_i, tau_M_max=12.0
    )
    plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    simulink.write_model(tmp_path / "drive.slx", mdl, ctrl, T_STOP)
    text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    for line in (
        "speed_ctrl.J = 0.02;",
        "speed_ctrl.alpha_s = 30;",
        "speed_ctrl.alpha_i = [];" if alpha_i is None else "speed_ctrl.alpha_i = 10;",
        "speed_ctrl.tau_M_max = 12;",
    ):
        assert line in text, line
    script = (tmp_path / "build_drive.m").read_text(encoding="utf-8")
    alpha = "" if alpha_i is None else ", alpha_i=10"
    call = f"speed_ctrl = SpeedController(J=0.02, alpha_s=30{alpha}, tau_M_max=12);"
    assert call in script


@pytest.mark.parametrize(
    "case", ["sm_flux", "sm_angle", "im_flux", "grid_current", "grid_angle"]
)
def test_unsupported_initial_states(tmp_path: Path, case: str) -> None:
    """The states other than those of the mechanics and the capacitor voltage of the
    LCL filter should be at their initial values, since they are not exported."""
    if case.startswith(("sm", "im")):
        mdl, ctrl = _drive(sm=case.startswith("sm"))
        if case == "sm_flux":
            mdl.machine.state.psi_s_dq = 0.4 + 0.1j
        elif case == "sm_angle":  # Not n_p times the angle of the mechanics
            mdl.mechanics.state.theta_M = 0.5 * pi
        else:
            mdl.machine.state.psi_r_dq = 0.1 + 0j
        match = {"sm_flux": "psi_s_dq", "sm_angle": "theta_m"}.get(case, "psi_r_dq")
    else:
        mdl, ctrl = _grid(gfl=True)
        if case == "grid_current":
            mdl.ac_filter.state.i_g_ab = 1 + 0j
        else:
            mdl.ac_source.state.theta_g = 0.5 * pi + 0j
        match = "i_g_ab" if case == "grid_current" else "theta_g"
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match=match):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


def test_gamma_pars(tmp_path: Path) -> None:
    """The induction machine model with the Γ-model parameters (`InductionMachinePars`)
    should be exported to PLECS with the equivalent inverse-Γ parameters and to
    Simulink with its own parameters, also with the rotor resistance given as a cage
    impedance without inductances."""
    mdl, ctrl = _drive(sm=False)
    inv = cast(model.InductionMachineInvGammaPars, mdl.machine.par)
    scripts = []
    for cage in (False, True):
        machine = model.InductionMachine(gamma_pars(inv, cage))
        drive = model.Drive(machine, mdl.mechanics, mdl.converter)
        plecs.write_model(tmp_path / "drive.plecs", drive, ctrl, T_STOP)
        text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
        for name in ("R_R", "L_sgm", "L_M"):
            value = re.search(rf"machine\.{name} = ([^;]+);", text)
            assert value is not None
            assert np.isclose(float(value[1]), getattr(inv, name), rtol=1e-12)
        script = simulink.write_model(tmp_path / "drive.slx", drive, ctrl, T_STOP)
        scripts.append(script.read_text(encoding="utf-8"))
    assert "par = InductionMachinePars(n_p=2, R_s=3.7, R_r=" in scripts[0]
    assert scripts[1] == scripts[0]


@pytest.mark.parametrize("case", ["L_s", "cage", "map"])
def test_unsupported_induction_machine(tmp_path: Path, case: str) -> None:
    """Only the induction machine models with constant parameters and a resistive cage
    are supported in the exports and the native simulation, not a stator inductance
    depending on the flux linkage, a cage impedance with inductances, or a general
    magnetic map."""
    mdl, ctrl = _drive(sm=False)
    par: Any = gamma_pars(cast(model.InductionMachineInvGammaPars, mdl.machine.par))
    match = "constant parameters"
    if case == "L_s":
        L_s = par.L_s
        par.L_s = lambda psi_s: L_s
    elif case == "cage":
        # The cage of the deep-bar machine of plot_6kw_im_deep_bars_dol.py of motulator
        par.R_r = model.CageImpedance(R=[0.64, 2.1], L=[3.6e-3])
        match = "resistive cage"
    else:
        linear = par

        def current_map(psi_s: Any, psi_r: Any) -> Any:
            # The linear magnetic model does not depend on the rotor angle
            return linear.magnetic_map(psi_s, psi_r, 1.0)[:2]

        par = model.SaturatedInductionMachinePars(
            n_p=linear.n_p, R_s=linear.R_s, R_r=linear.R_r, current_map_fcn=current_map
        )
    drive = model.Drive(model.InductionMachine(par), mdl.mechanics, mdl.converter)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match=match):
            tool.write_model(tmp_path / path, drive, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written
    with pytest.raises(NotImplementedError, match=match):
        native.Simulation(drive, ctrl)


@pytest.mark.parametrize("case", ["L_s", "cage"])
def test_unsupported_control_parameters(tmp_path: Path, case: str) -> None:
    """The induction machine controllers are supported only with constant Γ-model
    parameters (`gamma_pars`), not with a stator inductance depending on the flux
    linkage or with the rotor resistance given as a cage impedance."""
    mdl, ctrl = _drive(sm=False)
    par: Any = gamma_pars(cast(model.InductionMachineInvGammaPars, mdl.machine.par))
    if case == "L_s":
        L_s = par.L_s
        par.L_s = lambda psi_s: L_s
        match = "stator inductance"
    else:
        par.R_r = model.CageImpedance([par.R_r])
        match = "rotor resistance"
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.04, 10.6)
    ctrl.inner_ctrl = im_control.CurrentVectorController(par, reference_gen)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match=match):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written
    with pytest.raises(NotImplementedError, match=match):
        native.Simulation(mdl, ctrl)


@pytest.mark.parametrize("cvc", [False, True], ids=["fvc", "cvc"])
@pytest.mark.parametrize("sm", [True, False], ids=["sm", "im"])
def test_observer(tmp_path: Path, sm: bool, cvc: bool) -> None:
    """The arguments of the observer are exported. An observer with other machine
    parameters than the controller or with unsupported gains is not supported."""
    mdl, ctrl = _drive(sm=sm)
    control: Any = sm_control if sm else im_control
    par = mdl.machine.par
    if sm:
        reference_gen = control.ReferenceGenerator(par, 6.5)
    elif cvc:
        reference_gen = control.CurrentReferenceGenerator(par, 1.04, 10.6)
    else:
        reference_gen = control.FluxReferenceGenerator(par, 1.04, 10.6)
    vector_ctrl = (
        control.CurrentVectorController if cvc else control.FluxVectorController
    )

    gain: Any = {"k_f": lambda w_m: 1.0} if sm else {"k_o": lambda w_m, alpha: 1.0}
    for observer in (
        control.SpeedFluxObserver(replace(par, R_s=0.9 * par.R_s)),
        control.SpeedFluxObserver(par, **gain),
    ):
        ctrl.inner_ctrl = vector_ctrl(par, reference_gen, observer=observer)
        _check_unsupported(tmp_path, mdl, ctrl)

    settings: dict[str, Any] = {"alpha_o": 300.0, "J": 0.015}
    if sm:
        settings |= {"k_o": lambda w_m: 100.0, "c_q": 0.95}
    observer = control.SpeedFluxObserver(par, **settings)
    ctrl.inner_ctrl = vector_ctrl(par, reference_gen, observer=observer)
    lines = ["alpha_o = 300;", "J = 0.015;"]
    lines += ["k_o = [100.0 0.0];", "c_q = 0.95;"] if sm else []
    lines = [f"vector_ctrl.observer.{line}" for line in lines]
    args = ["alpha_o=300", "J=0.015", *(["k_o=[100 0]", "c_q=0.95"] if sm else [])]
    path = plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, T_STOP)
    text = path.read_text(encoding="utf-8")
    assert all(line in text for line in lines)
    path = simulink.write_model(tmp_path / "model.slx", mdl, ctrl, T_STOP)
    text = path.read_text(encoding="utf-8")
    assert all(arg in text for arg in args)


def test_open_loop_vhz_curve(tmp_path: Path) -> None:
    """
    Open-loop V/Hz control is exported with any speed reference, also zero, and only
    with an affine V/Hz curve, not, e.g., with the linear curve limited to the base
    voltage.
    """
    mdl, ctrl = vhz_system(True, 0.0, 0.0)[0]()
    mdl.converter.modulator = model.CarrierComparison()
    mdl.mechanics.set_external_load_torque(0.0)
    ctrl.set_speed_ref(0.0)
    for tool, path in TOOLS:
        tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    native.Simulation(mdl, ctrl)

    def u_s_ref(w_s: float) -> complex:
        return 1j * float(np.clip(w_s * IM_BASE.psi, -IM_BASE.u, IM_BASE.u))

    ctrl.inner_ctrl = im_control.OpenLoopVHzController(2, u_s_ref)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="affine"):
            tool.write_model(tmp_path / f"limited_{path}", mdl, ctrl, T_STOP)
    with pytest.raises(NotImplementedError, match="affine"):
        native.Simulation(mdl, ctrl)
    assert not list(tmp_path.glob("limited_*"))  # Nothing is written


def _check_unsupported(tmp_path: Path, mdl: Any, ctrl: Any) -> None:
    """Check that the system is rejected by the exports and the native simulation."""
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    with pytest.raises(NotImplementedError):
        native.Simulation(mdl, ctrl)
    assert not list(tmp_path.iterdir())  # Nothing is written


DRIVE_PARTS = [
    *("mdl.machine", "mdl.machine.par", "mdl.mechanics", "mdl.sensors.i_c"),
    *("ctrl.speed_ctrl", "ctrl.inner_ctrl.par", "ctrl.inner_ctrl.reference_gen"),
    *("ctrl.inner_ctrl.observer", "ctrl.inner_ctrl.observer.speed_observer"),
]
SUBCLASS_PARTS = {
    "sm": [*DRIVE_PARTS, "ctrl.inner_ctrl.flux_torque_ctrl"],
    "im": [*DRIVE_PARTS, "ctrl.inner_ctrl.current_ctrl"],
    "gradnet": [
        *("mdl.machine.par", "mdl.machine.par.magnetic_map_fcn"),
        *("mdl.machine.par.magnetic_map_fcn.fcn", "ctrl.inner_ctrl.par"),
        *("ctrl.inner_ctrl.par.psi_s_dq_fcn", "ctrl.inner_ctrl.par.psi_s_dq_fcn.fcn"),
    ],
    "gfl": [
        *("mdl.ac_filter", "mdl.ac_source", "mdl.sensors.u_g"),
        *("ctrl.inner_ctrl.reference_gen", "ctrl.inner_ctrl.current_ctrl"),
        "ctrl.inner_ctrl.observer",
    ],
    "gfm": ["mdl.ac_filter", "mdl.ac_source", "ctrl.inner_ctrl.observer"],
}


@pytest.mark.parametrize("system", ["sm", "im", "gradnet", "gfl", "gfm"])
def test_unsupported_subclasses(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, system: str
) -> None:
    """The exports and the native simulation have their own implementations of the
    classes of motulator, so own subclasses are not supported as the system model, the
    control system, or their parts."""
    monkeypatch.syspath_prepend(str(EXAMPLES))  # The scripts import their helpers

    def build() -> Any:
        if system == "gradnet":
            mdl, ctrl, _ = example_system("pmsyrm_6kw_gn_fvc")
        elif system in ("gfl", "gfm"):
            mdl, ctrl = _grid(gfl=system == "gfl")
        else:
            mdl, ctrl = _drive(sm=system == "sm")
        return SimpleNamespace(mdl=mdl, ctrl=ctrl)

    obj = build()
    native.Simulation(obj.mdl, obj.ctrl)  # Supported as such
    names = ["mdl", "mdl.converter", "mdl.converter.modulator"]
    names += ["ctrl", "ctrl.inner_ctrl", "ctrl.pwm"]
    names += SUBCLASS_PARTS[system]
    for name in names:
        obj = build()
        part = attrgetter(name)(obj)
        part.__class__ = type("Own", (type(part),), {})
        _check_unsupported(tmp_path, obj.mdl, obj.ctrl)


def test_unsupported_parts(tmp_path: Path) -> None:
    """The signal-injection observer and the online reference generator are not
    supported."""
    mdl, ctrl = _drive(sm=True)
    par = sm_control.SynchronousMachinePars(**SM_PAR)
    for reference_gen, observer in [
        (
            sm_control.ReferenceGenerator(par, i_s_max=6.5),
            sm_control.SignalInjectionObserver(par, U_inj=250),
        ),
        (sm_control.ReferenceGeneratorOnline(par, i_s_max=6.5), None),
    ]:
        ctrl.inner_ctrl = sm_control.CurrentVectorController(
            par, reference_gen, observer=observer
        )
        _check_unsupported(tmp_path, mdl, ctrl)


@pytest.mark.parametrize("gamma", [False, True], ids=["inv_gamma", "gamma"])
def test_rotor_resistance_of_cage(tmp_path: Path, gamma: bool) -> None:
    """The exports should take the rotor resistance from the cage of the induction
    machine model, which the model uses, also if it differs from the parameters."""
    mdl, ctrl = _drive(sm=False)
    inv = cast(model.InductionMachineInvGammaPars, mdl.machine.par)
    machine = model.InductionMachine(gamma_pars(inv) if gamma else inv)
    machine.cage.R[0] *= 2
    drive = model.Drive(machine, mdl.mechanics, mdl.converter)
    plecs.write_model(tmp_path / "drive.plecs", drive, ctrl, T_STOP)
    text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    value = re.search(r"machine\.R_R = ([^;]+);", text)
    assert value is not None
    assert np.isclose(float(value[1]), 2 * inv.R_R, rtol=1e-12)
    script = simulink.write_model(tmp_path / "drive.slx", drive, ctrl, T_STOP)
    text = script.read_text(encoding="utf-8")
    name = "R_r" if gamma else "R_R"
    assert f"{name}={_value(float(machine.cage.R[0]))}," in text
    # The control system has its own parameters
    assert "est_par = InductionMachinePars(" in text


@pytest.mark.parametrize("case", ["sm_flux", "mechanics_speed", "lcl_voltage"])
def test_non_finite_states(tmp_path: Path, case: str) -> None:
    """The states should be finite (e.g., not NaN after a failed simulation), also
    those that are exported."""
    if case == "lcl_voltage":
        mdl, ctrl = _grid(gfl=True)
        mdl.ac_filter.state.u_f_ab = complex(np.nan, 0)
        match = "u_f_ab"
    else:
        mdl, ctrl = _drive(sm=True)
        if case == "sm_flux":
            mdl.machine.state.psi_s_dq = complex(np.nan, 0)
        else:
            mdl.mechanics.state.w_M = np.nan
        match = "psi_s_dq" if case == "sm_flux" else "w_M"
    for tool, path in TOOLS:
        with pytest.raises(ValueError, match=f"{match} is not finite"):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("sm", [True, False], ids=["sm", "im"])
def test_dc_bus(tmp_path: Path, sm: bool) -> None:
    """The DC-bus model of the drives should be exported to PLECS, starting from the
    DC-bus voltage of its state, and rejected in Simulink (only a stiff DC bus)."""
    mdl, ctrl = _drive(sm, dc_bus=True)
    mdl.dc_bus.state.u_dc = 500.0 + 0j
    plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    assert "dc_bus.u_dc0 = 500;" in text
    assert '"dc_bus.C_dc"' in text and "converter.u_dc" not in text
    with pytest.raises(NotImplementedError, match="DC-bus model"):
        simulink.write_model(tmp_path / "drive.slx", mdl, ctrl, T_STOP)
    assert not (tmp_path / "drive.slx").exists()


@pytest.mark.parametrize("case", ["shared", "external_current"])
def test_unsupported_dc_bus(tmp_path: Path, case: str) -> None:
    """The DC bus should feed only the converter of the drive, without an external
    current."""
    mdl, ctrl = _drive(True, dc_bus=True)
    if case == "shared":  # E.g., with an active front end
        mdl.dc_bus.converters.append(model.VoltageSourceConverter())
        match = "shared"
    else:
        mdl.dc_bus.set_external_dc_current(1.0)
        match = "External DC current"
    with pytest.raises(NotImplementedError, match=match):
        plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


class _Resistor(Subsystem):
    """Resistor connected to the DC bus."""

    feedthrough = frozenset({"u_dc"})

    def __init__(self) -> None:
        self.inp: Any = SimpleNamespace(u_dc=0.0)
        self.out: Any = SimpleNamespace(i_dc=0.0)
        self.state = None

    def set_outputs(self, t: float) -> None:
        self.out.i_dc = -self.inp.u_dc / 100


@pytest.mark.parametrize("name", ["ipmsm_2kw_fvc", "gfl_10kva_lcl"])
def test_additional_subsystems(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    """Only sensors without dynamics should be accepted as additional subsystems."""
    monkeypatch.syspath_prepend(EXAMPLES)
    mdl, ctrl, _ = example_system(name)
    mdl.extend({"sensor": Sensor()}, {("sensor", "x"): ("converter", "u_dc")})
    plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, T_STOP)
    mdl.extend({"filter": Sensor(alpha=1e3)}, {("filter", "x"): ("converter", "u_dc")})
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="Additional subsystem filter"):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    with pytest.raises(NotImplementedError, match="Additional subsystem filter"):
        native.Simulation(mdl, ctrl)


def test_dc_bus_load(tmp_path: Path) -> None:
    """A load of the DC bus should be rejected, whatever its name."""
    mdl, ctrl = _drive(True)
    bus = model.DCBus(C_dc=235e-6, u_dc=540, loads={"ac_source": _Resistor()})
    converter = model.VoltageSourceConverter(modulator=model.CarrierComparison())
    drive = model.Drive(mdl.machine, mdl.mechanics, converter, dc_bus=bus)
    with pytest.raises(NotImplementedError, match="Additional subsystem ac_source"):
        plecs.write_model(tmp_path / "drive.plecs", drive, ctrl, T_STOP)
    with pytest.raises(NotImplementedError, match="Additional subsystem ac_source"):
        native.Simulation(drive, ctrl)


def _diode_bridge_drive(sm: bool, ac_filter: Any = None) -> tuple[Any, Any]:
    """
    Drive fed from a diode bridge through an L filter (or `ac_filter`), as a composite
    model with the control system of the drive by its name.
    """
    mdl, ctrl = _drive(sm, dc_bus=True)
    grid = grid_model.GridConverterSystem(
        DiodeBridge(u_th=1.0),
        ac_filter or grid_model.LFilter(L_f=0.5e-3, R_f=0.05),
        ThreePhaseSource(w_g=2 * pi * 50, e_g=np.sqrt(2 / 3) * 400),
        dc_bus=mdl.dc_bus,
    )
    return CompositeModel({"grid": grid, "drive": mdl}), {"drive": ctrl}


@pytest.mark.parametrize("sm", [True, False], ids=["sm", "im"])
def test_diode_bridge(tmp_path: Path, sm: bool) -> None:
    """A drive fed from a diode bridge should be exported to PLECS with the diode
    bridge, its L filter (with the resistor), and its source."""
    mdl, ctrl = _diode_bridge_drive(sm)
    plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    for line in ("grid.converter.u_th = 1;", "grid.ac_filter.R_f = 0.05;"):
        assert line in text
    assert all(f'"{name}"' in text for name in ("Da+", "Dc-", "L_fa", "R_fc", "e_gb"))


@pytest.mark.parametrize("case", ["order", "ctrl", "filter", "sensor", "gated"])
def test_unsupported_diode_bridge(tmp_path: Path, case: str) -> None:
    """The model of the diode bridge should come first, the control system should be
    given by the name of the drive, the filter should be an L filter, the sensors of
    the diode bridge should be ideal, and its devices should not be gated."""
    lcl = grid_model.LCLFilter(L_fc=1e-3, C_f=10e-6, L_fg=1e-3)
    mdl, ctrl = _diode_bridge_drive(True, lcl if case == "filter" else None)
    error: type[Exception] = NotImplementedError
    if case == "order":
        mdl = CompositeModel(dict(reversed(mdl.models.items())))
    elif case == "ctrl":
        ctrl, error = ctrl["drive"], ValueError
    elif case == "sensor":
        cast(Any, mdl.models["grid"]).sensors.u_dc.offset = 1.0
    elif case == "gated":
        cast(Any, mdl.models["grid"]).converter.gated = np.eye(2, 3, dtype=bool)
    with pytest.raises(error):
        plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


def test_unsupported_grid_dc_bus(tmp_path: Path) -> None:
    """Only the stiff DC bus is supported in the grid converter systems."""
    ref, ctrl = _grid(gfl=True)
    converter = grid_model.VoltageSourceConverter(
        modulator=grid_model.CarrierComparison()
    )
    dc_bus = grid_model.DCBus(C_dc=1e-3, u_dc=650)
    mdl = grid_model.GridConverterSystem(
        converter, ref.ac_filter, ref.ac_source, dc_bus=dc_bus
    )
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="DC-bus model"):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


def test_unsupported_pwm_method(tmp_path: Path) -> None:
    """Only space-vector PWM is supported, not the discontinuous PWM methods."""
    mdl, ctrl = _grid(gfl=False)
    ctrl.pwm = PWM(method="DPWM1")
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="space-vector PWM"):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


def test_unsupported_k_comp(tmp_path: Path) -> None:
    """Only the angle advance k_comp of the controller is supported (1.5 of the
    continuous-time designs, or 0 of the direct discrete-time current controller)."""
    mdl, ctrl = _grid(gfl=False)
    ctrl.inner_ctrl.k_comp = 0.0
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="k_comp"):
            tool.write_model(tmp_path / path, mdl, ctrl, 0.1)
    assert not list(tmp_path.iterdir())  # Nothing is written


def _im_drive(
    t_d: float, u_th: float, single_update: bool, delay: int | None = None
) -> tuple[Any, Any]:
    """
    Induction machine drive with carrier comparison, the dead time and the threshold
    voltage, and single or double update, and its control system compensating for
    them. The delay defaults to one sampling period.
    """
    mdl, ctrl = im_system(True, t_d, 0.0, u_th, single_update)[0]()
    mdl.converter.modulator = model.CarrierComparison(t_d, delay, single_update)
    drive = model.Drive(mdl.machine, mdl.mechanics, mdl.converter)
    ctrl.set_speed_ref(StepSignal(0.1, 50.0))
    drive.mechanics.set_external_load_torque(StepSignal(0.2, 5.0))
    return drive, ctrl


def test_threshold_voltage_single_update(tmp_path: Path) -> None:
    """The threshold voltage should be exported to PLECS as the forward voltages of
    the IGBT converter with parasitics, and single update as the carrier period T_s,
    both also as the parameters of the PWM of the control system. In Simulink, they
    are supported in the control system but not in the system model."""
    mdl, ctrl = _im_drive(2e-6, 1.0, True)
    plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
    assert (
        r'"Components/Electrical/Converters/Detailed\\n2-Level\\nIGBT\\nConv."' in text
    )
    for var in ("Vf_igbt", "Vf_d"):
        assert re.search(rf'Variable\s+"{var}"\s+Value\s+"converter.u_th"', text)
    assert re.search(r'Variable\s+"fc"\s+Value\s+"1/vector_ctrl.T_s"', text)
    for line in ("converter.u_th = 1;", "pwm.u_th = 1;", "pwm.single_update = 1;"):
        assert line in text
    with pytest.raises(NotImplementedError, match="threshold voltage"):
        simulink.write_model(tmp_path / "drive.slx", mdl, ctrl, T_STOP)
    with pytest.raises(NotImplementedError, match="Single update"):
        single = _im_drive(0.0, 0.0, True)[0]
        simulink.write_model(tmp_path / "drive.slx", single, ctrl, T_STOP)
    # The control system with single update and the threshold voltage, with the
    # system model with double update
    mdl, _ = _im_drive(0.0, 0.0, False)
    simulink.write_model(tmp_path / "drive.slx", mdl, ctrl, T_STOP)
    text = (tmp_path / "build_drive.m").read_text(encoding="utf-8")
    pwm = "pwm=PWM(d_err=InverterNonlinearity(t_d=2e-06, u_th=1), single_update=true)"
    assert pwm in text


@pytest.mark.parametrize("single_update", [False, True], ids=["double", "single"])
def test_unsupported_delay(tmp_path: Path, single_update: bool) -> None:
    """The computational delay should be one sampling period: one half carrier period
    with double update and two with single update."""
    mdl, ctrl = _im_drive(0.0, 0.0, single_update, delay=1 if single_update else 2)
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match="computational delay"):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("case", ["sensor", "conversion", "sampling_delay"])
def test_unsupported_measurement(tmp_path: Path, case: str) -> None:
    """Nonideal sensors, conversions other than the defaults, and a sampling delay
    from the carrier extremum are not supported in the exports and the native
    simulation."""
    mdl, ctrl = _im_drive(0.0, 0.0, False)
    match = "ideal sensors"
    if case == "sensor":
        sensors = model.DriveSensors(i_c=model.Sensor(alpha=2 * pi * 10e3))
        mdl = model.Drive(mdl.machine, mdl.mechanics, mdl.converter, sensors=sensors)
    elif case == "conversion":
        mdl.sensors.u_dc.convert = lambda u_dc: u_dc + 20.0
    else:
        mdl.converter.modulator = model.CarrierComparison(sampling_delay=10e-6)
        match = "Sampling delay"
    for tool, path in TOOLS:
        with pytest.raises(NotImplementedError, match=match):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written
    with pytest.raises(NotImplementedError, match=match):
        native.Simulation(mdl, ctrl)


@pytest.mark.parametrize("case", ["sm", "sm_sign", "grid"])
def test_threshold_voltage(tmp_path: Path, case: str) -> None:
    """The threshold voltage of the converter is supported in the drives (with
    `sign=np.sign`) of the PLECS export, and not in the grid converter systems and
    the Simulink export."""
    if case.startswith("sm"):
        mdl, ctrl = _drive(sm=True)
        mdl.converter.u_th = 1.0
        if case == "sm":
            plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
            text = (tmp_path / "drive.plecs").read_text(encoding="utf-8")
            assert "converter.u_th = 1;" in text
            (tmp_path / "drive.plecs").unlink()
        else:
            mdl.converter.sign = lambda i: np.tanh(i / 0.1)
    else:
        mdl, ctrl = _grid(gfl=True)
        mdl.converter.u_th = 1.0
    for tool, path in TOOLS:
        if tool is plecs and case == "sm":
            continue
        with pytest.raises(NotImplementedError, match="threshold voltage"):
            tool.write_model(tmp_path / path, mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("system", ["sm", "grid"])
def test_gate_enable(tmp_path: Path, system: str) -> None:
    """
    The gate enable of the control system (`set_enable`) should be exported to PLECS
    as the input enable of the control system, also sampled to block the gates of the
    converter, and rejected in Simulink (whose system model does not block the
    gates). Only a constant and a StepSignal of 0 and 1 are supported.
    """
    enable = StepSignal([0.01, 0.2], [1.0, 0.0], before=0.0)
    mdl, ctrl = _drive(sm=True) if system == "sm" else _grid(gfl=True)
    ctrl.set_enable(enable)
    plecs.write_model(tmp_path / "model.plecs", mdl, ctrl, T_STOP)
    text = (tmp_path / "model.plecs").read_text(encoding="utf-8")
    assert re.search(r'Name\s+"enable"', text)  # The Step block of the gate enable
    for name in ("Goto enable", "From enable", "Sampled enable", "Gate enable"):
        assert f'"{name}"' in text
    assert "2-Level\\\\nIGBT\\\\nConv." in text  # Blocking the gates
    with pytest.raises(NotImplementedError, match="Gate blocking"):
        simulink.write_model(tmp_path / "model.slx", mdl, ctrl, T_STOP)
    assert not (tmp_path / "model.slx").exists()
    for bad, error in [
        (lambda t: t > 0.01, NotImplementedError),
        (StepSignal(0.01, 2.0, before=0.0), ValueError),
        (0.5, NotImplementedError),
    ]:
        ctrl.set_enable(bad)
        with pytest.raises(error):
            plecs.write_model(tmp_path / "other.plecs", mdl, ctrl, T_STOP)
    assert not (tmp_path / "other.plecs").exists()


def test_unsupported_single_update_grid(tmp_path: Path) -> None:
    """Single update is supported in the system model of the PLECS export only."""
    ref, ctrl = _grid(gfl=True)
    ref.converter.modulator = grid_model.CarrierComparison(single_update=True)
    mdl = grid_model.GridConverterSystem(ref.converter, ref.ac_filter, ref.ac_source)
    plecs.write_model(tmp_path / "grid.plecs", mdl, ctrl, 0.1)
    text = (tmp_path / "grid.plecs").read_text(encoding="utf-8")
    assert re.search(r'Variable\s+"fc"\s+Value\s+"1/inner_ctrl.T_s"', text)
    with pytest.raises(NotImplementedError, match="Single update"):
        simulink.write_model(tmp_path / "grid.slx", mdl, ctrl, 0.1)
    assert not (tmp_path / "grid.slx").exists()


def test_unsupported_gate_blocking_gradnet(tmp_path: Path) -> None:
    """The gate blocking is not supported with the GradNet machine model, whose
    controlled current sources would toggle the diodes of a blocked leg in PLECS."""
    current_map = gn.CurrentMapWithHarmonics(gn.load_gradnet(CURRENT_MAP))
    par = model.SpatialSaturatedSynchronousMachinePars(
        n_p=2, R_s=0.63, magnetic_map_fcn=current_map
    )
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540, modulator=model.CarrierComparison()),
    )
    ctrl = sm_system(True, 0.0)[0]()[1]
    ctrl.set_speed_ref(StepSignal(0.1, 50.0))
    ctrl.set_enable(StepSignal(0.01, 1.0, before=0.0))
    with pytest.raises(NotImplementedError, match="GradNet"):
        plecs.write_model(tmp_path / "drive.plecs", mdl, ctrl, T_STOP)
    assert not list(tmp_path.iterdir())  # Nothing is written


@pytest.mark.parametrize("gradnet", [False, True], ids=["pmsm", "gradnet"])
def test_library_references(tmp_path: Path, gradnet: bool) -> None:
    """
    With ``library=True``, the control system and the GradNet machine are Model
    References to the blocks of the library, by a path relative to the model, and
    the model has no C code of its own.
    """
    mdl, ctrl = _drive(sm=True)
    if gradnet:
        current_map = gn.CurrentMapWithHarmonics(gn.load_gradnet(CURRENT_MAP))
        par = model.SpatialSaturatedSynchronousMachinePars(
            n_p=2, R_s=0.63, magnetic_map_fcn=current_map
        )
        machine = model.SynchronousMachine(par)
        mdl = model.Drive(machine, mdl.mechanics, mdl.converter)
    path = tmp_path / "models" / "drive.plecs"
    path.parent.mkdir()
    text = plecs.write_model(path, mdl, ctrl, T_STOP, library=True).read_text()
    lib = re.escape(Path(os.path.relpath(LIBRARY, path.parent)).as_posix())
    blocks = ["Flux-vector control"]
    blocks += ["SynchronousMachine (GradNet)"] if gradnet else []
    for block in blocks:
        ref = r'Type\s+ModelReference\s+SrcComponent\s+"\./%s"\s+SrcModel\s+"%s"'
        assert re.search(ref % (re.escape(block), lib), text)
    assert text.count("ModelReference") == len(blocks)
    assert "CScript" not in text


@pytest.mark.parametrize("code", CODES)
@pytest.mark.parametrize("name", EXAMPLE_SYSTEMS)
def test_example_scripts(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str, code: str
) -> None:
    """
    The build scripts of the Simulink models of the examples (examples/simulink/)
    should be those written from the systems of the examples, apart from the path of
    the package and the rounding errors of the computed parameters, i.e., up to date.
    """
    monkeypatch.syspath_prepend(str(EXAMPLES))  # The scripts import their helpers
    mdl, ctrl, t_stop = example_system(name)
    suffix = "_matlab" if code == "matlab" else ""
    path = tmp_path / f"{name}{suffix}.slx"
    script = simulink.write_model(path, mdl, ctrl, t_stop, code=code)

    def normalized(text: str) -> str:
        text = re.sub(r"^addpath\(.*\);$", "", text, flags=re.MULTILINE)
        return re.sub(r"\d+\.\d{13,}", lambda m: f"{float(m[0]):.12g}", text)

    expected = (EXAMPLES / "simulink" / script.name).read_text(encoding="utf-8")
    assert normalized(script.read_text(encoding="utf-8")) == normalized(expected)
