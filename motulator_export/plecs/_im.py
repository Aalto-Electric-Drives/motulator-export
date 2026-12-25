"""
Export motulator induction machine drives to PLECS.

This module converts an induction machine drive with current-vector control,
flux-vector control, observer-based V/Hz control, or open-loop V/Hz control into a
PLECS Standalone model, in the same way as `motulator_export.plecs._sm` does for
synchronous machine drives. In the control system, each class of motulator is a
block with a mask of its arguments (see `_im_control`, `_im_fvc_control`,
`_im_vhz_control`, and `_im_open_loop_vhz_control`), with the C port in
`c/im_current_vector.c`, `c/im_flux_vector.c`, and `c/im_open_loop_vhz.c`. The
parameters are defined in the initialization commands of the PLECS model as the
structs par (`InductionMachinePars`), cfg (`CurrentVectorControllerCfg`,
`FluxVectorControllerCfg`, or `ObserverBasedVHzControllerCfg`) or vhz_ctrl (the
arguments of `OpenLoopVHzController`), speed_ctrl (`SpeedController`) or slew_rate
(of `VHzControlSystem`), and pwm (`PWM`).
The machine is the PLECS squirrel-cage induction machine, parametrized as the T
model equivalent to the inverse-Γ model of motulator.

Currently supported:

- Induction machine with constant parameters (`InductionMachineInvGammaPars`, or
  `InductionMachinePars` with a constant `L_s`) and a resistive cage, without core
  losses
- Mechanical system (`MechanicalSystem` without friction), the converter, and the DC
  bus as in `motulator_export.plecs._sm`
- Current-vector control (`CurrentVectorController`, also with the direct
  discrete-time current controller) or flux-vector control (`FluxVectorController`)
  in the sensorless or sensored mode with the default observer gain `k_o`, and a
  speed controller (`SpeedController`) in `VectorControlSystem`, with control
  parameters whose Γ-model parameters (`gamma_pars`) are constant and have a
  resistive cage
- Observer-based V/Hz control (`ObserverBasedVHzController`) with the default
  observer gain `k_o`, or open-loop V/Hz control (`OpenLoopVHzController` with an
  affine V/Hz curve, see `vhz_curve`), in `VHzControlSystem`
- The MPE or MME overmodulation of the PWM (`overmodulation`, MME by default in V/Hz
  control), the minimum duty ratio (`d_min`), and the single update
  (`single_update`)
- Dead time of the modulator and threshold voltage of the converter (`t_d` and
  `u_th` with `sign=np.sign`), modeled with the Blanking Time block and the IGBT
  converter of PLECS (with the threshold voltage, the IGBT converter with
  parasitics, whose forward voltages are `u_th`), and their compensation in the PWM
  (`PWM(d_err=InverterNonlinearity(t_d, u_th, sign))` with `sign=np.sign` or the
  smooth `sign=lambda i: np.tanh(i/i_0)`)
- Gate blocking (`set_enable`): the input `enable` of the control system, which
  then runs in standby, and the gates of the IGBT converter blocked

"""

from pathlib import Path
from typing import Any, cast

import numpy as np
from motulator.common.model._pwm import CarrierComparison
from motulator.drive.control._base import VectorControlSystem, VHzControlSystem
from motulator.drive.control._im_current_vector import CurrentVectorController
from motulator.drive.control._im_flux_vector import (
    FluxVectorController,
    ObserverBasedVHzController,
)
from motulator.drive.control._im_open_loop_vhz import OpenLoopVHzController
from motulator.drive.model import Drive, InductionMachine
from motulator.drive.utils._parameters import (
    InductionMachineInvGammaPars,
    InductionMachinePars,
)
from motulator.grid.model import GridConverterSystem

from motulator_export._common import StepSignal, check_mechanical_sensor, gate_enable
from motulator_export.plecs._common import (
    BLANKING_DX,
    BRIDGE_DX,
    DC_DX,
    ENABLE,
    GATE_DX,
    MACH,
    ControlBlock,
    _add_blanking_time,
    _add_control_system,
    _add_converter,
    _add_dc_bus,
    _add_delay,
    _add_pwm,
    _write_model,
)
from motulator_export.plecs._control import INIT_COMMENT, T_S_EXPR, VALUES, pwm_values
from motulator_export.plecs._drive import (
    EXTERNAL_SPEED_J,
    MACHINE_FRAME,
    MACHINE_PROBES,
    MACHINE_TERMINALS,
    MDL_OUTPUTS,
    _add_drive_outputs,
    _add_mechanics,
    _add_phase_lines,
    _check_supported_plant,
    _check_supported_speed_control,
    _check_supported_vhz_control,
    drive_references,
    external_speed,
    mechanics_and_converter_variables,
    speed_ctrl_values,
    torque_control,
)
from motulator_export.plecs._im_control import (
    CFG_FIELDS,
    CVC_BLOCK,
    CVC_TORQUE_BLOCK,
    PAR_FIELDS,
    init_script,
)
from motulator_export.plecs._im_fvc_control import CFG_FIELDS as FVC_CFG_FIELDS
from motulator_export.plecs._im_fvc_control import FVC_BLOCK, FVC_TORQUE_BLOCK
from motulator_export.plecs._im_fvc_control import init_script as fvc_init_script
from motulator_export.plecs._im_open_loop_vhz_control import (
    VHZ_BLOCK as OPEN_LOOP_VHZ_BLOCK,
)
from motulator_export.plecs._im_open_loop_vhz_control import (
    init_script as open_loop_vhz_init_script,
)
from motulator_export.plecs._im_vhz_control import CFG_FIELDS as VHZ_CFG_FIELDS
from motulator_export.plecs._im_vhz_control import VHZ_BLOCK
from motulator_export.plecs._im_vhz_control import init_script as vhz_init_script
from motulator_export.plecs._rpc import simulate_plecs
from motulator_export.plecs._schematic import _probe, _Schematic, _terminals

__all__ = ["simulate", "write_model"]


def check_supported(
    mdl: Drive,
    ctrl: VectorControlSystem | VHzControlSystem,
    front: GridConverterSystem | None = None,
) -> None:
    """
    Raise an error if the drive system, fed from the diode bridge `front` if given,
    is not supported.
    """
    check_supported_machine(mdl.machine)
    if mdl.machine.par.G_c != 0:
        raise NotImplementedError("Core losses not supported")
    _check_supported_plant(mdl, dead_time=True, front=front)
    _check_supported_control(ctrl)
    check_mechanical_sensor(mdl, ctrl)


def check_supported_machine(machine: Any) -> None:
    """
    Raise an error if the induction machine model does not have constant parameters
    (`InductionMachineInvGammaPars`, or `InductionMachinePars` with a constant `L_s`)
    and a resistive cage (`CageImpedance` without inductances). Subclasses are not
    supported, since they could override the magnetic map, whose formulas are
    exported.
    """
    par = machine.par if type(machine) is InductionMachine else None
    if type(par) is not InductionMachineInvGammaPars and (
        type(par) is not InductionMachinePars or callable(par.L_s)
    ):
        raise NotImplementedError(
            "Only InductionMachine with constant parameters "
            "(InductionMachineInvGammaPars, or InductionMachinePars with a constant "
            "L_s) supported"
        )
    if machine.cage.L.size > 0:
        raise NotImplementedError(
            "Only a resistive cage supported (CageImpedance without inductances)"
        )


def _check_supported_control(ctrl: VectorControlSystem | VHzControlSystem) -> None:
    """Raise an error if the control system is not supported."""
    if isinstance(ctrl, VHzControlSystem):
        check_supported_vhz_ctrl(ctrl.inner_ctrl)
        _check_supported_vhz_control(ctrl)
        return
    check_supported_vector_ctrl(ctrl.inner_ctrl)
    _check_supported_speed_control(ctrl, dead_time=True)


def check_supported_vector_ctrl(vector_ctrl: Any) -> None:
    """
    Raise an error if the vector controller (current-vector or flux-vector control)
    is not supported.
    """
    if type(vector_ctrl) is FluxVectorController:
        check_supported_fvc(vector_ctrl)
    else:
        check_supported_cvc(vector_ctrl)


def check_supported_fvc(fvc: Any) -> None:
    """Raise an error if the flux-vector controller is not supported."""
    if type(fvc) is not FluxVectorController:
        raise NotImplementedError("Only FluxVectorController supported")
    if fvc.cfg.k_o is not None:
        raise NotImplementedError("Only the default observer gain k_o supported")
    if fvc.cfg.R_s_adaptation is not None:
        raise NotImplementedError("Stator resistance adaptation not supported")
    check_supported_control_pars(fvc.par)


def check_supported_cvc(cvc: Any) -> None:
    """Raise an error if the current-vector controller is not supported."""
    if type(cvc) is not CurrentVectorController:
        raise NotImplementedError("Only CurrentVectorController supported")
    if cvc.cfg.k_o is not None:
        raise NotImplementedError("Only the default observer gain k_o supported")
    if cvc.cfg.R_s_adaptation is not None:
        raise NotImplementedError("Stator resistance adaptation not supported")
    check_supported_control_pars(cvc.par)


def check_supported_control_pars(par: Any) -> None:
    """
    Raise an error if the Γ-model parameters of a controller (`par.gamma_pars()`,
    which the controllers store as `par`) are not constant (a callable `L_s`) or do
    not have a resistive cage (a `CageImpedance` as `R_r`). Subclasses are not
    supported, since they could override the magnetic model.
    """
    if type(par) is not InductionMachinePars:
        raise NotImplementedError(
            "Only InductionMachinePars supported as the Γ model of the control system"
        )
    if callable(par.L_s):
        raise NotImplementedError(
            "Only a constant stator inductance L_s supported in the control system"
        )
    if not isinstance(par.R_r, float | int):
        raise NotImplementedError(
            "Only a constant rotor resistance R_r supported in the control system"
        )


def check_supported_vhz_ctrl(vhz: Any) -> None:
    """Raise an error if the V/Hz controller is not supported."""
    if type(vhz) is OpenLoopVHzController:
        vhz_curve(vhz)  # Raises if not supported
        return
    if type(vhz) is not ObserverBasedVHzController:
        raise NotImplementedError(
            "Only ObserverBasedVHzController and OpenLoopVHzController supported"
        )
    if vhz.cfg.k_o is not None:
        raise NotImplementedError("Only the default observer gain k_o supported")
    check_supported_control_pars(vhz.par)


def control_block(ctrl: VectorControlSystem | VHzControlSystem) -> ControlBlock:
    """
    Control-system block of current-vector or flux-vector control (also in the
    torque-control mode), or observer-based or open-loop V/Hz control.
    """
    if isinstance(ctrl, VHzControlSystem):
        if isinstance(ctrl.inner_ctrl, OpenLoopVHzController):
            return OPEN_LOOP_VHZ_BLOCK
        return VHZ_BLOCK
    torque = torque_control(ctrl)
    if isinstance(ctrl.inner_ctrl, FluxVectorController):
        return FVC_TORQUE_BLOCK if torque else FVC_BLOCK
    return CVC_TORQUE_BLOCK if torque else CVC_BLOCK


def export_vhz_values(ctrl: VHzControlSystem) -> dict[str, Any]:
    """
    Get the parameter values of the V/Hz control system in the motulator API (see
    `_im_vhz_control.init_script` and `_im_open_loop_vhz_control.init_script`).
    """
    if isinstance(ctrl.inner_ctrl, OpenLoopVHzController):
        u_0, k = vhz_curve(ctrl.inner_ctrl)
        values = {"n_p": ctrl.inner_ctrl.n_p, "T_s": ctrl.inner_ctrl.T_s}
        values |= {"u_0": [u_0.real, u_0.imag], "k": [k.real, k.imag]}
    else:
        vhz = cast(ObserverBasedVHzController, ctrl.inner_ctrl)
        values = _fields(vhz.par, PAR_FIELDS) | _fields(vhz.cfg, VHZ_CFG_FIELDS)
    values["slew_rate"] = ctrl.rate_limiter.rate_limit
    return values | pwm_values(ctrl.pwm)


# Stator angular frequencies (rad/s) at which the V/Hz curve is checked to be affine
CURVE_CHECK = 2 * np.pi * np.linspace(-1000, 1000, 21)


def vhz_curve(vhz: OpenLoopVHzController) -> tuple[complex, complex]:
    """
    Coefficients of the V/Hz curve `u_s_ref` of the open-loop V/Hz controller,
    ``u_s_ref(w_s) = u_0 + k*w_s``: the voltage `u_0` at zero frequency (V) and the
    slope `k` (Vs). Only affine curves are supported, e.g., ``1j*w_s*psi_s_nom`` or
    ``(R_s/L_s + 1j*w_s)*psi_s_nom``, which is checked at the frequencies
    `CURVE_CHECK`.
    """
    u_0 = complex(vhz.u_s_ref(0.0))
    k = complex(vhz.u_s_ref(1.0)) - u_0
    u = np.array([complex(vhz.u_s_ref(float(w))) for w in CURVE_CHECK])
    scale = abs(u_0) + abs(k) * np.abs(CURVE_CHECK)
    if np.any(np.abs(u - (u_0 + k * CURVE_CHECK)) > 1e-9 * scale):
        raise NotImplementedError("Only an affine V/Hz curve u_s_ref supported")
    return u_0, k


def export_values(ctrl: VectorControlSystem) -> dict[str, Any]:
    """
    Get the parameter values of the control system in the motulator API, None for
    the defaults (see `_im_control.init_script` and `_im_fvc_control.init_script`).
    """
    if isinstance(ctrl.inner_ctrl, FluxVectorController):
        values = fvc_values(ctrl.inner_ctrl)
    else:
        values = cvc_values(cast(CurrentVectorController, ctrl.inner_ctrl))
    return values | speed_ctrl_values(ctrl) | pwm_values(ctrl.pwm)


def fvc_values(fvc: FluxVectorController) -> dict[str, Any]:
    """
    Get the parameter values of the flux-vector controller (see `export_values`):
    its machine model (`PAR_FIELDS`), its configuration (`FVC_CFG_FIELDS`), and the
    initial speed estimate of its observer (`observer_w_M`).
    """
    values = _fields(fvc.par, PAR_FIELDS)
    values |= _fields(fvc.cfg, FVC_CFG_FIELDS)
    values["sensorless"] = int(fvc.cfg.sensorless)
    values["observer_w_M"] = float(fvc.observer.w_M)
    return values


def cvc_values(cvc: CurrentVectorController) -> dict[str, Any]:
    """
    Get the parameter values of the current-vector controller (see `export_values`):
    its machine model (`PAR_FIELDS`), its configuration (`CFG_FIELDS`), and the
    initial speed estimate of its observer (`observer_w_M`).
    """
    values = _fields(cvc.par, PAR_FIELDS) | _fields(cvc.cfg, CFG_FIELDS)
    values["sensorless"] = int(cvc.cfg.sensorless)
    values["discrete"] = int(cvc.cfg.discrete)
    values["observer_w_M"] = float(cvc.observer.w_M)
    return values


def _fields(obj: Any, names: list[str]) -> dict[str, Any]:
    """Values of the fields of an object."""
    return {name: getattr(obj, name) for name in names}


def plant_pars(machine: InductionMachine) -> dict[str, Any]:
    """
    Inverse-Γ parameters (`PAR_FIELDS`) of the induction machine model with constant
    parameters (see `check_supported_machine`), with the rotor resistance of the cage
    of the model (`machine.cage`).
    """
    par = machine.par
    R_r = float(machine.cage.R[0])  # Scaled as in the parameters
    if isinstance(par, InductionMachinePars):
        L_s = cast(float, par.L_s)
        gamma = L_s / (L_s + par.L_ell)  # Magnetic coupling factor
        L_sgm, L_M, R_R = gamma * par.L_ell, gamma * L_s, gamma**2 * R_r
    else:
        par = cast(InductionMachineInvGammaPars, par)
        L_sgm, L_M, R_R = par.L_sgm, par.L_M, R_r
    return {"n_p": par.n_p, "R_s": par.R_s, "R_R": R_R, "L_sgm": L_sgm, "L_M": L_M}


def export_plant_variables(
    mdl: Drive, front: GridConverterSystem | None = None
) -> list[tuple[str, Any]]:
    """Workspace variables of the system model (`plant_pars` of the machine)."""
    pars = plant_pars(cast(InductionMachine, mdl.machine))
    variables = [(f"machine.{n}", v) for n, v in pars.items()]
    return variables + mechanics_and_converter_variables(mdl, front)


def _add_im(sch: _Schematic, J: str = "mechanics.J") -> None:
    """
    Add the PLECS squirrel-cage induction machine (including the inertia J, see
    EXTERNAL_SPEED_J).

    The inverse-Γ model of motulator corresponds to the T model of PLECS with zero
    rotor leakage inductance.

    """
    machine = {
        "Rs": "machine.R_s",
        "Lls": "machine.L_sgm",
        "Rr": "machine.R_R",
        "Llr": "0",
        "Lm": "machine.L_M",
        "J": J,
        "F": "0",
        "p": "machine.n_p",
        "wm0": "mechanics.w_M0",
        "thm0": "mechanics.theta_M0",
        "is0": "[0 0]",
        "psisdq0": "[0 0]",
    }
    sch.component(
        "Reference",
        "Machine",
        MACH,
        machine,
        direction="up",
        label="east",
        src_component="Components/Electrical/Machines/Squirrel-Cage IM",
        extra=MACHINE_FRAME,
        trailer=_terminals(MACHINE_TERMINALS),
    )


def write_model(
    path: str | Path,
    mdl: Drive,
    ctrl: VectorControlSystem | VHzControlSystem,
    t_stop: float,
    outputs: bool = False,
    library: bool = False,
    front: GridConverterSystem | None = None,
) -> Path:
    """
    Write a PLECS model of the induction machine drive, see `plecs.write_model`.

    The control system is current-vector or flux-vector control
    (`VectorControlSystem`) or observer-based or open-loop V/Hz control
    (`VHzControlSystem`),
    whose inputs are `enable` (the gate enable of `ctrl`), the speed reference, the
    phase currents, the DC-bus voltage, and in vector control the measured rotor
    speed.

    """
    path = Path(path)
    check_supported(mdl, ctrl, front)
    block = control_block(ctrl)
    variables = export_plant_variables(mdl, front)
    T_s = T_S_EXPR
    if isinstance(ctrl, VHzControlSystem):
        values = export_vhz_values(ctrl)
        if block is OPEN_LOOP_VHZ_BLOCK:
            init = open_loop_vhz_init_script(variables, values, INIT_COMMENT)
            T_s = "vhz_ctrl.T_s"
        else:
            init = vhz_init_script(variables, values, INIT_COMMENT)
    elif isinstance(ctrl.inner_ctrl, FluxVectorController):
        values = export_values(ctrl)
        init = fvc_init_script(variables, values, INIT_COMMENT)
    else:
        values = export_values(ctrl)
        init = init_script(variables, values, INIT_COMMENT)
    ref, mech_signal = drive_references(mdl, ctrl, values["T_s"])
    sch = _Schematic()
    sources: list[tuple[str, StepSignal | float | str]] = [
        (ENABLE, gate_enable(ctrl, values["T_s"])),
        ("tau_M_ref" if torque_control(ctrl) else "w_M_ref", ref),
        ("i_s_abc", _probe("Machine", MACHINE_PROBES[:1])),
        ("u_dc meas", _probe("u_dc", ["Measured voltage"])),
    ]
    # The measured speed only from a speed sensor of the system model; without the
    # sensor, the input of the sensorless control system is not connected
    if not isinstance(ctrl, VHzControlSystem) and mdl.sensors.w_M is not None:
        sources += [("w_M", _probe("Machine", MACHINE_PROBES[1:2]))]
    y_sources = _add_control_system(sch, block, sources, VALUES, library)
    _add_delay(sch, T_s, block)
    modulator = cast(CarrierComparison, mdl.converter.modulator)
    _add_pwm(sch, T_s, modulator.single_update)
    t_d = modulator.t_d
    if t_d > 0:
        _add_blanking_time(sch)
    # The diode bridge and its grid, and the blanking time need space between the PWM
    # and the DC bus
    sch.dx = BRIDGE_DX if front is not None else 0
    sch.dx += BLANKING_DX if t_d > 0 else 0
    sch.dx += DC_DX + GATE_DX
    _add_converter(sch, T_s, t_d, mdl.converter.u_th)
    _add_dc_bus(sch, mdl.dc_bus, front)
    external = external_speed(mdl)
    _add_im(sch, EXTERNAL_SPEED_J if external else "mechanics.J")
    _add_phase_lines(sch)
    _add_mechanics(sch, mech_signal, inertia=False, external=external)
    y_probes = _add_drive_outputs(sch, block, outputs, y_sources)
    size = (880 + sch.dx, max(520, y_probes + 50))
    return _write_model(path, init, t_stop, T_s, sch, size, outputs)


def simulate(
    path: str | Path,
    t_eval: np.ndarray,
    mdl: Drive,
    ctrl: VectorControlSystem | VHzControlSystem,
) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
    """
    Simulate the PLECS model of an induction machine drive, see `plecs.simulate`.
    The control system `ctrl` defines the monitored signals.
    """
    return simulate_plecs(
        path, t_eval, mdl_outputs=MDL_OUTPUTS, ctrl_outputs=control_block(ctrl).signals
    )
