"""
Export motulator induction machine drives to PLECS.

This module converts an induction machine drive with current-vector control,
flux-vector control, observer-based V/Hz control, or open-loop V/Hz control into a
PLECS Standalone model, in the same way as `motulator_export.plecs._sm` does for
synchronous machine drives. In the control system, each class of motulator is a
block with a mask of its arguments (see `_im_control`, `_im_fvc_control`,
`_im_vhz_control`, and `_im_open_loop_vhz_control`), with the C port in
`c/im_current_vector.c`, `c/im_flux_vector.c`, and `c/im_open_loop_vhz.c`. The
parameters are defined in the initialization commands of the PLECS model as in
`motulator_export.plecs._sm`.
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
from motulator.drive.control._im_observers import _sensored_k_o, sensorless_k_o
from motulator.drive.control.im import (
    CurrentController,
    CurrentReferenceGenerator,
    CurrentVectorController,
    DiscreteCurrentController,
    FluxReferenceGenerator,
    FluxTorqueController,
    FluxVectorController,
    InductionMachineInvGammaPars,
    InductionMachinePars,
    ObserverBasedVHzController,
    OpenLoopVHzController,
    SpeedFluxObserver,
    VectorControlSystem,
    VHzControlSystem,
)
from motulator.drive.model import Drive, InductionMachine
from motulator.grid.model import GridConverterSystem

from motulator_export._common import (
    StepSignal,
    check_mechanical_sensor,
    check_parts,
    gate_enable,
)
from motulator_export.plecs._common import (
    ENABLE,
    MACH,
    ControlBlock,
    _add_control_system,
    _add_delay,
    _write_model,
)
from motulator_export.plecs._control import (
    INIT_COMMENT,
    VALUES,
    arguments,
    init_script,
    sampling_period,
)
from motulator_export.plecs._drive import (
    EXTERNAL_SPEED_J,
    MACHINE_FRAME,
    MACHINE_PROBES,
    MACHINE_TERMINALS,
    MDL_OUTPUTS,
    _add_converter_and_dc_bus,
    _add_drive_outputs,
    _add_mechanics,
    _add_phase_lines,
    _check_supported_plant,
    _check_supported_speed_control,
    _check_supported_vhz_control,
    drive_references,
    external_speed,
    mechanics_and_converter_variables,
    system_values,
    torque_control,
)
from motulator_export.plecs._im_control import CVC_BLOCK, CVC_TORQUE_BLOCK, PAR_FIELDS
from motulator_export.plecs._im_fvc_control import FVC_BLOCK, FVC_TORQUE_BLOCK
from motulator_export.plecs._im_open_loop_vhz_control import (
    VHZ_BLOCK as OPEN_LOOP_VHZ_BLOCK,
)
from motulator_export.plecs._im_vhz_control import VHZ_BLOCK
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
    _check_supported_plant(mdl, front)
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
    _check_supported_speed_control(ctrl)


def check_supported_vector_ctrl(vector_ctrl: Any) -> None:
    """
    Raise an error if the vector controller is not supported: the parts of motulator,
    an observer with the default gain `k_o` and without stator resistance adaptation,
    and the machine models of `check_supported_control_pars`.
    """
    if type(vector_ctrl) is FluxVectorController:
        parts = {
            "reference_gen": (FluxReferenceGenerator,),
            "flux_torque_ctrl": (FluxTorqueController,),
        }
    elif type(vector_ctrl) is CurrentVectorController:
        parts = {
            "reference_gen": (CurrentReferenceGenerator,),
            "current_ctrl": (CurrentController, DiscreteCurrentController),
        }
    else:
        raise NotImplementedError(
            "Only FluxVectorController and CurrentVectorController supported"
        )
    check_parts(vector_ctrl, observer=(SpeedFluxObserver,), **parts)
    observer = cast(SpeedFluxObserver, vector_ctrl.observer)
    if observer.k_o is not (sensorless_k_o if observer.sensorless else _sensored_k_o):
        raise NotImplementedError("Only the default observer gain k_o supported")
    if observer.R_s_adaptation is not None:
        raise NotImplementedError("Stator resistance adaptation not supported")
    check_supported_control_pars(vector_ctrl.par)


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
    check_parts(vhz, reference_gen=(FluxReferenceGenerator,))
    if vhz.k_o is not sensorless_k_o:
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


def export_values(ctrl: VectorControlSystem | VHzControlSystem) -> dict[str, Any]:
    """
    Get the arguments of the control system, nested as in motulator (see
    `_control.init_script`).
    """
    if isinstance(ctrl, VHzControlSystem):
        return system_values(ctrl, vhz_ctrl_values(ctrl.inner_ctrl))
    return system_values(ctrl, vector_ctrl_values(ctrl.inner_ctrl))


def vector_ctrl_values(vector_ctrl: Any) -> dict[str, Any]:
    """
    Get the arguments of the vector controller. The initial speed estimate `w_M` is
    added to those of the observer, and `discrete` to those of the current controller,
    1 being `DiscreteCurrentController`.
    """
    values = {"par": arguments(vector_ctrl.par, *PAR_FIELDS)}
    gen, observer = vector_ctrl.reference_gen, vector_ctrl.observer
    if isinstance(vector_ctrl, CurrentVectorController):
        law = vector_ctrl.current_ctrl
        values["reference_gen"] = arguments(
            gen, "psi_s_nom", "i_s_max", "w_s_nom", "k_u", "k_fw"
        )
        values["current_ctrl"] = {
            **arguments(law, "alpha_c"),
            "alpha_i": law.alpha_i if isinstance(law, CurrentController) else None,
            "discrete": int(isinstance(law, DiscreteCurrentController)),
        }
    else:
        law = vector_ctrl.flux_torque_ctrl
        values["reference_gen"] = _flux_reference_gen_values(gen)
        values["flux_torque_ctrl"] = arguments(law, "alpha_tau", "alpha_psi", "alpha_i")
    values["observer"] = {
        "sensorless": int(observer.sensorless),
        **arguments(observer, "alpha_o", "J"),
        "w_M": float(observer.w_M),
    }
    return values | {"T_s": vector_ctrl.T_s}


def vhz_ctrl_values(vhz: Any) -> dict[str, Any]:
    """Get the arguments of the observer-based or open-loop V/Hz controller."""
    if isinstance(vhz, OpenLoopVHzController):
        u_0, k = vhz_curve(vhz)
        curve = {"u_0": [u_0.real, u_0.imag], "k": [k.real, k.imag]}
        return {"n_p": vhz.n_p, "u_s_ref": curve, "T_s": vhz.T_s}
    return {
        "par": arguments(vhz.par, *PAR_FIELDS),
        "reference_gen": _flux_reference_gen_values(vhz.reference_gen),
        **arguments(vhz, "alpha_tau", "alpha_psi", "alpha_f", "T_s"),
    }


def _flux_reference_gen_values(gen: Any) -> dict[str, Any]:
    """Get the arguments of the reference generator of the flux and the torque."""
    return arguments(gen, "psi_s_nom", "i_s_max", "tau_M_max", "k_u", "k_b")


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
    (`VectorControlSystem`), whose inputs are `enable` (the gate enable of `ctrl`),
    the speed reference, the phase currents, the DC-bus voltage, and the rotor speed,
    or observer-based or open-loop V/Hz control (`VHzControlSystem`) without the rotor
    speed.

    """
    path = Path(path)
    check_supported(mdl, ctrl, front)
    block = control_block(ctrl)
    init = init_script(
        export_plant_variables(mdl, front), export_values(ctrl), INIT_COMMENT
    )
    T_s = sampling_period(block)
    inner_ctrl = cast(Any, ctrl.inner_ctrl)
    ref, mech_signal = drive_references(mdl, ctrl, inner_ctrl.T_s)
    sch = _Schematic()
    sources: list[tuple[str, StepSignal | float | str]] = [
        (ENABLE, gate_enable(ctrl, inner_ctrl.T_s)),
        ("tau_M_ref" if torque_control(ctrl) else "w_M_ref", ref),
        ("i_s_abc", _probe("Machine", MACHINE_PROBES[:1])),
        ("u_dc meas", _probe("u_dc", ["Measured voltage"])),
    ]
    # The measured speed comes from the speed sensor of the system model. Without the
    # sensor, the input of the sensorless control system is not connected.
    if not isinstance(ctrl, VHzControlSystem) and mdl.sensors.w_M is not None:
        sources += [("w_M", _probe("Machine", MACHINE_PROBES[1:2]))]
    y_sources = _add_control_system(sch, block, sources, VALUES, library)
    _add_delay(sch, T_s, block)
    _add_converter_and_dc_bus(sch, T_s, mdl, front)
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
    return simulate_plecs(path, t_eval, MDL_OUTPUTS, control_block(ctrl).signals)
