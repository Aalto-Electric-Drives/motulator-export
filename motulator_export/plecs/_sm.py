"""
Export synchronous machine drives to PLECS.

This module converts a motulator synchronous machine drive (a continuous-time system
model and a discrete-time control system) into a PLECS Standalone model. The control
system is a masked subsystem, in which each class of motulator is a block with a
mask of its arguments, in the hierarchy of motulator (see `_sm_control`). The blocks
are C-Script blocks, which include the C port of the motulator control algorithms in
the `c` directory. The derived quantities (e.g., the gains and the lookup tables of
the reference generator) are computed by the C code at the start of the simulation,
as in motulator. The parameters are defined in the initialization commands of the
PLECS model: the system model, and the parts of the control system as structs
(vector_ctrl, speed_ctrl, and pwm, or vhz_ctrl, slew_rate, and pwm), nested as the
classes of motulator.

Currently supported:

- Synchronous machine: `SynchronousMachinePars` (the PLECS permanent-magnet
  synchronous machine is used) or `SpatialSaturatedSynchronousMachinePars` with a
  GradNet current map with spatial harmonics (a subsystem that looks like the PLECS
  machine: a C-Script block computes the currents and the torque, which are
  injected with controlled current and torque sources)
- Mechanical system (`MechanicalSystem` without friction), with PLECS blocks
- Converter: carrier comparison (`CarrierComparison` of the converter) with the
  Symmetrical PWM block and the IGBT converter of PLECS with ideal IGBTs and diodes.
  The DC bus is stiff (`VoltageSourceConverter` without a DC-bus model) or
  capacitive (`DCBus`). The DC-bus model feeds only the converter of the drive,
  without an external DC current, and the capacitor voltage starts from the state
  of the model. The computational delay of one sampling period is a PLECS Delay
  block. The duty ratios are updated twice per carrier period, or once
  (`single_update=True` of the modulator). The dead time and the threshold voltage
  (`t_d` of the modulator and `u_th` with `sign=np.sign`) are modeled as in
  `motulator_export.plecs._im`.
- Flux-vector control (`FluxVectorController` with `ReferenceGenerator`,
  `FluxTorqueController`, and `SpeedFluxObserver`) in the sensorless or sensored mode,
  with `SynchronousMachinePars` or `SaturatedSynchronousMachinePars` (GradNet flux
  map), and a speed controller (`SpeedController`) in `VectorControlSystem`, with
  the compensation of the dead time and the threshold voltage in the PWM as in
  `motulator_export.plecs._im`
- Current-vector control (`CurrentVectorController` with `CurrentController` or
  `DiscreteCurrentController`) with a speed controller in `VectorControlSystem`, with
  the reference generator, the machine models of the control system, and the observer
  of flux-vector control (see `_sm_cvc_control`)
- Observer-based V/Hz control (`ObserverBasedVHzController`) in `VHzControlSystem`,
  with the same machine models of the control system and observer gains as in
  flux-vector control (see `_sm_vhz_control`)
- Gate blocking (`set_enable`): the input `enable` of the control system, which
  then runs in standby, and the gates of the IGBT converter blocked (not with the
  GradNet machine model, whose controlled current sources would toggle the diodes
  of a blocked leg)

The PLECS model can be simulated from Python via the XML-RPC interface of PLECS
Standalone (enable it in Preferences > General > RPC interface).

"""

from collections.abc import Callable
from pathlib import Path
from typing import Any, cast

import motulator.drive.gradnet as gn
import numpy as np
from motulator.drive.control._sm_observers import zero_k_f
from motulator.drive.control.sm import (
    CurrentController,
    CurrentVectorController,
    DiscreteCurrentController,
    FluxTorqueController,
    FluxVectorController,
    ObserverBasedVHzController,
    ReferenceGenerator,
    SaturatedSynchronousMachinePars,
    SpeedFluxObserver,
    SynchronousMachinePars,
    VectorControlSystem,
    VHzControlSystem,
)
from motulator.drive.model import (
    Drive,
    SpatialSaturatedSynchronousMachinePars,
    SynchronousMachine,
)
from motulator.grid.model import GridConverterSystem

from motulator_export._common import (
    StepSignal,
    check_mechanical_sensor,
    check_parts,
    gate_enable,
)
from motulator_export.plecs._common import (
    C_DIR,
    C_GRADNET_PARAMS,
    C_PARAMS,
    ENABLE,
    GRADNET_FIELDS,
    GRADNET_MAX_EMBED_DIM,
    GRADNET_MAX_IN_DIM,
    MACH,
    SRC,
    ControlBlock,
    _add_control_system,
    _add_delay,
    _add_reference,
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
from motulator_export.plecs._rpc import simulate_plecs
from motulator_export.plecs._schematic import (
    Tap,
    _cscript,
    _inner_schematic,
    _mask,
    _mask_probes,
    _probe,
    _Schematic,
    _terminals,
)
from motulator_export.plecs._sm_control import FVC_BLOCK, FVC_TORQUE_BLOCK
from motulator_export.plecs._sm_cvc_control import CVC_BLOCK, CVC_TORQUE_BLOCK
from motulator_export.plecs._sm_vhz_control import VHZ_BLOCK

__all__ = ["simulate", "write_model"]


# %%
def fit_speed_dependent_gain(k: Callable[[float], float], name: str) -> list[float]:
    """Express the gain as k(w_m) = k0 + k1*abs(w_m), checking the form."""
    k0 = float(k(0.0))
    k1 = float(f"{(float(k(100.0)) - k0) / 100.0:.14g}")  # Without rounding errors
    for w_m in (-300.0, -50.0, 50.0, 300.0, 1e3):
        if not np.isclose(float(k(w_m)), k0 + k1 * abs(w_m), rtol=1e-12, atol=1e-12):
            raise NotImplementedError(f"Only gains k0 + k1*abs(w_m) supported: {name}")
    return [k0, k1]


def export_gradnet(net_map: Any) -> dict[str, Any]:
    """
    Get the parameters of a GradNet map (`FluxMap` or `CurrentMap`) for the C port.

    Single-module GradNets with the PNormGradient or Softmax activations are
    supported, including the current map with spatial harmonics
    (`CurrentMapWithHarmonics`). The network must fit in the arrays of the C port
    (`GRADNET_MAX_IN_DIM` and `GRADNET_MAX_EMBED_DIM` in `c/gradnet.h`). Subclasses
    are not supported, since they could override the evaluation of the map.

    """
    maps = (gn.FluxMap, gn.CurrentMap, gn.CurrentMapWithHarmonics)
    if type(net_map) not in maps or type(net_map.fcn) is not gn.GradNetFunction:
        raise NotImplementedError("Only the GradNet maps of motulator supported")
    fcn = net_map.fcn
    num_modules, embed_dim, in_dim = fcn.W.shape
    if num_modules != 1 or in_dim not in (2, 4):
        raise NotImplementedError(
            "Only single-module GradNets with 2D or 4D inputs supported"
        )
    if in_dim > GRADNET_MAX_IN_DIM or embed_dim > GRADNET_MAX_EMBED_DIM:
        raise NotImplementedError(
            f"GradNet too large for the C port: embed_dim={embed_dim} (at most "
            f"{GRADNET_MAX_EMBED_DIM}), in_dim={in_dim} (at most "
            f"{GRADNET_MAX_IN_DIM})"
        )
    activations = {"PNormGradient": 1, "Softmax": 2}  # GradNetActivation in C
    if fcn.activation not in activations:
        raise NotImplementedError(f"Activation not supported: {fcn.activation}")
    return {
        "in_dim": in_dim,
        "mu_dim": fcn.mu_log.size,
        "k": net_map.k if isinstance(net_map, gn.CurrentMapWithHarmonics) else 0,
        "W": fcn.W[0],  # (embed_dim, in_dim)
        "b": fcn.b[0],
        "mu_log": fcn.mu_log,
        "bias": fcn.bias,
        "activation": activations[fcn.activation],
        "beta_log": float(fcn.beta_log[0]),
        "p": fcn.p,
        "in_base": float(net_map.in_base),
        "out_base": float(net_map.out_base),
    }


def has_gradnet_plant(mdl: Drive) -> bool:
    """Whether the machine model is a GradNet current map with spatial harmonics."""
    return isinstance(mdl.machine.par, SpatialSaturatedSynchronousMachinePars)


def check_supported(
    mdl: Drive,
    ctrl: VectorControlSystem | VHzControlSystem,
    front: GridConverterSystem | None = None,
) -> None:
    """
    Raise an error if the drive system, fed from the diode bridge `front` if given,
    is not supported.
    """
    # System model, not with subclasses of the parameters, which could override the
    # magnetic map, whose formulas are exported
    par = mdl.machine.par
    if type(mdl.machine) is not SynchronousMachine or type(par) not in (
        SynchronousMachinePars,
        SpatialSaturatedSynchronousMachinePars,
    ):
        raise NotImplementedError(
            "Only SynchronousMachinePars and SpatialSaturatedSynchronousMachinePars "
            "supported"
        )
    if isinstance(par, SpatialSaturatedSynchronousMachinePars):
        export_gradnet(par.magnetic_map_fcn)  # Raises if not supported
        # The controlled current sources of the machine model would toggle the
        # diodes of a blocked leg at the zero crossings of its current
        if gate_enable(ctrl) != 1:
            raise NotImplementedError(
                "Gate blocking (set_enable) not supported with the GradNet machine "
                "model"
            )
    if par.G_c != 0:
        raise NotImplementedError("Core losses not supported")
    _check_supported_plant(mdl, front)
    _check_supported_control(ctrl)
    check_mechanical_sensor(mdl, ctrl)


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
    the reference generator with the lookup tables, an observer without the PM-flux
    estimation and with the gain `k_o` of the form k0 + k1*abs(w_m), and the machine
    models of `_check_supported_par`.
    """
    if type(vector_ctrl) is FluxVectorController:
        law = {"flux_torque_ctrl": (FluxTorqueController,)}
    elif type(vector_ctrl) is CurrentVectorController:
        law = {"current_ctrl": (CurrentController, DiscreteCurrentController)}
    else:
        raise NotImplementedError(
            "Only FluxVectorController and CurrentVectorController supported"
        )
    check_parts(
        vector_ctrl,
        reference_gen=(ReferenceGenerator,),
        observer=(SpeedFluxObserver,),
        **law,
    )
    observer = cast(SpeedFluxObserver, vector_ctrl.observer)
    if observer.k_f is not zero_k_f:
        raise NotImplementedError("Only k_f=None supported")
    fit_speed_dependent_gain(observer.k_o, "k_o")  # Raises if not supported
    _check_supported_par(vector_ctrl.par)


def check_supported_vhz_ctrl(vhz: Any) -> None:
    """
    Raise an error if the V/Hz controller is not supported: the reference generator,
    the observer gain `k_o`, and the machine models as in vector control.
    """
    if type(vhz) is not ObserverBasedVHzController:
        raise NotImplementedError("Only ObserverBasedVHzController supported")
    check_parts(vhz, reference_gen=(ReferenceGenerator,))
    fit_speed_dependent_gain(vhz.k_o, "k_o")  # Raises if not supported
    _check_supported_par(vhz.par)


def _check_supported_par(par: Any) -> None:
    """
    Raise an error if the machine model of the control system is not supported:
    constant inductances or a GradNet flux map. Subclasses are not supported, since
    they could override the flux map, whose formulas are exported.
    """
    if type(par) is SaturatedSynchronousMachinePars:
        if par.psi_s_dq_fcn is None:
            raise NotImplementedError("A flux map (psi_s_dq_fcn) is required")
        export_gradnet(par.psi_s_dq_fcn)  # Raises if not supported
    elif type(par) is not SynchronousMachinePars:
        raise NotImplementedError("Machine model of the control system not supported")


def control_block(ctrl: VectorControlSystem | VHzControlSystem) -> ControlBlock:
    """
    Control-system block of flux-vector control, current-vector control (also in
    the torque-control mode), or V/Hz control.
    """
    if isinstance(ctrl, VHzControlSystem):
        return VHZ_BLOCK
    torque = torque_control(ctrl)
    if isinstance(ctrl.inner_ctrl, CurrentVectorController):
        return CVC_TORQUE_BLOCK if torque else CVC_BLOCK
    return FVC_TORQUE_BLOCK if torque else FVC_BLOCK


def export_values(ctrl: VectorControlSystem | VHzControlSystem) -> dict[str, Any]:
    """
    Get the arguments of the control system, nested as in motulator (see
    `_control.init_script`).
    """
    if isinstance(ctrl, VHzControlSystem):
        vhz = cast(ObserverBasedVHzController, ctrl.inner_ctrl)
        return system_values(ctrl, vhz_ctrl_values(vhz))
    return system_values(ctrl, vector_ctrl_values(ctrl.inner_ctrl))


def vector_ctrl_values(vector_ctrl: Any) -> dict[str, Any]:
    """
    Get the arguments of the vector controller. The initial speed estimate `w_M` is
    added to those of the observer, and `discrete` to those of the current controller,
    1 being `DiscreteCurrentController`.
    """
    observer = vector_ctrl.observer
    values = {
        "par": par_values(vector_ctrl.par),
        "reference_gen": _reference_gen_values(vector_ctrl.reference_gen),
    }
    if isinstance(vector_ctrl, CurrentVectorController):
        law = vector_ctrl.current_ctrl
        values["reference_gen"] |= arguments(vector_ctrl.reference_gen, "alpha_ref")
        values["current_ctrl"] = {
            **arguments(law, "alpha_c"),
            "alpha_i": law.alpha_i if isinstance(law, CurrentController) else None,
            "discrete": int(isinstance(law, DiscreteCurrentController)),
        }
    else:
        law = vector_ctrl.flux_torque_ctrl
        values["flux_torque_ctrl"] = arguments(law, "alpha_tau", "alpha_psi", "alpha_i")
    values["observer"] = {
        "sensorless": int(observer.sensorless),
        "alpha_o": observer.alpha_o,
        "k_o": fit_speed_dependent_gain(observer.k_o, "k_o"),
        **arguments(observer, "c_q", "J"),
        "w_M": float(observer.w_M),
    }
    return values | {"T_s": vector_ctrl.T_s}


def vhz_ctrl_values(vhz: Any) -> dict[str, Any]:
    """Get the arguments of the V/Hz controller."""
    return {
        "par": par_values(vhz.par),
        "reference_gen": _reference_gen_values(vhz.reference_gen),
        **arguments(vhz, "alpha_tau", "alpha_psi", "alpha_f", "alpha_o"),
        "k_o": fit_speed_dependent_gain(vhz.k_o, "k_o"),
        "T_s": vhz.T_s,
    }


def _reference_gen_values(gen: Any) -> dict[str, Any]:
    """Get the arguments of the reference generator of the flux and the torque."""
    return arguments(gen, "i_s_max", "psi_s_min", "psi_s_max", "k_u", "k_mtpv")


def par_values(par: Any) -> dict[str, Any]:
    """Get the machine model of the control system, with the GradNet flux map if any."""
    if isinstance(par, SaturatedSynchronousMachinePars):
        flux_map = export_gradnet(par.psi_s_dq_fcn)
        return {
            **arguments(par, "n_p", "R_s"),
            "psi_s_dq_fcn": {f: flux_map[f] for f in GRADNET_FIELDS},
        }
    return arguments(par, "n_p", "R_s", "L_d", "L_q", "psi_f")


def export_plant_variables(
    mdl: Drive, front: GridConverterSystem | None = None
) -> list[tuple[str, Any]]:
    """Get the workspace variables of the system model."""
    variables: list[tuple[str, Any]] = []
    if has_gradnet_plant(mdl):
        par = cast(SpatialSaturatedSynchronousMachinePars, mdl.machine.par)
        g = export_gradnet(par.magnetic_map_fcn)
        variables += [("machine.n_p", par.n_p), ("machine.R_s", par.R_s)]
        variables += [("machine.k", g["k"])]
        variables += [(f"machine.current_map.{f}", g[f]) for f in GRADNET_FIELDS]
    else:
        par = cast(SynchronousMachinePars, mdl.machine.par)
        variables += [
            ("machine.n_p", par.n_p),
            ("machine.R_s", par.R_s),
            ("machine.L_d", par.L_d),
            ("machine.L_q", par.L_q),
            ("machine.psi_f", par.psi_f),
        ]
    return variables + mechanics_and_converter_variables(mdl, front)


def machine_cscript_code() -> dict[str, str]:
    """Generate the code sections of the C-Script block of the GradNet machine."""
    declarations = (
        "/* Generated by motulator_export.plecs._sm. The magnetic model is in the\n"
        " * included C files. The parameters come from the initialization\n"
        " * commands. */\n"
        f'#include "{C_DIR}/common.c"\n'
        f'#include "{C_DIR}/gradnet.c"\n'
        f'#include "{C_DIR}/sm_machine.c"\n'
        "\n" + C_PARAMS + "\n" + C_GRADNET_PARAMS + "\n"
        "static SpatialSaturatedSynchronousMachinePars par;\n"
        "\n"
        "/* Stator flux linkage in rotor coordinates */\n"
        "#define PSI_D ContState(0)\n"
        "#define PSI_Q ContState(1)\n"
    )
    start = (
        "GradNet current_map;\n"
        "CHECK_GRADNET(3);\n"
        "READ_GRADNET(current_map, 3);\n"
        "par = spatial_saturated_synchronous_machine_pars(\n"
        "    P(0, 0), P(1, 0), &current_map, (int)P(2, 0));\n"
        "if (isnan(par.psi_f)) {\n"
        '    SetErrorMessage("The PM-flux linkage cannot be solved from the current "\n'
        '                    "map.");\n'
        "    return;\n"
        "}\n"
        "PSI_D = par.psi_f; /* Initial states as in motulator */\n"
        "PSI_Q = 0.0;\n"
    )
    output = (
        "/* Inputs: voltages -u_ac and -u_bc, rotor angle, and rotor speed */\n"
        "double theta_M = InputSignal(1, 0), w_M = InputSignal(2, 0);\n"
        "double complex i_s_dq;\n"
        "double tau_M;\n"
        "double theta_m = par.n_p * theta_M;\n"
        "machine_magnetic_map(&par, PSI_D + I * PSI_Q, theta_m, &i_s_dq, &tau_M);\n"
        "double i_s_abc[3];\n"
        "complex2abc(i_s_dq * cexp(I * theta_m), i_s_abc);\n"
        "/* Phase currents a and b to the current sources, phase c is the return */\n"
        "OutputSignal(0, 0) = i_s_abc[0];\n"
        "OutputSignal(0, 1) = i_s_abc[1];\n"
        "for (int k = 0; k < 3; k++) {\n"
        "    OutputSignal(1, k) = i_s_abc[k];\n"
        "}\n"
        "OutputSignal(2, 0) = tau_M;\n"
        "OutputSignal(3, 0) = w_M;\n"
        "OutputSignal(4, 0) = theta_M;\n"
    )
    derivative = (
        "/* Stator voltage from the line voltages u_ac and u_bc, which are the\n"
        " * negated voltages of the current sources (zero sequence is irrelevant) */\n"
        "double complex u_s_ab =\n"
        "    -2.0 / 3.0 * (InputSignal(0, 0) + cexp(I * 2.0 * M_PI / 3.0) * "
        "InputSignal(0, 1));\n"
        "double complex d_psi_s_dq = machine_flux_rhs(\n"
        "    &par, u_s_ab, PSI_D + I * PSI_Q, InputSignal(1, 0), InputSignal(2, 0));\n"
        "ContDeriv(0) = creal(d_psi_s_dq);\n"
        "ContDeriv(1) = cimag(d_psi_s_dq);\n"
    )
    return {
        "Declarations": declarations,
        "StartFcn": start,
        "OutputFcn": output,
        "DerivativeFcn": derivative,
    }


# Icon of the PLECS permanent-magnet synchronous machine, and the terminals (phases
# a, b, and c, and the rotational flange)
PMSM_ICON = (
    "Icon:circle(0, 0, 25)\n"
    "Icon:line({-25, -23}, {10, 10})\n"
    "Icon:line({-25, -23}, {-10, -10})\n"
    "Icon:line({-18, -25, -25, 25, 25, 18}, {18, 25, 35, 35, 25, 18})\n"
    "Icon:circle(-26.5, -13.5, .5)\n"
    "Icon:line({-5, -5, 5, 5, -5, -5, 5}, {-8, -14, -14, 14, 14, -8, -8})"
)


def _add_pmsm(sch: _Schematic, J: str = "mechanics.J") -> None:
    """
    Add the PLECS permanent-magnet synchronous machine (including the inertia J, see
    EXTERNAL_SPEED_J).
    """
    machine = {
        "configuration": "2",
        "R": "machine.R_s",
        "L": "[machine.L_d machine.L_q]",
        "phi": "machine.psi_f",
        "J": J,
        "F": "0",
        "p": "machine.n_p",
        "wm0": "mechanics.w_M0",
        "thm0": "mechanics.theta_M0",
        "is0": "[0 0]",
    }
    sch.component(
        "Reference",
        "Machine",
        MACH,
        machine,
        direction="up",
        label="east",
        src_component="Components/Electrical/Machines/Perm.-Magnet SM",
        extra=MACHINE_FRAME,
        trailer=_terminals(MACHINE_TERMINALS),
    )


# Name of the machine with a GradNet current map in the library
GRADNET_MACHINE = "SynchronousMachine (GradNet)"


def gradnet_machine() -> tuple[str, str]:
    """
    Mask and contents of the subsystem of the machine with a GradNet current map.

    The subsystem looks like the PLECS permanent-magnet synchronous machine. Inside,
    a C-Script block computes the phase currents and the torque from the flux
    linkage (its state), the rotor angle, and the speed. The currents are injected
    with controlled current sources, and the torque acts on the rotational flange.

    """
    sub = _Schematic()
    for k, ph in enumerate("abc"):
        sub.component("Port", ph, (40, 60 + 40 * k), {"Index": str(k + 1)})
    # Current sources of phases a and b, returning via phase c
    for ph, x, y in (("b", 200, 100), ("a", 280, 60)):
        sub.component("CurrentSource", f"i_{ph}", (x, 140), SRC, direction="up")
        sub.wire((ph, 1), (f"i_{ph}", 1), [(x, y)])
    taps: list[Tap] = [([(140, 140), (140, 200), (200, 200)], [(("i_b", 2), [])])]
    sub.bus(("c", 1), "Wire", taps + [([(280, 200)], [(("i_a", 2), [])])])
    # Magnetic model: the inputs are the phase voltages of the sources (probe) and the
    # rotor angle and speed, and the outputs the currents and the torque
    parameters = ["machine.n_p", "machine.R_s", "machine.k"]
    parameters += [f"machine.current_map.{f}" for f in GRADNET_FIELDS]
    cscript = _cscript(
        machine_cscript_code(),
        "[2 1 1]",
        "[2 3 1 1 1]",
        ", ".join(parameters),
        "0",
        num_cont_states=2,
        feedthrough="[0 1 1]",
    )
    sub.component(
        "CScript",
        "C-Script",
        (480, 160),
        cscript,
        direction="up",
        extra="      Frame         [-50, -40; 50, 40]\n",
    )
    probes = "".join(_probe(f"i_{ph}", ["Source voltage"], "Machine") for ph in "ab")
    sub.component("PlecsProbe", "u", (360, 150), extra=probes)
    sub.signal(("u", 1), ("C-Script", 1))
    sub.component("SignalDemux", "Demux", (500, 40), {"Width": "[1 1]"}, show=False)
    sub.signal(("C-Script", 4), ("Demux", 1), [(550, 140), (550, 40)])
    sub.signal(("Demux", 2), ("i_a", 3), [(305, 35)])
    sub.signal(("Demux", 3), ("i_b", 3), [(225, 45)])
    # Mechanics: the torque source and the sensors on the flange
    sub.component("RotationalPort", "flange", (780, 300), {"Index": "4"}, flipped=True)
    sub.component(
        "ControlledTorque",
        "Torque",
        (600, 230),
        {"SecondFlange": "2", "StateSpaceInlining": "2"},
        direction="left",
        label="north",
    )
    sub.component(
        "RotationalReference", "Frame", (605, 190), direction="left", show=False
    )
    sensor = {"SecondFlange": "1"}
    sub.component("RotationalSpeedSensor", "w_M", (660, 230), sensor, direction="left")
    sensor = {"SecondFlange": "1", "theta0": "mechanics.theta_M0"}
    sub.component("AngleSensor", "theta_M", (720, 230), sensor, direction="left")
    taps = [([(720, 300)], [(("theta_M", 1), [])]), ([(660, 300)], [(("w_M", 1), [])])]
    sub.bus(("flange", 1), "Rotational", taps + [([(600, 300)], [(("Torque", 1), [])])])
    sub.connect(("Frame", 1), ("Torque", 3), "Rotational")
    sub.signal(("C-Script", 6), ("Torque", 2), [(560, 160), (560, 230)])
    sub.signal(
        ("theta_M", 2),
        ("C-Script", 2),
        [(690, 230), (690, 290), (395, 290), (395, 160)],
    )
    sub.signal(
        ("w_M", 2), ("C-Script", 3), [(630, 230), (630, 280), (405, 280), (405, 170)]
    )
    header = MACHINE_FRAME + _mask(
        "GradNet synchronous machine (motulator)",
        "Synchronous machine with a GradNet current map with spatial harmonics, "
        "corresponding to SpatialSaturatedSynchronousMachinePars in motulator. The "
        "stator flux linkage in rotor coordinates is the state variable. The "
        "parameters are in the variable 'machine' of the initialization commands.",
        PMSM_ICON,
    )
    probes_out = [
        ("Stator phase currents", "C-Script", "Output 2"),
        ("Rotational speed", "C-Script", "Output 4"),
        ("Rotor position", "C-Script", "Output 5"),
        ("Electrical torque", "C-Script", "Output 3"),
    ]
    trailer = (
        _terminals(MACHINE_TERMINALS)
        + _inner_schematic(sub, (820, 360))
        + _mask_probes(probes_out)
    )
    return header, trailer


def _add_gradnet_machine(sch: _Schematic, library: bool) -> None:
    """Add the machine with a GradNet current map (`gradnet_machine`)."""
    if library:
        terminals = _terminals(MACHINE_TERMINALS)
        _add_reference(
            sch,
            GRADNET_MACHINE,
            "Machine",
            MACH,
            MACHINE_FRAME,
            terminals,
            label="east",
        )
        return
    header, trailer = gradnet_machine()
    sch.component(
        "Subsystem",
        "Machine",
        MACH,
        direction="up",
        label="east",
        extra=header,
        trailer=trailer,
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
    Write a PLECS model of the synchronous machine drive, see `plecs.write_model`.

    The control system is flux-vector or current-vector control
    (`VectorControlSystem`), whose inputs are `enable` (the gate enable of `ctrl`),
    the speed reference, the phase currents, the DC-bus voltage, and the rotor angle,
    or observer-based V/Hz control (`VHzControlSystem`) without the rotor angle.

    """
    path = Path(path)
    check_supported(mdl, ctrl, front)
    inner_ctrl = cast(Any, ctrl.inner_ctrl)
    ref, mech_signal = drive_references(mdl, ctrl, inner_ctrl.T_s)
    init = init_script(
        export_plant_variables(mdl, front), export_values(ctrl), INIT_COMMENT
    )
    block = control_block(ctrl)
    T_s = sampling_period(block)
    sch = _Schematic()
    gradnet_plant = has_gradnet_plant(mdl)
    sources: list[tuple[str, StepSignal | float | str]] = [
        (ENABLE, gate_enable(ctrl, inner_ctrl.T_s)),
        ("tau_M_ref" if torque_control(ctrl) else "w_M_ref", ref),
        ("i_s_abc", _probe("Machine", MACHINE_PROBES[:1])),
        ("u_dc meas", _probe("u_dc", ["Measured voltage"])),
    ]
    # The measured angle comes from the position sensor of the system model. Without
    # the sensor, the input of the sensorless control system is not connected.
    if not isinstance(ctrl, VHzControlSystem) and mdl.sensors.theta_M is not None:
        sources += [("theta_M", _probe("Machine", MACHINE_PROBES[2:3]))]
    y_sources = _add_control_system(sch, block, sources, VALUES, library)
    _add_delay(sch, T_s, block)
    _add_converter_and_dc_bus(sch, T_s, mdl, front)
    external = external_speed(mdl)
    if gradnet_plant:
        _add_gradnet_machine(sch, library)
    else:
        _add_pmsm(sch, EXTERNAL_SPEED_J if external else "mechanics.J")
    _add_phase_lines(sch)
    _add_mechanics(sch, mech_signal, inertia=gradnet_plant, external=external)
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
    Simulate the PLECS model of a synchronous machine drive, see `plecs.simulate`.
    The control system `ctrl` defines the monitored signals.
    """
    return simulate_plecs(path, t_eval, MDL_OUTPUTS, control_block(ctrl).signals)
