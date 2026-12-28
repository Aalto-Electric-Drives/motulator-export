"""
MATLAB scripts that build the Simulink models of motulator systems.

A script builds the system with the MATLAB classes of motulator (the package
`+motulator` of this folder), as a motulator script does, and the Simulink model
(`Simulation.build`). The arguments are written only where they differ from the
defaults of the classes, which are those of motulator. The references are the constants
or the step signals of the motulator objects.

"""

import inspect
import os
from collections.abc import Sequence
from math import isinf
from pathlib import Path
from typing import Any, cast

import numpy as np
from motulator.common.control import PWM
from motulator.common.utils import wrap
from motulator.drive.control import im as im_control
from motulator.drive.control._sm_observers import default_sensorless_k_o
from motulator.drive.control.im import (
    InductionMachineInvGammaPars,
    InductionMachinePars,
    OpenLoopVHzController,
)
from motulator.drive.control.sm import (
    SpeedController,
    SpeedFluxObserver,
    VectorControlSystem,
    VHzControlSystem,
)
from motulator.drive.model import (
    Drive,
    ExternalRotorSpeed,
    InductionMachine,
    MechanicalSystem,
    SpatialSaturatedSynchronousMachinePars,
)
from motulator.grid import control as grid_control
from motulator.grid import model as grid_model
from motulator.grid.control import (
    GridConverterControlSystem,
    ObserverBasedGridFormingController,
)
from motulator.grid.model import GridConverterSystem, LCLFilter, ThreePhaseSource

from motulator_export._common import StepSignal, reference, system_type
from motulator_export.plecs import _grid, _im, _sm
from motulator_export.plecs._common import GRADNET_FIELDS, _fmt_mask
from motulator_export.plecs._control import arguments, assign
from motulator_export.plecs._drive import torque_control
from motulator_export.plecs._im_control import PAR_FIELDS as IM_PAR_FIELDS

SIMULINK = Path(__file__).parent

# Packages of the classes of the scripts of the system types, as in motulator
IMPORTS = {
    "sm": ["drive.model", "drive.control.sm", "drive.utils"],
    "im": ["drive.model", "drive.control.im", "drive.utils"],
    "grid": ["grid.model", "grid.control", "grid.utils"],
}


# %%
# MATLAB code
def _value(v: Any) -> str:  # noqa: PLR0911
    """MATLAB literal of an argument."""
    if v is None:
        return "[]"
    if isinstance(v, (bool, np.bool_)):
        return "true" if v else "false"
    if isinstance(v, StepSignal):
        args = [f"time={_value(v.time)}", f"after={_value(v.after)}"]
        if v.before != 0:
            args.append(f"before={_value(v.before)}")
        return f"StepSignal({', '.join(args)})"
    if isinstance(v, str):
        return "'" + v.replace("'", "''") + "'"
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (complex, np.complexfloating)):
        if v.imag == 0:
            return _value(float(v.real))
        return f"complex({_value(float(v.real))}, {_value(float(v.imag))})"
    if isinstance(v, (float, np.floating)):
        v = float(v)
        if isinf(v):
            return "inf" if v > 0 else "-inf"
        if v.is_integer() and abs(v) < 1e15:
            return str(int(v))
        return _fmt_mask(v)
    if isinstance(v, (Sequence, np.ndarray)):
        return "[" + " ".join(_value(x) for x in np.ravel(np.asarray(v))) + "]"
    raise TypeError(f"No MATLAB literal of {v!r}")


def _equal(a: Any, b: Any) -> bool:
    """Whether an argument equals the default."""
    if a is None or b is None:
        return a is None and b is None
    if isinstance(a, (Sequence, np.ndarray)) or isinstance(b, (Sequence, np.ndarray)):
        return bool(np.array_equal(np.asarray(a), np.asarray(b)))
    return bool(a == b)


def _call(
    cls: str,
    positional: Sequence[str],
    named: Sequence[tuple[str, Any]],
    defaults: dict[str, Any] | None = None,
) -> str:
    """
    Call of the constructor of a class with the positional arguments (MATLAB code)
    and the name-value arguments, those equal to the defaults left out.
    """
    defaults = defaults or {}
    args = [*positional]
    for n, v in named:
        if n in defaults and _equal(v, defaults[n]):
            continue
        value = bool(v) if isinstance(defaults.get(n), bool) else v
        args.append(f"{n}={v if isinstance(v, _Code) else _value(value)}")
    return f"{cls}({', '.join(args)})"


class _Code(str):
    """MATLAB code of an argument (e.g., a call), written as is."""


def _defaults(cls: Any) -> dict[str, Any]:
    """Defaults of the arguments of a motulator class."""
    return {
        n: p.default
        for n, p in inspect.signature(cls).parameters.items()
        if p.default is not inspect.Parameter.empty
    }


def _struct(name: str, fields: dict[str, Any]) -> list[str]:
    """Assignments of the fields of a struct."""
    return [assign(f"{name}.{f}", v).rstrip("\n") for f, v in fields.items()]


# %%
# Parts of the systems
def _pwm(values: dict[str, Any], default_overmodulation: str = "MPE") -> str | None:
    """
    PWM of the control system (the values of `pwm_values`), or None if it is the
    default PWM of the control system, with the overmodulation
    `default_overmodulation`.
    """
    t_d, u_th, i_0 = (values[n] for n in ("t_d", "u_th", "i_0"))
    d_err = None
    if t_d != 0 or u_th != 0:
        d_err = _Code(
            _call(
                "InverterNonlinearity",
                [],
                [("t_d", t_d), ("u_th", u_th), ("i_0", i_0)],
                {"t_d": 0.0, "u_th": 0.0, "i_0": 0.0},
            )
        )
    named = [
        ("overmodulation", values["overmodulation"]),
        ("d_err", d_err),
        ("feedforward", values["feedforward"]),
        ("d_min", values["d_min"]),
        ("single_update", values["single_update"]),
    ]
    defaults = _defaults(PWM)
    if all(_equal(v, defaults[n]) for n, v in named[1:]) and _equal(
        named[0][1], default_overmodulation
    ):
        return None
    return _call("PWM", [], named, defaults)


def _controller(
    var: str,
    ctrl: Any,
    values: dict[str, Any],
    derived: dict[str, Any],
    est: str | None = None,
) -> list[str]:
    """
    The inner controller `var` and its parts, all with the machine model `est` in
    machine drives.

    The arguments `values` are nested as in motulator (see `export_values`), as are
    the defaults `derived` that depend on the machine model or on the other arguments
    (None in the signatures). The control law and the observer are written only if
    they are not the defaults.
    """
    model = [] if est is None else [est]
    optional = _defaults(type(ctrl))
    positional, named = [*model], []
    lines = []
    for name, value in values.items():
        if name == "par":
            continue
        if not isinstance(value, dict):
            named.append((name, value))
            continue
        cls = type(getattr(ctrl, name))
        args = value | {"T_s": values["T_s"]}
        # The other bandwidths of a control law equal its first one by default
        alpha = value.get("alpha_tau", value.get("alpha_c"))
        defaults = _defaults(cls) | {"alpha_psi": alpha, "alpha_i": alpha}
        defaults |= derived.get(name, {})
        names = [n for n in args if n in inspect.signature(cls).parameters]
        part = _call(cls.__name__, model, [(n, args[n]) for n in names], defaults)
        if name not in optional:
            positional.append(name)
        elif part == _call(cls.__name__, model, []) and not value.get("discrete"):
            continue
        else:
            named.append((name, _Code(name)))
        lines.append(f"{name} = {part};")
    call = _call(type(ctrl).__name__, positional, named, optional | derived)
    return [*lines, f"{var} = {call};"]


def _drive_model(mdl: Drive, machine: list[str]) -> list[str]:
    """The system model of a drive, after the lines of the machine."""
    if isinstance(mdl.mechanics, ExternalRotorSpeed):
        w_M = reference(mdl.mechanics.w_M, "external rotor speed")
        arg = "" if _equal(w_M, 0.0) else _value(w_M)
        lines = [*machine, f"mechanics = ExternalRotorSpeed({arg});"]
    else:
        mech = cast(MechanicalSystem, mdl.mechanics)
        lines = [*machine, f"mechanics = MechanicalSystem(J={_value(mech.J)});"]
        w_M0 = float(mech.state.w_M.real)
        if w_M0 != 0:
            lines.append(f"mechanics.state.w_M = {_value(w_M0)};")
    theta_M0 = float(wrap(mdl.mechanics.state.theta_M.real))
    if theta_M0 != 0:
        lines.append(f"mechanics.state.theta_M = {_value(theta_M0)};")
    lines.append(
        f"converter = VoltageSourceConverter(u_dc={_value(mdl.converter.inp.u_dc)});"
    )
    # The speed and position sensors, as in motulator (ideal sensors)
    sensors = [f"{n}=Sensor()" for n in ("w_M", "theta_M") if getattr(mdl.sensors, n)]
    if not sensors:
        return [*lines, "mdl = Drive(machine, mechanics, converter);"]
    return [
        *lines,
        f"sensors = DriveSensors({', '.join(sensors)});",
        "mdl = Drive(machine, mechanics, converter, sensors=sensors);",
    ]


def _drive_references(
    mdl: Drive, ctrl: VectorControlSystem | VHzControlSystem
) -> list[str]:
    """The speed or the torque reference and the load torque of a drive."""
    if torque_control(ctrl):
        tau_M_ref = reference(ctrl.ext_ref.tau_M, "torque reference")
        lines = [f"ctrl.set_torque_ref({_value(tau_M_ref)});"]
    else:
        w_M_ref = reference(ctrl.ext_ref.w_M, "speed reference")
        lines = [f"ctrl.set_speed_ref({_value(w_M_ref)});"]
    if isinstance(mdl.mechanics, ExternalRotorSpeed):
        return lines
    tau_L = reference(cast(MechanicalSystem, mdl.mechanics).inp.tau_L, "load torque")
    if not _equal(tau_L, 0.0):
        lines.append(f"mdl.mechanics.set_external_load_torque({_value(tau_L)});")
    return lines


def _drive_control(
    ctrl: VectorControlSystem | VHzControlSystem,
    values: dict[str, Any],
    derived: dict[str, Any],
    est: str,
) -> list[str]:
    """
    The control system of a drive with the machine model `est`: V/Hz control, or
    vector control (with the initial speed estimate of its observer, if not zero)
    with the speed controller or in the torque-control mode.
    """
    if isinstance(ctrl, VHzControlSystem):
        vhz_ctrl = values["vhz_ctrl"]
        return [
            *_controller("vhz_ctrl", ctrl.inner_ctrl, vhz_ctrl, derived, est),
            _vhz_control_system(values),
        ]
    vector_ctrl = values["vector_ctrl"]
    lines = _controller("vector_ctrl", ctrl.inner_ctrl, vector_ctrl, derived, est)
    w_M = vector_ctrl["observer"]["w_M"]
    if w_M != 0:
        lines.append(f"vector_ctrl.observer.w_M = {_value(w_M)};")
    args = ["vector_ctrl"]
    if not torque_control(ctrl):
        speed_ctrl = _call(
            "SpeedController",
            [],
            list(values["speed_ctrl"].items()),
            _defaults(SpeedController),
        )
        lines.append(f"speed_ctrl = {speed_ctrl};")
        args.append("speed_ctrl")
    return [*lines, _control_system("VectorControlSystem", args, values)]


def _sm_script(
    mdl: Drive, ctrl: VectorControlSystem | VHzControlSystem
) -> tuple[list[str], list[str]]:
    """The system model and the control system of a synchronous machine drive."""
    model: list[str] = []
    plant = None
    if _sm.has_gradnet_plant(mdl):
        par = cast(SpatialSaturatedSynchronousMachinePars, mdl.machine.par)
        g = _sm.export_gradnet(par.magnetic_map_fcn)
        fields = {f: g[f] for f in (*GRADNET_FIELDS, "k")} | {"psi_f": par.psi_f}
        model += [
            "% GradNet current map with spatial harmonics, with their order k and the",
            "% PM-flux linkage psi_f",
            *_struct("current_map", fields),
            f"par = SpatialSaturatedSynchronousMachinePars(n_p={_value(par.n_p)}, "
            f"R_s={_value(par.R_s)}, magnetic_map_fcn=current_map);",
        ]
    else:
        plant = _sm.par_values(mdl.machine.par)
        call = _call("SynchronousMachinePars", [], list(plant.items()))
        model.append(f"par = {call};")
    model = _drive_model(mdl, [*model, "machine = SynchronousMachine(par);"])

    # Control system, with the defaults given by its machine model
    values = _sm.export_values(ctrl)
    inner_ctrl = cast(Any, ctrl.inner_ctrl)
    derived: dict[str, Any] = {"reference_gen": {"psi_s_min": inner_ctrl.par.psi_f}}
    if isinstance(ctrl, VHzControlSystem):
        est_par = values["vhz_ctrl"]["par"]
        derived["k_o"] = _sm.fit_speed_dependent_gain(
            default_sensorless_k_o(inner_ctrl.par), "k_o"
        )
    else:
        est_par = values["vector_ctrl"]["par"]
        obs = inner_ctrl.observer
        default = SpeedFluxObserver(inner_ctrl.par, obs.sensorless, J=obs.J)
        derived["observer"] = {
            "alpha_o": default.alpha_o,
            "k_o": _sm.fit_speed_dependent_gain(default.k_o, "k_o"),
        }
    control: list[str] = []
    est = "par" if est_par == plant else "est_par"
    if "psi_s_dq_fcn" in est_par:
        control += [
            "% GradNet flux map of the control system",
            *_struct("flux_map", est_par["psi_s_dq_fcn"]),
            f"est_par = SaturatedSynchronousMachinePars(n_p={_value(est_par['n_p'])}, "
            f"R_s={_value(est_par['R_s'])}, psi_s_dq_fcn=flux_map);",
        ]
    elif est == "est_par":
        call = _call("SynchronousMachinePars", [], list(est_par.items()))
        control.append(f"est_par = {call};")
    control += _drive_control(ctrl, values, derived, est)
    return model, [*control, *_drive_references(mdl, ctrl)]


def _im_script(
    mdl: Drive, ctrl: VectorControlSystem | VHzControlSystem
) -> tuple[list[str], list[str]]:
    """The system model and the control system of an induction machine drive."""
    im = cast(InductionMachine, mdl.machine)
    # The Γ-model parameters of the model, which the controllers take from par
    if isinstance(im.par, InductionMachinePars):
        gamma = arguments(im.par, *IM_PAR_FIELDS)
        # The rotor resistance of the cage of the model, as in plant_pars
        gamma["R_r"] = float(im.cage.R[0])
        machine = f"par = {_call('InductionMachinePars', [], list(gamma.items()))};"
    else:
        plant = _im.plant_pars(im)
        call = _call("InductionMachineInvGammaPars", [], list(plant.items()))
        machine = f"par = {call};"
        gamma = arguments(
            InductionMachineInvGammaPars(**plant).gamma_pars(), *IM_PAR_FIELDS
        )
    model = _drive_model(mdl, [machine, "machine = InductionMachine(par);"])

    values = _im.export_values(ctrl)
    inner_ctrl = cast(Any, ctrl.inner_ctrl)
    if isinstance(inner_ctrl, OpenLoopVHzController):
        control = _open_loop_vhz_script(inner_ctrl, values)
        return model, [*control, *_drive_references(mdl, ctrl)]
    derived: dict[str, Any] = {}
    if isinstance(ctrl, VHzControlSystem):
        est_par = values["vhz_ctrl"]["par"]
    else:
        est_par = values["vector_ctrl"]["par"]
        obs = inner_ctrl.observer
        default = im_control.SpeedFluxObserver(inner_ctrl.par, obs.sensorless, J=obs.J)
        derived["observer"] = {"alpha_o": default.alpha_o}
    control = []
    est = "par"
    if est_par != gamma:
        call = _call("InductionMachinePars", [], list(est_par.items()))
        control.append(f"est_par = {call};")
        est = "est_par"
    control += _drive_control(ctrl, values, derived, est)
    return model, [*control, *_drive_references(mdl, ctrl)]


def _open_loop_vhz_script(
    vhz: OpenLoopVHzController, values: dict[str, Any]
) -> list[str]:
    """
    The control system with the open-loop V/Hz controller, whose affine V/Hz curve
    (`_im.vhz_curve`) is an anonymous function.
    """
    u_0, k = _im.vhz_curve(vhz)
    curve = f"{_value(k)}*w_s" if u_0 == 0 else f"{_value(u_0)} + {_value(k)}*w_s"
    vhz_ctrl = _call(
        "OpenLoopVHzController",
        [_value(vhz.n_p), f"@(w_s) {curve}"],
        [("T_s", vhz.T_s)],
        _defaults(OpenLoopVHzController),
    )
    return [f"vhz_ctrl = {vhz_ctrl};", _vhz_control_system(values)]


def _grid_script(
    mdl: GridConverterSystem, ctrl: GridConverterControlSystem
) -> tuple[list[str], list[str]]:
    """The system model and the control system of a grid converter system."""
    f = mdl.ac_filter
    if isinstance(f, LCLFilter):
        args = [(n, getattr(f, n)) for n in ("L_fc", "L_fg", "C_f")]
        args.append(("u_f0_ab", complex(f.state.u_f_ab)))
        ac_filter = _call("LCLFilter", [], args, _defaults(grid_model.LCLFilter))
    else:
        args = [(n, getattr(f, n)) for n in ("L_f", "R_f", "L_g")]
        ac_filter = _call("LFilter", [], args, _defaults(grid_model.LFilter))
    src = cast(ThreePhaseSource, mdl.ac_source)
    source = _call(
        "ThreePhaseSource",
        [],
        [("w_g", src.w_g), ("e_g", src.e_g)],
        _defaults(ThreePhaseSource),
    )
    model = [
        f"converter = VoltageSourceConverter(u_dc={_value(mdl.converter.inp.u_dc)});",
        f"ac_filter = {ac_filter};",
        f"ac_source = {source};",
        "mdl = GridConverterSystem(converter, ac_filter, ac_source);",
    ]
    values = _grid.export_values(ctrl)
    inner_ctrl = values["inner_ctrl"]
    ext = ctrl.ext_ref
    refs = [("set_power_ref", reference(ext.p_g, "active power reference"))]
    derived: dict[str, Any] = {}
    if isinstance(ctrl.inner_ctrl, grid_control.CurrentVectorController):
        refs.append(
            ("set_reactive_power_ref", reference(ext.q_g, "reactive power reference"))
        )
    else:
        refs.append(("set_ac_voltage_ref", reference(ext.v_c, "AC voltage reference")))
        i_max, L, R, u_nom, w_nom = (
            inner_ctrl[n] for n in ("i_max", "L", "R", "u_nom", "w_nom")
        )
        default = ObserverBasedGridFormingController(
            i_max, L, R, u_nom, w_nom, alpha_o=inner_ctrl["alpha_o"]
        )
        derived = arguments(default, "R_a", "k_v")
    control = [
        *_controller("inner_ctrl", ctrl.inner_ctrl, inner_ctrl, derived),
        _control_system("GridConverterControlSystem", ["inner_ctrl"], values),
        *(f"ctrl.{setter}({_value(r)});" for setter, r in refs),
    ]
    return model, control


def _control_system(
    cls: str,
    positional: list[str],
    values: dict[str, Any],
    named: Sequence[tuple[str, Any]] = (),
    defaults: dict[str, Any] | None = None,
    overmodulation: str = "MPE",
) -> str:
    """The control system, with its PWM if not the default."""
    pwm = _pwm(values["pwm"], overmodulation)
    args = [*named, *([("pwm", _Code(pwm))] if pwm is not None else [])]
    return f"ctrl = {_call(cls, positional, args, defaults)};"


def _vhz_control_system(values: dict[str, Any]) -> str:
    """The V/Hz control system of the V/Hz controller vhz_ctrl."""
    return _control_system(
        "VHzControlSystem",
        ["vhz_ctrl"],
        values,
        [("slew_rate", values["slew_rate"])],
        _defaults(VHzControlSystem),
        "MME",
    )


# %%
def write_script(
    path: str | Path, mdl: Any, ctrl: Any, t_stop: float, code: str
) -> Path:
    """
    Write the script `build_<model>.m` that builds the Simulink model `path` (.slx)
    of the system, in the folder of the model, and return its path.
    """
    path = Path(path)
    kind = system_type(mdl, ctrl)
    writer = {"sm": _sm_script, "im": _im_script, "grid": _grid_script}[kind]
    model, control = writer(mdl, ctrl)
    try:
        src = Path(os.path.relpath(SIMULINK, path.resolve().parent))
        folder = "fullfile(here, " + ", ".join(_value(p) for p in src.parts) + ")"
    except ValueError:  # Different drives (Windows)
        folder = _value(str(SIMULINK))
    imports = "".join(f"import motulator.{p}.*\n" for p in IMPORTS[kind])
    blocks = (
        "the blocks of the control system are S-functions"
        if code == "c"
        else "the blocks of the control system are MATLAB Function blocks"
    )
    code_arg = "" if code == "c" else ", code='matlab'"
    text = (
        f"% Build the Simulink model {path.stem}.slx in the folder of this script.\n"
        "% Written by motulator_export.simulink from motulator: the system is built\n"
        "% with the MATLAB classes of motulator, as in a motulator script.\n"
        "\n"
        "here = fileparts(mfilename('fullpath'));\n"
        f"addpath({folder});\n" + imports + "\n"
        "%% System model\n" + "".join(f"{line}\n" for line in model) + "\n"
        "%% Control system ([] = None, the default)\n"
        + "".join(f"{line}\n" for line in control)
        + "\n"
        f"%% Simulink model ({blocks})\n"
        "simulation = Simulation(mdl, ctrl);\n"
        f"simulation.build('{path.stem}', t_stop={_value(t_stop)}, folder=here"
        f"{code_arg});\n"
        "% Simulate the model and plot the results:\n"
        "%   res = simulation.simulate();\n"
        "%   res.plot();\n"
    )
    script = path.with_name(f"build_{path.stem}.m")
    script.write_text(text, encoding="utf-8")
    return script
