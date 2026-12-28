"""
Parts shared by the PLECS and Simulink exports and the native simulation: the step
signals, the references and the gate enable read from the motulator objects, the
type of the system and the diode bridge feeding a drive, the checks of the PWM and
the DC bus, the space vectors of the results of `simulate`, and the C sources.

"""

import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, cast

import numpy as np
from motulator.common.control import PWM
from motulator.common.model import (
    CompositeModel,
    DCBus,
    DiodeBridge,
    Model,
    ThreePhaseSource,
    VoltageSourceConverter,
)
from motulator.common.utils import abc2complex, complex2abc, complex2line
from motulator.drive.control import im, sm
from motulator.drive.control.sm import DriveControlSystem, VectorControlSystem
from motulator.drive.model import (
    Drive,
    DriveSensors,
    InductionMachine,
    Sensor,
    SynchronousMachine,
)
from motulator.grid.control import GridConverterControlSystem
from motulator.grid.model import GridConverterSensors, GridConverterSystem, LFilter

# Directory of the C sources (the C port, the C models, and the native libraries)
C_SOURCES = Path(__file__).parent / "c"


def c_define(header: str, name: str) -> int:
    """Value of an integer #define in a C header of `C_SOURCES`."""
    match = re.search(
        rf"^#define {name} (\d+)$", (C_SOURCES / header).read_text(), re.M
    )
    if match is None:
        raise RuntimeError(f"{name} not found in {header}")
    return int(match.group(1))


# %%
@dataclass
class StepSignal:
    """
    Step signal: `before` at first and `after` at `t > time`.

    Several steps are given as sequences: `after[k]` is the value after the step at
    `time[k]`, the times being increasing. The signal is callable, as the reference
    functions of motulator.

    """

    time: float | Sequence[float]
    after: float | Sequence[float]
    before: float = 0.0

    def __post_init__(self) -> None:
        times, afters = np.atleast_1d(self.time), np.atleast_1d(self.after)
        if times.ndim != 1 or times.size == 0 or times.shape != afters.shape:
            raise ValueError("time and after must have the same number of steps")
        if not np.all(np.isfinite([*times, self.before, *afters])):
            raise ValueError("The step times and the levels must be finite")
        if np.any(np.diff(times) < 0):
            raise ValueError("The step times must be increasing")

    def __call__(self, t: Any) -> Any:
        """Value at the time `t` (a float or an array)."""
        levels = [self.before, *np.atleast_1d(self.after)]
        times = np.atleast_1d(self.time)
        return self.before + sum(
            (t > t_k) * (levels[k + 1] - levels[k]) for k, t_k in enumerate(times)
        )


def sampled_step(sig: StepSignal, T_s: float) -> StepSignal:
    """
    Step signal that switches at the same sample as a reference of motulator.

    The controller of motulator evaluates the reference `(t > sig.time)` at its time
    `t`, which is accumulated by adding the sampling period. Due to rounding, the
    switching sample may differ from that of a Step block at `sig.time`. This
    returns a step switching halfway between the samples, as in motulator.

    """
    if not (np.isfinite(T_s) and T_s > 0):
        raise ValueError("The sampling period T_s must be positive and finite")
    times = []
    for time in np.atleast_1d(sig.time):
        if not time <= 1e7 * T_s:  # The samples are counted one by one
            raise ValueError("The step times must be at most 1e7 sampling periods")
        t, k = 0.0, 0
        while not t > time:
            t += T_s  # As in ControlSystem.update of motulator
            k += 1
        times.append((k - 0.5) * T_s)
    time = times[0] if np.isscalar(sig.time) else times
    return StepSignal(time=time, after=sig.after, before=sig.before)


def reference(x: Any, name: str, T_s: float | None = None) -> StepSignal | float:
    """
    Reference signal (or load torque) of the exported model, read from the motulator
    object: a constant or a `StepSignal`, which the model has as a Constant or a Step
    block. A reference of the control system, which evaluates it at its sampling
    instants, is sampled (`sampled_step`) to switch at the same sampling instant as
    in motulator if the sampling period `T_s` is given.
    """
    if x is None:
        raise ValueError(f"The {name} must be set")
    if isinstance(x, StepSignal):
        return sampled_step(x, T_s) if T_s is not None else x
    if isinstance(x, (int, float, np.integer, np.floating)):
        if not np.isfinite(x):
            raise ValueError(f"The {name} must be finite")
        return float(x)
    raise NotImplementedError(
        f"Only a constant {name} or a StepSignal supported (the model has a Constant "
        "or a Step block)"
    )


def gate_enable(
    ctrl: DriveControlSystem | GridConverterControlSystem, T_s: float | None = None
) -> StepSignal | float:
    """
    Get the gate enable of the control system (`ControlSystem.set_enable` of
    motulator), the input enable of the exported control system.

    Only a constant gate enable (True or False, 1 or 0) or a `StepSignal` with the
    levels 0 and 1 is supported. The control system evaluates the gate enable at its
    sampling instants, so a step is sampled (`sampled_step`) to switch at the same
    sampling instant as in motulator, if the sampling period `T_s` is given.

    """
    enable = ctrl._enable
    if isinstance(enable, StepSignal):
        levels = [enable.before, *np.atleast_1d(enable.after)]
        if any(v not in (0, 1) for v in levels):
            raise ValueError("The levels of the gate enable must be 0 or 1")
        return sampled_step(enable, T_s) if T_s is not None else enable
    if isinstance(enable, (bool, np.bool_, int, float)) and enable in (0, 1):
        return float(enable)
    raise NotImplementedError(
        "Only a constant gate enable (set_enable) or a StepSignal of 0 and 1 supported"
    )


# %%
def split_system(mdl: Any, ctrl: Any) -> tuple[Any, Any, GridConverterSystem | None]:
    """
    Split the system into the model and the control system of a drive or a grid
    converter system, and the diode bridge feeding the DC bus of a drive.

    A composite model (`CompositeModel`) is supported as a drive fed from a diode
    bridge: the model of the diode bridge (`GridConverterSystem` with `DiodeBridge`)
    and the drive, in this order, sharing the DC bus, with the control system of the
    drive given by its name, as in the simulation of motulator. Another system is
    returned as such, without a diode bridge (None).
    """
    if not isinstance(mdl, CompositeModel):
        return mdl, ctrl, None
    models = list(mdl.models.items())
    front = models[0][1] if len(models) == 2 else None
    name, drive = models[-1]
    if not (
        type(front) is GridConverterSystem
        and type(front.converter) is DiodeBridge
        and type(drive) is Drive
    ):
        raise NotImplementedError(
            "Only a composite model of a diode bridge (GridConverterSystem with "
            "DiodeBridge) and a drive, in this order, supported"
        )
    if drive.dc_bus is None or front.dc_bus is not drive.dc_bus:
        raise NotImplementedError("The diode bridge must feed the DC bus of the drive")
    if not isinstance(ctrl, Mapping) or ctrl.keys() != {name}:
        raise ValueError(f"The control system of the drive must be given by {name!r}")
    return drive, ctrl[name], front


def system_type(mdl: Any, ctrl: Any) -> str:
    """
    Type of the system: "sm" (a drive with a synchronous machine), "im" (a drive
    with an induction machine), or "grid" (a grid converter system), with the control
    system of its kind.
    """
    if type(mdl) is GridConverterSystem:
        if not isinstance(ctrl, GridConverterControlSystem):
            raise NotImplementedError(
                "Only GridConverterControlSystem supported for a grid converter system"
            )
        return "grid"
    if type(mdl) is Drive:
        if not isinstance(ctrl, DriveControlSystem):
            raise NotImplementedError(
                "Only VectorControlSystem and VHzControlSystem supported for a drive"
            )
        if isinstance(mdl.machine, SynchronousMachine):
            return "sm"
        if isinstance(mdl.machine, InductionMachine):
            return "im"
    raise NotImplementedError(
        "Only machine drives (Drive) with a synchronous or an induction machine and "
        "grid converter systems (GridConverterSystem) supported"
    )


# Direct discrete-time current controllers, which include the delays in their design
DISCRETE_CURRENT_CTRLS = (im.DiscreteCurrentController, sm.DiscreteCurrentController)

# Parts of the control systems, which the exports replace by their own implementations
_PARTS = (
    *("inner_ctrl", "speed_ctrl", "dc_bus_voltage_ctrl", "pwm", "rate_limiter"),
    *("observer", "speed_observer", "flux_observer", "reference_gen"),
    *("current_ctrl", "flux_torque_ctrl", "current_limiter"),
)


def check_classes(ctrl: Any) -> None:
    """
    Raise an error if the class of the control system or of any of its parts is not
    defined in motulator, since only the algorithms of motulator are exported.
    """
    cls = type(ctrl)
    if cls.__module__.partition(".")[0] != "motulator":
        raise NotImplementedError(
            f"{cls.__name__} not supported, only the control classes of motulator"
        )
    for name in _PARTS:
        part = getattr(ctrl, name, None)
        if part is not None:
            check_classes(part)


def check_parts(inner_ctrl: Any, **classes: tuple[type, ...]) -> None:
    """
    Raise an error if a part of the inner controller, given by its name, is not of one
    of the supported classes, or if its parameters `par` are not those of the
    controller.
    """
    for name, supported in classes.items():
        part = getattr(inner_ctrl, name)
        if type(part) not in supported:
            names = " or ".join(c.__name__ for c in supported)
            raise NotImplementedError(f"Only {names} supported as the {name}")
        if getattr(part, "par", None) != getattr(inner_ctrl, "par", None):
            raise NotImplementedError(
                f"Only a {name} with the parameters par of the controller supported"
            )


def check_supported_pwm(
    ctrl: DriveControlSystem | GridConverterControlSystem,
    d_err: bool = False,
    enable: bool = True,
) -> None:
    """
    Raise an error if the classes of the control system (see `check_classes`), the PWM,
    the angle-advance factor `k_comp` of the voltage reference (given by the
    controller), or the gate enable is not supported (see `gate_enable`).

    The duty-ratio error model `d_err` is supported only if `d_err` is True, and the
    gate enable is checked only if `enable` is True.

    """
    check_classes(ctrl)
    pwm = ctrl.pwm
    if not isinstance(pwm, PWM) or pwm.overmodulation not in ("MPE", "MME"):
        raise NotImplementedError("Only the MPE and MME overmodulation supported")
    if pwm.method != "SVPWM":
        raise NotImplementedError("Only space-vector PWM supported")
    # The angle-advance factor of the controller, zero with a discrete-time current
    # controller, which includes the delays in its design
    inner_ctrl = ctrl.inner_ctrl
    discrete = isinstance(
        getattr(inner_ctrl, "current_ctrl", None), DISCRETE_CURRENT_CTRLS
    )
    k_comp = 0.0 if discrete else 1.5
    if inner_ctrl.k_comp != k_comp:
        raise NotImplementedError(f"Only k_comp = {k_comp} of the controller supported")
    if pwm.k_pred != 1.5:
        raise NotImplementedError("Only k_pred = 1.5 supported")
    if pwm.d_err is not None and not d_err:
        raise NotImplementedError("Duty-ratio error model d_err not supported")
    if enable:
        gate_enable(ctrl)  # Raises if not supported


# Conversions of the sensors to the measured channels, the defaults of the sensors of
# the system models (see DriveSensors and GridConverterSensors): the phase currents
# and the line-to-line PCC voltages, the other signals measured as such
CONVERSIONS = {"i_c": complex2abc, "u_g": complex2line}


def check_ideal_sensors(sensors: DriveSensors | GridConverterSensors) -> None:
    """
    Raise an error if a sensor of the system model is not ideal or does not convert
    its signal as the sensors of the system models do by default (`CONVERSIONS`).
    """
    for f in fields(sensors):
        sensor = getattr(sensors, f.name)
        if sensor is None:
            continue
        errors = (sensor.gain, sensor.offset, sensor.std)
        ideal = sensor.state is None and all(e is None for e in errors)
        if (
            type(sensor) is not Sensor
            or not ideal
            or sensor.convert is not CONVERSIONS.get(f.name)
        ):
            raise NotImplementedError(
                "Only ideal sensors with the default conversions supported"
            )


def check_mechanical_sensor(mdl: Drive, ctrl: DriveControlSystem) -> None:
    """
    Raise an error if sensored vector control has no sensor of its measured signal in
    the system model: the rotor angle of a synchronous machine or the rotor speed of
    an induction machine.
    """
    if not isinstance(ctrl, VectorControlSystem) or ctrl.inner_ctrl.sensorless:
        return
    if isinstance(mdl.machine, SynchronousMachine):
        if mdl.sensors.theta_M is None:
            raise ValueError("Sensored control needs the position sensor (theta_M)")
    elif mdl.sensors.w_M is None:
        raise ValueError("Sensored control needs the speed sensor (w_M)")


def check_sampling_at_extrema(modulator: Any) -> None:
    """Raise an error if the sampling instant is delayed from the carrier extremum."""
    if modulator.sampling_delay:
        raise NotImplementedError("Sampling delay of the modulator not supported")


# Space vectors in the results of simulate, from their phase signals
SPACE_VECTORS = {
    "i_s_ab": ("i_a", "i_b", "i_c"),  # Stator current of a drive
    "i_c_ab": ("i_c_a", "i_c_b", "i_c_c"),  # Converter current of a grid converter
    "i_g_ab": ("i_g_a", "i_g_b", "i_g_c"),  # Grid current with an LCL filter
}


def check_supported_subsystems(mdl: Model) -> None:
    """
    Raise an error if subsystems have been added to the model, e.g., a load of the DC
    bus. Only additional sensors without dynamics are supported.
    """
    parts = {id(part) for part in vars(mdl).values()}  # E.g., the machine
    for name, subsystem in mdl.subsystems.items():
        ideal_sensor = type(subsystem) is Sensor and subsystem.state is None
        if id(subsystem) not in parts and not ideal_sensor:
            raise NotImplementedError(f"Additional subsystem {name} not supported")


def check_supported_front(front: GridConverterSystem) -> None:
    """
    Raise an error if the diode bridge feeding a drive is not supported: it must be
    fed through an L filter (`LFilter`) from a balanced three-phase source
    (`ThreePhaseSource`) with a constant magnitude and frequency, with ideal sensors.
    """
    if cast(DiodeBridge, front.converter).gated is not None:
        raise NotImplementedError("Gated devices of the diode bridge not supported")
    if type(front.ac_filter) is not LFilter:
        raise NotImplementedError("Only LFilter supported for the diode bridge")
    src = front.ac_source
    if type(src) is not ThreePhaseSource or callable(src.w_g) or callable(src.e_g):
        raise NotImplementedError(
            "Only ThreePhaseSource with constant w_g and e_g supported"
        )
    if src.phi != 0 or src.e_g_neg != 0:
        raise NotImplementedError("Phase shift and negative sequence not supported")
    check_ideal_sensors(front.sensors)
    check_supported_subsystems(front)


def add_space_vectors(signals: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Add the space vectors of the phase signals (`SPACE_VECTORS`) to the signals."""
    for name, phases in SPACE_VECTORS.items():
        if all(p in signals for p in phases):
            signals[name] = abc2complex(np.array([signals[p] for p in phases]))
    return signals


def check_supported_dc_bus(
    dc_bus: DCBus,
    converter: VoltageSourceConverter,
    front: GridConverterSystem | None = None,
) -> None:
    """
    Raise an error if the DC bus is not supported: it must feed only the converter of
    the drive (e.g., not an active front end), fed from the diode bridge `front` or
    from nothing, without an external DC current.
    """
    if type(dc_bus) is not DCBus:
        raise NotImplementedError("Only DCBus supported")
    expected = [converter] if front is None else [front.converter, converter]
    if len(dc_bus.converters) != len(expected) or any(
        c not in dc_bus.converters for c in expected
    ):
        raise NotImplementedError("DC bus shared with other converters not supported")
    if callable(dc_bus.inp.i_dc) or dc_bus.inp.i_dc != 0.0:
        raise NotImplementedError("External DC current not supported")
