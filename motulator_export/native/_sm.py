"""
Native simulation of synchronous machine drives with flux-vector control,
current-vector control, or observer-based V/Hz control.

The system is simulated by the library `c/native_sm.c`. Supported are the drive
models of `motulator_export.native._drive` with a synchronous machine, and

- flux-vector control (`FluxVectorController`) or current-vector control
  (`CurrentVectorController`) in `VectorControlSystem` with a speed controller, or
  in the torque-control mode without it (`speed_ctrl=None`), or
- observer-based V/Hz control (`ObserverBasedVHzController`) in `VHzControlSystem`,

with the features of the C port (see `motulator_export.plecs._sm`) and the
duty-ratio error model of the PWM, also with the gates blocked
(`ControlSystem.set_enable`, a constant, a `StepSignal`, or a function of time).

"""

from typing import Any, cast

from motulator.drive.control.sm import (
    CurrentVectorController,
    VectorControlSystem,
    VHzControlSystem,
)
from motulator.drive.model import Drive, SynchronousMachine

from motulator_export._common import check_mechanical_sensor
from motulator_export.native._build import Signatures
from motulator_export.native._drive import (
    DRIVE_API,
    check_supported_drive,
    check_supported_speed_control,
    set_drive,
    set_mechanics_signals,
    set_reference,
    set_speed_control,
)
from motulator_export.native._system import (
    PWM_API,
    NativeSystem,
    c_args,
    c_double,
    c_int,
    c_void_p,
    check_supported_control,
)
from motulator_export.plecs._sm import (
    check_supported_vector_ctrl,
    check_supported_vhz_ctrl,
    vector_ctrl_values,
    vhz_ctrl_values,
)

# Functions of the library setting the parameters of the control system, the
# arguments in the order of the values of `plecs._sm.export_values`
API: Signatures = {
    "set_control_machine": (None, [c_void_p] + [c_double] * 5),
    "control_flux_map": (c_void_p, [c_void_p]),
    "set_control_machine_flux_map": (None, [c_void_p, c_double, c_double]),
    "set_flux_vector_controller": (
        None,
        [c_void_p] + [c_double] * 8 + [c_int] + [c_double] * 7,
    ),
    "set_current_vector_controller": (
        None,
        [c_void_p] + [c_double] * 8 + [c_int] * 2 + [c_double] * 7,
    ),
    "set_vhz_controller": (None, [c_void_p] + [c_double] * 13),
    **PWM_API,
}


class SynchronousMachineDriveSystem(NativeSystem):
    """
    Synchronous machine drive with flux-vector control, current-vector control, or
    observer-based V/Hz control in the native library.

    Parameters
    ----------
    mdl : Drive
        Continuous-time system model.
    ctrl : VectorControlSystem | VHzControlSystem
        Discrete-time control system.
    front : GridConverterSystem, optional
        Diode bridge feeding the DC bus of the drive.

    """

    def __init__(self, mdl: Any, ctrl: Any, front: Any = None) -> None:
        self.check_supported(mdl, ctrl, front)
        super().__init__("sm", {**DRIVE_API, **API})
        lib, h = self.lib, self.handle
        set_drive(self, cast(Drive, mdl), front)

        # Control system
        if isinstance(ctrl, VHzControlSystem):
            v = vhz_ctrl_values(ctrl.inner_ctrl)
            self._set_control_machine(v.pop("par"))
            slew_rate = ctrl.rate_limiter.rate_limit
            lib.set_vhz_controller(h, *c_args(v), slew_rate)
        else:
            ctrl = cast(VectorControlSystem, ctrl)
            v = vector_ctrl_values(ctrl.inner_ctrl)
            self._set_control_machine(v.pop("par"))
            if isinstance(ctrl.inner_ctrl, CurrentVectorController):
                lib.set_current_vector_controller(h, *c_args(v))
            else:
                lib.set_flux_vector_controller(h, *c_args(v))
            set_speed_control(self, ctrl)
        self.set_pwm(ctrl.pwm)

    def _set_control_machine(self, par: dict[str, Any]) -> None:
        """Set the machine model of the control system, with the flux map if any."""
        lib, h = self.lib, self.handle
        if "psi_s_dq_fcn" in par:
            self.set_gradnet(lib.control_flux_map(h), par["psi_s_dq_fcn"])
            lib.set_control_machine_flux_map(h, par["n_p"], par["R_s"])
        else:
            lib.set_control_machine(h, *c_args(par))

    def set_signals(self, mdl: Any, ctrl: Any) -> None:
        """
        Set the speed reference (or the torque reference in the torque-control mode)
        and the signals of the mechanics.
        """
        set_reference(self, ctrl)
        set_mechanics_signals(self, cast(Drive, mdl))

    @staticmethod
    def supports(mdl: Any, ctrl: Any) -> bool:
        """Whether the system is a synchronous machine drive."""
        return type(mdl) is Drive and isinstance(mdl.machine, SynchronousMachine)

    @staticmethod
    def check_supported(mdl: Any, ctrl: Any, front: Any = None) -> None:
        """
        Raise an error if the drive system, fed from the diode bridge `front` if
        given, is not supported.
        """
        if type(ctrl) is VHzControlSystem:
            check_supported_vhz_ctrl(ctrl.inner_ctrl)
        elif type(ctrl) is VectorControlSystem:
            check_supported_vector_ctrl(ctrl.inner_ctrl)
            check_supported_speed_control(ctrl)
        else:
            raise NotImplementedError(
                "Only VectorControlSystem and VHzControlSystem supported"
            )
        check_supported_control(ctrl, d_err=True)
        check_supported_drive(cast(Drive, mdl), front)
        check_mechanical_sensor(cast(Drive, mdl), ctrl)
