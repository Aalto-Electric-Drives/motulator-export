"""
Flux-vector control of induction machine drives: each class is a block.

The control system mirrors the classes of motulator as a hierarchy of blocks, each
with a mask of the arguments of its class (see `_control`):

- VectorControlSystem (the masked subsystem of the control system), containing the
  blocks of its methods (`get_measurement` and `modulate`), the monitored signals,
  the `PWM`, the `SpeedController`, and the `FluxVectorController`
- FluxVectorController, containing the `FluxReferenceGenerator` and the
  `FluxTorqueController` of observer-based V/Hz control, and the `SpeedFluxObserver`
  of current-vector control

The measurements and the feedback signals are those of current-vector control
(`im_current_vector.h`), and the references those of V/Hz control
(`im_flux_vector.h`).

"""

from functools import partial

from motulator_export.plecs._control import (
    FLUX_TORQUE_CTRL,
    OBSERVER,
    T_S,
    Signals,
    abc_input,
    control_block,
    drive_monitor,
    get_measurement,
    part,
    torque_inputs,
    torque_outputs,
    vector_control_system,
)
from motulator_export.plecs._im_control import CTRL_INPUTS as CVC_INPUTS
from motulator_export.plecs._im_control import (
    PAR_DESCRIPTION,
    PAR_PROMPT,
    _speed_flux_observer,
)
from motulator_export.plecs._im_vhz_control import (
    _flux_reference_generator,
    _flux_torque_controller,
)
from motulator_export.plecs._netlist import Mask, Mux, Param, Port, Subsystem

# The measurements and the feedback signals of current-vector control, with the
# references of V/Hz control
SIGNALS = Signals(
    ("common.c", "im_current_vector.c", "im_flux_vector.c"),
    ("im_flux_vector.h", "im_current_vector.h"),
    {
        "meas": ("IMMeasurements", "im_measurements"),
        "fbk": ("IMObserverOutputs", "im_observer_outputs"),
        "ref": ("IMVHzReferences", "im_vhz_references", "VHZ_REF"),
    },
    "sfun_imfvc",
)

# Name of the control-system block, its inputs, and the monitored signals (mask
# probes)
NAME = "Flux-vector control (IM)"
TORQUE_NAME = "Flux-vector control (IM, torque)"
CTRL_INPUTS = CVC_INPUTS
CTRL_OUTPUTS = {
    "Speed (w_M_ref, w_M)": ["w_M_ref", "w_M"],
    "Torque (tau_M_ref, tau_M)": ["tau_M_ref", "tau_M"],
    "Flux linkage (psi_s_ref, psi_s, psi_r)": ["psi_s_ref", "psi_s", "psi_r"],
    "Current (i_sd, i_sq)": ["i_sd", "i_sq"],
}


# %%
def _flux_vector_controller() -> Subsystem:
    """Flux-vector controller (FluxVectorController)."""
    layout = [SIGNALS.index("ref", n) for n in ("psi_s", "tau_M", "u_s")]
    if layout != [0, 1, 2]:
        raise RuntimeError("The layout of ref does not match its multiplexer")
    mask = Mask(
        "FluxVectorController (motulator)",
        "Flux-vector controller (FluxVectorController). Its parts are structs of "
        "their arguments ([] = None, i.e., the default), passed to the blocks inside "
        "it." + PAR_DESCRIPTION,
        [
            Param("par", PAR_PROMPT, "vector_ctrl.par"),
            part("reference_gen", "Reference generator (FluxReferenceGenerator)"),
            FLUX_TORQUE_CTRL,
            OBSERVER,
            T_S,
        ],
    )
    return Subsystem(
        "FluxVectorController",
        [
            Port("tau_M_ref", 1),
            SIGNALS.port("meas"),
            Port("u_c_ab", 2),
            Port("u_c_zoh_ab", 2),
        ],
        [SIGNALS.port("fbk"), SIGNALS.port("ref")],
        [
            _speed_flux_observer(SIGNALS),
            SIGNALS.selector("meas", "u_dc"),
            _flux_reference_generator(SIGNALS),
            _flux_torque_controller(SIGNALS),
            Mux("Mux ref", [Port("ref", 2), Port("u_s", 2)]),
        ],
        [
            ("meas", "SpeedFluxObserver:meas"),
            ("u_c_ab", "SpeedFluxObserver:u_s_ab"),
            ("u_c_zoh_ab", "SpeedFluxObserver:u_s_zoh_ab"),
            ("meas", "meas.u_dc:u"),
            ("SpeedFluxObserver:out", "FluxReferenceGenerator:fbk"),
            ("SpeedFluxObserver:out", "FluxTorqueController:fbk"),
            ("SpeedFluxObserver:out", "fbk"),
            ("tau_M_ref", "FluxReferenceGenerator:tau_M_ref"),
            ("meas.u_dc:y", "FluxReferenceGenerator:u_dc"),
            ("FluxReferenceGenerator:ref", "FluxTorqueController:ref"),
            ("FluxReferenceGenerator:ref", "Mux ref:ref"),
            ("FluxTorqueController:u_s", "Mux ref:u_s"),
            ("Mux ref:y", "ref"),
        ],
        columns=[
            ["tau_M_ref", "meas", "u_c_ab", "u_c_zoh_ab"],
            ["SpeedFluxObserver"],
            ["meas.u_dc"],
            ["FluxReferenceGenerator"],
            ["FluxTorqueController"],
            ["Mux ref"],
            ["ref", "fbk"],
        ],
        align={
            "meas.u_dc:y": "FluxReferenceGenerator:u_dc",
            "SpeedFluxObserver:out": "FluxReferenceGenerator:fbk+1",
            "meas": "SpeedFluxObserver:meas",
            "FluxTorqueController:ref": "FluxReferenceGenerator:ref",
            "Mux ref:u_s": "FluxTorqueController:u_s",
            "ref": "Mux ref:y",
            "fbk": "SpeedFluxObserver:out",
        },
        lanes={"Mux ref:ref": "over:FluxTorqueController:0", "meas.u_dc:u": "early"},
        # The torque reference by tags, since the DC-bus voltage enters the
        # FluxReferenceGenerator above it
        tags=["tau_M_ref"],
        mask=mask,
    )


# %%
MONITORED = {
    "w_M_ref": "InputSignal(2, 0)",
    "w_M": "fbk.w_M",
    "tau_M_ref": "ref.tau_M",
    "tau_M": "fbk.tau_M",
    "psi_s_ref": "ref.psi_s",
    "psi_s": "cabs(fbk.psi_s)",
    "psi_r": "cabs(fbk.psi_r)",
    "i_sd": "creal(conj(exp_j_theta) * fbk.i_s)",
    "i_sq": "cimag(conj(exp_j_theta) * fbk.i_s)",
}


def control_system(torque: bool = False) -> Subsystem:
    """
    Contents of the control-system block (VectorControlSystem), also in the
    torque-control mode without the speed controller (`torque`).
    """
    measurement = get_measurement(
        SIGNALS,
        CTRL_INPUTS[2:],
        [
            ("i_c_ab", "abc2complex(i_s_abc)"),
            ("u_dc", "fmax(InputSignal(1, 0), U_DC_MIN)"),
            ("w_M", "InputSignal(2, 0)"),
        ],
        abc_input("i_s_abc", 0),
    )
    signals = drive_monitor(
        SIGNALS,
        CTRL_OUTPUTS,
        MONITORED,
        torque,
        "/* The current in estimated rotor flux coordinates */\n"
        "double complex exp_j_theta = cexp(I * carg(fbk.psi_r));\n",
    )
    return vector_control_system(
        SIGNALS,
        TORQUE_NAME if torque else NAME,
        torque_inputs(CTRL_INPUTS) if torque else CTRL_INPUTS,
        measurement,
        _flux_vector_controller(),
        signals,
        torque,
    )


FVC_BLOCK = control_block(
    NAME,
    "Speed control of an induction machine drive with flux-vector control "
    "(VectorControlSystem with FluxVectorController and SpeedController).",
    CTRL_INPUTS,
    CTRL_OUTPUTS,
    control_system,
    "FluxVectorController",
)
FVC_TORQUE_BLOCK = control_block(
    TORQUE_NAME,
    "Torque control of an induction machine drive with flux-vector control "
    "(VectorControlSystem with FluxVectorController, without the speed controller).",
    torque_inputs(CTRL_INPUTS),
    torque_outputs(CTRL_OUTPUTS),
    partial(control_system, True),
    "FluxVectorController",
    torque=True,
)
