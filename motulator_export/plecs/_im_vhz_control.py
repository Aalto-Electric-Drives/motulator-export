"""
Observer-based V/Hz control of induction machine drives: each class is a block.

The control system mirrors the classes of motulator as a hierarchy of blocks, each
with a mask of the arguments of its class (see `_control`):

- VHzControlSystem (the masked subsystem of the control system), containing the
  blocks of its methods (`get_measurement` and `modulate`), the monitored signals,
  the `RateLimiter` of the speed reference, the `PWM` (with the MME overmodulation by
  default), and the `ObserverBasedVHzController`
- ObserverBasedVHzController, containing the `FluxObserver` (without speed
  estimation, the rotor speed being the rate-limited speed reference), the
  `FluxReferenceGenerator`, the `FluxTorqueController` (without the integral action),
  and the low-pass filter of the torque estimate (its state `tau_M_lpf`)

The signal vectors are defined in `im_flux_vector.h` (the measurements and the
references) and `im_current_vector.h` (the feedback signals).

"""

from motulator_export.plecs._common import ENABLE
from motulator_export.plecs._control import (
    FLUX_TORQUE_CTRL_INIT,
    FLUX_TORQUE_CTRL_PARAMS,
    SAMPLING,
    T_S,
    VHZ_PARAMS,
    Signals,
    abc_input,
    checks,
    complex_in,
    complex_out,
    control_block,
    get_measurement,
    mask_params,
    monitor,
    part,
    torque_filter,
    vhz_control_system,
)
from motulator_export.plecs._im_control import (
    M_PAR,
    M_PAR_CHECKS,
    PAR,
    PAR_DESCRIPTION,
    PAR_INIT,
    PAR_PROMPT,
    _par_code,
)
from motulator_export.plecs._netlist import (
    COMPLEX,
    CBlock,
    Mask,
    MCode,
    Mux,
    Param,
    Port,
    Subsystem,
    required,
)

SIGNALS = Signals(
    ("common.c", "im_current_vector.c", "im_flux_vector.c"),
    ("im_flux_vector.h", "im_current_vector.h"),
    {
        "meas": ("IMVHzMeasurements", "im_vhz_measurements", "VHZ_MEAS"),
        "fbk": ("IMObserverOutputs", "im_observer_outputs"),
        "ref": ("IMVHzReferences", "im_vhz_references", "VHZ_REF"),
    },
    "sfun_ovhz",
)

# Name of the control-system block, its inputs, and the monitored signals (mask
# probes)
NAME = "Observer-based VHz control"  # No slash, the path separator of Simulink
CTRL_INPUTS = [Port(ENABLE, 1), Port("w_M_ref", 1), Port("i_s_abc", 3), Port("u_dc", 1)]
CTRL_OUTPUTS = {
    "Speed (w_M_ref, w_s)": ["w_M_ref", "w_s"],
    "Torque (tau_M_ref, tau_M)": ["tau_M_ref", "tau_M"],
    "Flux linkage (psi_s_ref, psi_s, psi_r)": ["psi_s_ref", "psi_s", "psi_r"],
    "Current (i_sd, i_sq)": ["i_sd", "i_sq"],
}


# %%
# Blocks of the classes
def _flux_observer() -> CBlock:
    """Flux observer without speed estimation (FluxObserver)."""
    mask = Mask(
        "FluxObserver (motulator)",
        "Reduced-order flux observer in synchronous coordinates (FluxObserver) without "
        "speed estimation, with the default observer gain: the rotor speed w_M is the "
        "rate-limited speed reference, without the external speed error signal. The "
        "observer uses the voltage u_s_zoh_ab of the ongoing sampling period, and the "
        "output fbk.u_s is the voltage u_s_ab averaged over the previous and ongoing "
        "periods (DriveControlSystem.get_feedback). The outputs are the estimates "
        "corrected at the sampling instant." + PAR_DESCRIPTION,
        [Param("par", PAR_PROMPT, "par"), T_S],
        init=PAR_INIT,
    )
    params = mask_params(mask, PAR)
    i = {p: k for k, p in enumerate(params)}
    start = (
        checks(params, ["T_s"])
        + _par_code(params)
        + "im_flux_observer_init(&self, par, 1);\n"
        f"T_s = P({i['T_s']}, 0);\n"
    )
    output = (
        SIGNALS.read(0, "meas") + f"double complex u_s_zoh_ab = {complex_in(2)};\n"
        "/* The rotor speed is the speed reference, without the external speed\n"
        " * error signal */\n"
        "im_flux_observer_compute_output(&self, u_s_zoh_ab, meas.i_c_ab,\n"
        "                                InputSignal(3, 0), 0.0, 0.0, &out);\n"
        "/* Voltage for the control laws (DriveControlSystem.get_feedback), or the\n"
        " * open-circuit voltage of the observer if unknown */\n"
        f"double complex u_s_ab = {complex_in(1)};\n"
        "out.u_s = isnan(creal(u_s_ab)) ? out.u_s_zoh\n"
        "                               : cexp(-I * out.theta_c) * u_s_ab;\n"
        + SIGNALS.write(0, "fbk", "out")
    )
    return CBlock(
        "FluxObserver",
        [
            SIGNALS.port("meas"),
            Port("u_s_ab", 2),
            Port("u_s_zoh_ab", 2),
            Port("w_M", 1),
        ],
        [Port("out", SIGNALS.width("fbk"))],
        SIGNALS.class_code(
            "IMFluxObserver",
            start,
            output,
            "im_flux_observer_update(&self, T_s, &out);\n",
            workspace=SAMPLING + "static IMObserverOutputs out;\n",
        ),
        params,
        SIGNALS.sfunction("flux_observer"),
        mask=mask,
        mcode=MCode(
            start=M_PAR + "self = im_flux_observer_init(par, true);\n",
            output="% The rotor speed is the speed reference, without the external "
            "speed\n"
            "% error signal\n"
            "[self, out] = im_flux_observer_compute_output(self, u_s_zoh_ab, ...\n"
            "    meas.i_c_ab, w_M, 0, 0);\n"
            "% Voltage for the control laws (DriveControlSystem.get_feedback), or "
            "the\n"
            "% open-circuit voltage of the observer if unknown\n"
            "if isnan(real(u_s_ab))\n"
            "    out.u_s = out.u_s_zoh;\n"
            "else\n"
            "    out.u_s = exp(-1i*out.theta_c)*u_s_ab;\n"
            "end\n",
            update="self = im_flux_observer_update(self, p.T_s, out);\n",
            inputs={
                "meas": SIGNALS.vector("meas"),
                "u_s_ab": COMPLEX,
                "u_s_zoh_ab": COMPLEX,
            },
            outputs={"out": SIGNALS.vector("fbk")},
            checks=(*required("T_s"), *M_PAR_CHECKS),
        ),
    )


def _flux_reference_generator(sig: Signals = SIGNALS) -> CBlock:
    """Flux and torque reference generator (FluxReferenceGenerator)."""
    mask = Mask(
        "FluxReferenceGenerator (motulator)",
        "Reference generator with field weakening and torque limits "
        "(FluxReferenceGenerator). The inputs are the DC-bus voltage, the torque "
        "reference, and the feedback signals fbk (the stator angular frequency "
        "fbk.w_s, and the estimates fbk.psi_s and fbk.i_s, which give the rotor flux "
        "magnitude abs(psi_s - L_sgm*i_s) of the inverse-Gamma model, with the "
        "inverse-Gamma parameters at the operating point, inv_gamma_pars). The output "
        "ref is [psi_s tau_M], the flux reference and the limited torque reference."
        + PAR_DESCRIPTION,
        [
            Param("par", PAR_PROMPT, "par"),
            Param(
                "psi_s_nom",
                "psi_s_nom: Nominal stator flux linkage (Vs)",
                "reference_gen.psi_s_nom",
            ),
            Param(
                "i_s_max",
                "i_s_max: Maximum stator current (A)",
                "reference_gen.i_s_max",
            ),
            Param(
                "tau_M_max",
                "tau_M_max: Maximum torque reference (Nm)",
                "reference_gen.tau_M_max",
            ),
            Param("k_u", "k_u: Voltage utilization factor", "reference_gen.k_u"),
            Param("k_b", "k_b: Breakdown torque margin", "reference_gen.k_b"),
        ],
        init=PAR_INIT,
    )
    params = mask_params(mask, PAR)
    i = {p: k for k, p in enumerate(params)}
    start = (
        checks(params, ["psi_s_nom", "i_s_max", "tau_M_max", "k_u", "k_b"])
        + _par_code(params)
        + f"im_flux_reference_gen_init(&self, par, P({i['psi_s_nom']}, 0), "
        f"P({i['i_s_max']}, 0),\n"
        f"                           P({i['tau_M_max']}, 0), P({i['k_u']}, 0), "
        f"P({i['k_b']}, 0));\n"
    )
    output = (
        sig.read(2, "fbk")
        + "/* Flux and limited torque references (ref.psi_s, ref.tau_M) */\n"
        "double psi_s_ref, tau_M_ref;\n"
        "im_flux_reference_gen_compute_refs(&self, InputSignal(1, 0), &fbk,\n"
        "                                 InputSignal(0, 0), &psi_s_ref, &tau_M_ref);\n"
        "OutputSignal(0, 0) = psi_s_ref;\n"
        "OutputSignal(0, 1) = tau_M_ref;\n"
    )
    return CBlock(
        "FluxReferenceGenerator",
        [Port("u_dc", 1), Port("tau_M_ref", 1), sig.port("fbk")],
        [Port("ref", 2)],
        sig.class_code("IMFluxReferenceGenerator", start, output),
        params,
        sig.sfunction("flux_reference_generator"),
        sample_time=None,
        mask=mask,
        mcode=MCode(
            start=M_PAR + "self = im_flux_reference_gen_init(par, p.psi_s_nom, "
            "p.i_s_max, p.tau_M_max, ...\n"
            "    p.k_u, p.k_b);\n",
            output="% Flux and limited torque references (ref.psi_s, ref.tau_M)\n"
            "[psi_s_ref, tau_M_lim] = im_flux_reference_gen_compute_refs(self, "
            "tau_M_ref, ...\n"
            "    fbk, u_dc);\n"
            "ref = [psi_s_ref; tau_M_lim];\n",
            inputs={"fbk": sig.vector("fbk")},
            checks=(
                *required("psi_s_nom", "i_s_max", "tau_M_max", "k_u", "k_b"),
                *M_PAR_CHECKS,
            ),
        ),
    )


def _flux_torque_controller(sig: Signals = SIGNALS) -> CBlock:
    """Flux and torque controller (FluxTorqueController)."""
    mask = Mask(
        "FluxTorqueController (motulator)",
        "Flux and torque controller (FluxTorqueController), whose integral states are "
        "updated with the realized voltage fbk.u_s. The input ref is [psi_s tau_M], "
        "the flux and torque references, and the output is the stator voltage "
        "reference." + PAR_DESCRIPTION,
        [Param("par", PAR_PROMPT, "par"), *FLUX_TORQUE_CTRL_PARAMS, T_S],
        init=PAR_INIT,
    )
    params = mask_params(mask, PAR)
    i = {p: k for k, p in enumerate(params)}
    start = (
        checks(params, ["alpha_tau", "T_s"])
        + _par_code(params)
        + f"im_flux_torque_ctrl_init(&self, par, P({i['alpha_tau']}, 0), "
        f"PARAM({i['alpha_psi']}),\n"
        f"                         PARAM({i['alpha_i']}));\n"
        f"T_s = P({i['T_s']}, 0);\n"
    )
    output = (
        sig.read(1, "fbk", declare=False) + "double complex u_s_ref =\n"
        "    im_flux_torque_ctrl_compute_output(&self, InputSignal(0, 0),\n"
        "                                       InputSignal(0, 1), &fbk);\n"
        + complex_out(0, "u_s_ref")
    )
    return CBlock(
        "FluxTorqueController",
        [Port("ref", 2), sig.port("fbk")],
        [Port("u_s", 2)],
        sig.class_code(
            "IMFluxTorqueController",
            start,
            output,
            "im_flux_torque_ctrl_update(&self, T_s, &fbk);\n",
            workspace=SAMPLING + "static IMObserverOutputs fbk;\n",
        ),
        params,
        sig.sfunction("flux_torque_controller"),
        mask=mask,
        mcode=MCode(
            start=M_PAR + "self = im_flux_torque_ctrl_init(par, p.alpha_tau, "
            "p.alpha_psi, p.alpha_i);\n",
            output="[self, u_s] = im_flux_torque_ctrl_compute_output(self, ref(1), "
            "ref(2), fbk);\n",
            update="self = im_flux_torque_ctrl_update(self, p.T_s, fbk);\n",
            inputs={"fbk": sig.vector("fbk")},
            outputs={"u_s": COMPLEX},
            checks=(*required("alpha_tau", "T_s"), *M_PAR_CHECKS),
        ),
    )


def _vhz_controller() -> Subsystem:
    """Observer-based V/Hz controller (ObserverBasedVHzController)."""
    layout = [SIGNALS.index("ref", n) for n in ("psi_s", "tau_M", "u_s")]
    if layout != [0, 1, 2]:
        raise RuntimeError("The layout of ref does not match its multiplexer")
    mask = Mask(
        "ObserverBasedVHzController (motulator)",
        "Observer-based V/Hz controller (ObserverBasedVHzController) with the default "
        "observer gain. The block tau_M_lpf is the low-pass filter of the torque "
        "estimate, whose output is the torque reference." + PAR_DESCRIPTION,
        [
            Param("par", PAR_PROMPT, "vhz_ctrl.par"),
            part(
                "reference_gen",
                "Reference generator (FluxReferenceGenerator)",
                "vhz_ctrl",
            ),
            *VHZ_PARAMS,
            T_S,
        ],
        init=FLUX_TORQUE_CTRL_INIT,
    )
    return Subsystem(
        "ObserverBasedVHzController",
        [
            Port("w_M", 1),
            SIGNALS.port("meas"),
            Port("u_c_ab", 2),
            Port("u_c_zoh_ab", 2),
        ],
        [SIGNALS.port("fbk"), SIGNALS.port("ref")],
        [
            _flux_observer(),
            SIGNALS.selector("meas", "u_dc"),
            SIGNALS.selector("fbk", "tau_M"),
            torque_filter(SIGNALS),
            _flux_reference_generator(),
            _flux_torque_controller(),
            Mux("Mux ref", [Port("ref", 2), Port("u_s", 2)]),
        ],
        [
            ("meas", "FluxObserver:meas"),
            ("u_c_ab", "FluxObserver:u_s_ab"),
            ("u_c_zoh_ab", "FluxObserver:u_s_zoh_ab"),
            ("w_M", "FluxObserver:w_M"),
            ("meas", "meas.u_dc:u"),
            ("FluxObserver:out", "fbk.tau_M:u"),
            ("FluxObserver:out", "FluxReferenceGenerator:fbk"),
            ("FluxObserver:out", "FluxTorqueController:fbk"),
            ("FluxObserver:out", "fbk"),
            ("fbk.tau_M:y", "tau_M_lpf:tau_M"),
            ("meas.u_dc:y", "FluxReferenceGenerator:u_dc"),
            ("tau_M_lpf:tau_M_lpf", "FluxReferenceGenerator:tau_M_ref"),
            ("FluxReferenceGenerator:ref", "FluxTorqueController:ref"),
            ("FluxReferenceGenerator:ref", "Mux ref:ref"),
            ("FluxTorqueController:u_s", "Mux ref:u_s"),
            ("Mux ref:y", "ref"),
        ],
        columns=[
            ["meas", "u_c_ab", "u_c_zoh_ab", "w_M"],
            ["FluxObserver"],
            ["meas.u_dc", "fbk.tau_M"],
            ["tau_M_lpf"],
            ["FluxReferenceGenerator"],
            ["FluxTorqueController"],
            ["Mux ref"],
            ["ref", "fbk"],
        ],
        align={
            "meas.u_dc:y": "FluxReferenceGenerator:u_dc-1",
            "tau_M_lpf:tau_M_lpf": "FluxReferenceGenerator:tau_M_ref",
            "fbk.tau_M:y": "tau_M_lpf:tau_M",
            "FluxObserver:out": "FluxReferenceGenerator:fbk+1",
            "meas": "FluxObserver:meas",
            "u_c_ab": "FluxObserver:u_s_ab",
            "FluxTorqueController:ref": "FluxReferenceGenerator:ref",
            "Mux ref:u_s": "FluxTorqueController:u_s",
            "ref": "Mux ref:y",
            "fbk": "FluxObserver:out",
        },
        lanes={"Mux ref:ref": "over:FluxTorqueController:0", "meas.u_dc:u": "early"},
        mask=mask,
    )


# %%
MONITORED = {
    "w_M_ref": "InputSignal(2, 0)",
    "w_s": "fbk.w_s",
    "tau_M_ref": "ref.tau_M",
    "tau_M": "fbk.tau_M",
    "psi_s_ref": "ref.psi_s",
    "psi_s": "cabs(fbk.psi_s)",
    "psi_r": "cabs(fbk.psi_r)",
    "i_sd": "creal(conj(exp_j_theta) * fbk.i_s)",
    "i_sq": "cimag(conj(exp_j_theta) * fbk.i_s)",
}


def control_system() -> Subsystem:
    """Contents of the control-system block (VHzControlSystem)."""
    measurement = get_measurement(
        SIGNALS,
        CTRL_INPUTS[2:],
        [
            ("i_c_ab", "abc2complex(i_s_abc)"),
            ("u_dc", "fmax(InputSignal(1, 0), U_DC_MIN)"),
        ],
        abc_input("i_s_abc", 0),
    )
    signals = monitor(
        SIGNALS,
        CTRL_OUTPUTS,
        MONITORED,
        [Port("w_M_ref", 1)],
        "/* The current in estimated rotor flux coordinates */\n"
        "double complex exp_j_theta = cexp(I * carg(fbk.psi_r));\n",
    )
    return vhz_control_system(
        SIGNALS, NAME, CTRL_INPUTS, measurement, _vhz_controller(), signals
    )


VHZ_BLOCK = control_block(
    NAME,
    "Observer-based V/Hz control of an induction machine drive (VHzControlSystem "
    "with ObserverBasedVHzController). "
    "The speed reference is in mechanical rad/s.",
    CTRL_INPUTS,
    CTRL_OUTPUTS,
    control_system,
    "ObserverBasedVHzController",
    cls="VHzControlSystem",
)
