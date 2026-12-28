"""
Control of grid converters: each class is a block.

The control systems mirror the classes of motulator as a hierarchy of blocks, each
with a mask of the arguments of its class (see `_control`):

- GridConverterControlSystem (the masked subsystem of the control system),
  containing the blocks of its methods (`get_measurement` and `modulate`), the
  monitored signals, the `PWM`, and the inner controller
- Grid-following control: CurrentVectorController, containing the
  `CurrentReferenceGenerator`, the `CurrentController`, and the `PLL`
- Grid-forming control: ObserverBasedGridFormingController, containing the
  `DisturbanceObserver`, the `CurrentLimiter`, and the blocks of its `compute_output`
  before and after the current limiter: the correction of the reactive current, and
  the current reference from the limited active-power reference and the voltage
  reference

The signal vectors are defined in `gfl_current_vector.h` and `gfm_observer.h`.

"""

from motulator_export.plecs._common import ENABLE
from motulator_export.plecs._control import (
    SAMPLING,
    T_S,
    Signals,
    abc_input,
    c_to_matlab,
    checks,
    complex_in,
    complex_out,
    control_block,
    current_limiter,
    get_measurement,
    grid_converter_control_system,
    mask_params,
    monitor,
    part,
    pcc_voltage_input,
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

GFL_SIGNALS = Signals(
    ("common.c", "gfl_current_vector.c"),
    ("gfl_current_vector.h",),
    {
        "meas": ("GridMeasurements", "grid_measurements"),
        "fbk": ("GFLFeedbacks", "gfl_feedbacks"),
        "ref": ("GFLReferences", "gfl_references"),
    },
    "sfun_gfl",
)
GFM_SIGNALS = Signals(
    ("common.c", "gfm_observer.c"),
    ("gfm_observer.h",),
    {
        "meas": ("GFMMeasurements", "gfm_measurements"),
        "fbk": ("GFMFeedbacks", "gfm_feedbacks"),
        "ref": ("GFMReferences", "gfm_references"),
    },
    "sfun_gfm",
)

# Names of the control-system blocks, their inputs, and the monitored signals (mask
# probes)
GFL_NAME = "Grid-following control"
GFL_INPUTS = [
    Port(ENABLE, 1),
    Port("p_g_ref", 1),
    Port("q_g_ref", 1),
    Port("i_c_abc", 3),
    Port("u_g_line", 2),
    Port("u_dc", 1),
]
GFL_OUTPUTS = {
    "Power (p_g_ref, p_g, q_g_ref, q_g)": ["p_g_ref", "p_g", "q_g_ref", "q_g"],
    "Current (i_c_d_ref, i_c_d, i_c_q_ref, i_c_q)": [
        "i_c_d_ref",
        "i_c_d",
        "i_c_q_ref",
        "i_c_q",
    ],
    "PLL (u_g, w_g, theta_c)": ["u_g", "w_g", "theta_c"],
}
GFM_NAME = "Grid-forming control"
GFM_INPUTS = [
    Port(ENABLE, 1),
    Port("p_g_ref", 1),
    Port("v_c_ref", 1),
    Port("i_c_abc", 3),
    Port("u_g_line", 2),
    Port("u_dc", 1),
]
GFM_OUTPUTS = {
    "Power (p_g_ref, p_g, q_g)": ["p_g_ref", "p_g", "q_g"],
    "Voltage (v_c_ref, v_c)": ["v_c_ref", "v_c"],
    "Current (i_c_d_ref, i_c_d, i_c_q_ref, i_c_q)": [
        "i_c_d_ref",
        "i_c_d",
        "i_c_q_ref",
        "i_c_q",
    ],
    "Angle (theta_c)": ["theta_c"],
}


# %%
def _compute_standby_output(
    sig: Signals, ports: list[Port], standby: list[str]
) -> CBlock:
    """
    Pass through the references `ports` (the inputs named with the suffix "_in"), or
    replace them while the gates are blocked (the input enable is zero) by the C
    expressions `standby` (an element of the outputs each) of the feedback signals
    fbk, as in compute_standby_output of the controller.
    """
    if len(standby) != sum(p.width for p in ports):
        raise ValueError("The standby references must match the widths of the ports")
    inputs = [Port(ENABLE, 1), *(Port(f"{p.name}_in", p.width) for p in ports)]
    fbk = any("fbk" in e for e in standby)
    if fbk:
        inputs.append(sig.port("fbk"))
    passed, replaced, m_passed, m_replaced = "", "", "", ""
    values = iter(standby)
    for k, p in enumerate(ports):
        exprs = [next(values) for _ in range(p.width)]
        for j, e in enumerate(exprs):
            passed += f"    OutputSignal({k}, {j}) = InputSignal({k + 1}, {j});\n"
            replaced += f"    OutputSignal({k}, {j}) = {e};\n"
        m_passed += f"    {p.name} = {p.name}_in;\n"
        m_exprs = "; ".join(c_to_matlab(e, inputs) for e in exprs)
        m_exprs = f"[{m_exprs}]" if p.width > 1 else m_exprs
        m_replaced += f"    {p.name} = {m_exprs};\n"
    comment = "References, or while the gates are blocked, of compute_standby_output"
    output = (
        (sig.read(len(ports) + 1, "fbk") if fbk else "")
        + f"/* {comment} */\n"
        + f"if (InputSignal(0, 0) > 0.0) {{\n{passed}}} else {{\n{replaced}}}\n"
    )
    mcode = MCode(
        output=f"% {comment}\nif enable > 0\n{m_passed}else\n{m_replaced}end\n",
        inputs={"fbk": sig.vector("fbk")} if fbk else {},
    )
    return CBlock(
        "compute_standby_output",
        inputs,
        [Port(p.name, p.width) for p in ports],
        sig.function_code(output),
        [],
        sig.sfunction("standby_output"),
        sample_time=None,
        mcode=mcode,
    )


# %%
# Grid-following control
def _pll() -> CBlock:
    """Phase-locked loop (PLL)."""
    mask = Mask(
        "PLL (motulator)",
        "Phase-locked loop including the PCC voltage filtering (PLL), giving the "
        "feedback signals fbk in its coordinates from the measurements. The output "
        "fbk.u_c is the realized converter voltage u_c_ab averaged over the previous "
        "and ongoing periods (GridConverterControlSystem.get_feedback).",
        [
            Param(
                "u_nom",
                "u_nom: Nominal grid voltage (V), line-to-neutral peak value",
                "observer.u_nom",
            ),
            Param(
                "w_nom",
                "w_nom: Nominal grid angular frequency (rad/s)",
                "observer.w_nom",
            ),
            Param(
                "alpha_pll", "alpha_pll: PLL bandwidth (rad/s)", "observer.alpha_pll"
            ),
            T_S,
        ],
    )
    params = mask_params(mask)
    start = checks(params, params) + "pll_init(&self, P(0, 0), P(1, 0), P(2, 0));\n"
    start += "T_s = P(3, 0);\n"
    output = (
        GFL_SIGNALS.read(0, "meas")
        + "pll_compute_output(&self, meas.i_c_ab, meas.u_g_ab, &out);\n"
        "/* Voltage for the control laws (GridConverterControlSystem.get_feedback) */\n"
        f"out.u_c = cexp(-I * out.theta_c) * {complex_in(1)};\n"
        + GFL_SIGNALS.write(0, "fbk", "out")
    )
    fbk = GFL_SIGNALS.width("fbk")
    return CBlock(
        "PLL",
        [GFL_SIGNALS.port("meas"), Port("u_c_ab", 2)],
        [Port("out", fbk)],
        GFL_SIGNALS.class_code(
            "PLL",
            start,
            output,
            "pll_update(&self, T_s, &out);\n",
            SAMPLING + "static GFLFeedbacks out;\n",
        ),
        params,
        GFL_SIGNALS.sfunction("pll"),
        mask=mask,
        mcode=MCode(
            start="self = pll_init(p.u_nom, p.w_nom, p.alpha_pll);\n",
            output="out = pll_compute_output(self, meas.i_c_ab, meas.u_g_ab);\n"
            "% Voltage for the control laws (GridConverterControlSystem.get_feedback)\n"
            "out.u_c = exp(-1i*out.theta_c)*u_c_ab;\n",
            update="self = pll_update(self, p.T_s, out);\n",
            inputs={"meas": GFL_SIGNALS.vector("meas"), "u_c_ab": COMPLEX},
            outputs={"out": GFL_SIGNALS.vector("fbk")},
            checks=required(*params),
        ),
    )


def _current_reference_generator() -> CBlock:
    """Current reference generator (CurrentReferenceGenerator)."""
    mask = Mask(
        "CurrentReferenceGenerator (motulator)",
        "Current reference generator (CurrentReferenceGenerator): the current "
        "reference i_c from the power references and the PCC voltage u_g, limited to "
        "i_max, and the power references p_g and q_g corresponding to it.",
        [
            Param(
                "i_max", "i_max: Maximum current (A), peak value", "reference_gen.i_max"
            )
        ],
    )
    start = checks(["i_max"], ["i_max"]) + "i_max = P(0, 0);\n"
    output = (
        "GFLReferences ref;\n"
        "gfl_compute_current_ref(i_max, InputSignal(0, 0), InputSignal(1, 0),\n"
        "                        InputSignal(2, 0), &ref);\n"
        "OutputSignal(0, 0) = ref.p_g;\n"
        "OutputSignal(1, 0) = ref.q_g;\n" + complex_out(2, "ref.i_c")
    )
    return CBlock(
        "CurrentReferenceGenerator",
        [Port("p_g_ref", 1), Port("q_g_ref", 1), Port("u_g", 1)],
        [Port("p_g", 1), Port("q_g", 1), Port("i_c", 2)],
        GFL_SIGNALS.function_code(output, start, "static double i_max;\n"),
        ["i_max"],
        GFL_SIGNALS.sfunction("current_reference_generator"),
        sample_time=None,
        mask=mask,
        mcode=MCode(
            output="[p_g, q_g, i_c] = gfl_compute_current_ref(p.i_max, p_g_ref, "
            "q_g_ref, u_g);\n",
            outputs={"i_c": COMPLEX},
            checks=required("i_max"),
        ),
    )


def _gfl_current_controller() -> CBlock:
    """Current controller (CurrentController)."""
    mask = Mask(
        "CurrentController (motulator)",
        "2DOF PI current controller (CurrentController) with the PCC voltage fbk.u_g "
        "as the feedforward. The inputs are the current reference and the feedback "
        "signals fbk (the current fbk.i_c and the PCC voltage fbk.u_g, and the "
        "realized voltage fbk.u_c and the angular speed fbk.w_c of the coordinates for "
        "the integral state), and the output is the voltage reference.",
        [
            Param("L", "L: Filter inductance (H)", "current_ctrl.L"),
            Param(
                "alpha_c",
                "alpha_c: Reference-tracking bandwidth (rad/s)",
                "current_ctrl.alpha_c",
            ),
            Param(
                "alpha_i",
                "alpha_i: Integral-action bandwidth (rad/s), [] = alpha_c",
                "current_ctrl.alpha_i",
            ),
            T_S,
        ],
    )
    params = mask_params(mask)
    start = (
        checks(params, ["L", "alpha_c", "T_s"])
        + "self = gfl_current_controller(P(0, 0), P(1, 0), PARAM(2));\n"
        "T_s = P(3, 0);\n"
    )
    output = (
        GFL_SIGNALS.read(1, "fbk", declare=False) + "double complex u_c_ref =\n"
        f"    complex_pi_compute_output(&self, {complex_in(0)}, fbk.i_c, fbk.u_g);\n"
        + complex_out(0, "u_c_ref")
    )
    return CBlock(
        "CurrentController",
        [Port("i_c_ref", 2), GFL_SIGNALS.port("fbk")],
        [Port("u_c", 2)],
        GFL_SIGNALS.class_code(
            "ComplexPIController",
            start,
            output,
            "complex_pi_update(&self, T_s, fbk.u_c, fbk.w_c);\n",
            SAMPLING + "static GFLFeedbacks fbk;\n",
        ),
        params,
        GFL_SIGNALS.sfunction("current_controller"),
        mask=mask,
        mcode=MCode(
            start="self = gfl_current_controller(p.L, p.alpha_c, p.alpha_i);\n",
            output="[self, u_c] = complex_pi_compute_output(self, i_c_ref, fbk.i_c, "
            "fbk.u_g);\n",
            update="self = complex_pi_update(self, p.T_s, fbk.u_c, fbk.w_c);\n",
            inputs={"i_c_ref": COMPLEX, "fbk": GFL_SIGNALS.vector("fbk")},
            outputs={"u_c": COMPLEX},
            checks=required("L", "alpha_c", "T_s"),
        ),
    )


def _gfl_current_vector_controller() -> Subsystem:
    """Grid-following current-vector controller (CurrentVectorController)."""
    sig = GFL_SIGNALS
    layout = [sig.index("ref", n) for n in ("p_g", "q_g", "i_c", "u_c")]
    if layout != [0, 1, 2, 4]:
        raise RuntimeError("The layout of ref does not match its multiplexer")
    mask = Mask(
        "CurrentVectorController (motulator)",
        "Grid-following current-vector controller (CurrentVectorController) in the "
        "power-control mode. Its parts are structs of their arguments, passed to the "
        "blocks inside it. While the gates are blocked (the input enable is zero), the "
        "power references are zero (compute_standby_output).",
        [
            part(
                "reference_gen",
                "Reference generator (CurrentReferenceGenerator)",
                "inner_ctrl",
            ),
            part(
                "current_ctrl", "Current controller (CurrentController)", "inner_ctrl"
            ),
            part("observer", "Phase-locked loop (PLL)", "inner_ctrl"),
            T_S,
        ],
    )
    crg = "CurrentReferenceGenerator"
    return Subsystem(
        "CurrentVectorController",
        [
            Port(ENABLE, 1),
            Port("p_g_ref", 1),
            Port("q_g_ref", 1),
            sig.port("meas"),
            Port("u_c_ab", 2),
        ],
        [sig.port("fbk"), sig.port("ref")],
        [
            _pll(),
            sig.selector("fbk", "u_g"),
            _compute_standby_output(
                sig, [Port("p_g_ref", 1), Port("q_g_ref", 1)], ["0.0", "0.0"]
            ),
            _current_reference_generator(),
            _gfl_current_controller(),
            Mux(
                "Mux ref",
                [Port("p_g", 1), Port("q_g", 1), Port("i_c", 2), Port("u_c", 2)],
            ),
        ],
        [
            (ENABLE, "compute_standby_output:enable"),
            ("p_g_ref", "compute_standby_output:p_g_ref_in"),
            ("q_g_ref", "compute_standby_output:q_g_ref_in"),
            ("meas", "PLL:meas"),
            ("u_c_ab", "PLL:u_c_ab"),
            ("PLL:out", "fbk.u_g:u"),
            ("PLL:out", "CurrentController:fbk"),
            ("PLL:out", "fbk"),
            ("compute_standby_output:p_g_ref", f"{crg}:p_g_ref"),
            ("compute_standby_output:q_g_ref", f"{crg}:q_g_ref"),
            ("fbk.u_g:y", f"{crg}:u_g"),
            (f"{crg}:i_c", "CurrentController:i_c_ref"),
            (f"{crg}:i_c", "Mux ref:i_c"),
            (f"{crg}:p_g", "Mux ref:p_g"),
            (f"{crg}:q_g", "Mux ref:q_g"),
            ("CurrentController:u_c", "Mux ref:u_c"),
            ("Mux ref:y", "ref"),
        ],
        columns=[
            ["p_g_ref", "q_g_ref", "meas", "u_c_ab", ENABLE],
            ["compute_standby_output", "PLL"],
            ["fbk.u_g"],
            [crg],
            ["CurrentController"],
            ["Mux ref"],
            ["ref", "fbk"],
        ],
        align={
            "p_g_ref": "compute_standby_output:p_g_ref_in",
            "q_g_ref": "compute_standby_output:q_g_ref_in",
            f"{crg}:p_g_ref": "compute_standby_output:p_g_ref",
            "fbk.u_g:y": f"{crg}:u_g+1",
            "PLL:out": "fbk.u_g:u+2",
            "meas": "PLL:meas",
            "CurrentController:i_c_ref": f"{crg}:i_c",
            "Mux ref:u_c": "CurrentController:u_c",
            "ref": "Mux ref:y",
            "fbk": "PLL:out",
        },
        lanes={
            "Mux ref:p_g": "over:CurrentController:2",
            "Mux ref:q_g": "over:CurrentController:1",
            "Mux ref:i_c": "over:CurrentController:0",
        },
        tags=[ENABLE],
        mask=mask,
    )


GFL_MONITORED = {
    "p_g_ref": "ref.p_g",
    "p_g": "fbk.p_g",
    "q_g_ref": "ref.q_g",
    "q_g": "fbk.q_g",
    "i_c_d_ref": "creal(ref.i_c)",
    "i_c_d": "creal(fbk.i_c)",
    "i_c_q_ref": "cimag(ref.i_c)",
    "i_c_q": "cimag(fbk.i_c)",
    "u_g": "fbk.u_g",
    "w_g": "fbk.w_g",
    "theta_c": "fbk.theta_c",
}


def gfl_control_system() -> Subsystem:
    """Contents of the control-system block of grid-following control."""
    measurement = get_measurement(
        GFL_SIGNALS,
        GFL_INPUTS[3:],
        [
            ("i_c_ab", "abc2complex(i_c_abc)"),
            ("u_g_ab", "line2complex(u_g_line)"),
            ("u_dc", "fmax(InputSignal(2, 0), U_DC_MIN)"),
        ],
        abc_input("i_c_abc", 0) + pcc_voltage_input(1),
    )
    signals = monitor(GFL_SIGNALS, GFL_OUTPUTS, GFL_MONITORED, [])
    return grid_converter_control_system(
        GFL_SIGNALS,
        GFL_NAME,
        GFL_INPUTS,
        measurement,
        _gfl_current_vector_controller(),
        signals,
    )


GFL_BLOCK = control_block(
    GFL_NAME,
    "Current-vector grid-following control with a PLL in the power-control mode "
    "(GridConverterControlSystem with CurrentVectorController).",
    GFL_INPUTS,
    GFL_OUTPUTS,
    gfl_control_system,
    "CurrentVectorController",
    cls="GridConverterControlSystem",
)


# %%
# Grid-forming control
def _disturbance_observer() -> CBlock:
    """Disturbance observer (DisturbanceObserver)."""
    mask = Mask(
        "DisturbanceObserver (motulator)",
        "Disturbance observer (DisturbanceObserver), designed directly in discrete "
        "time, giving the feedback signals fbk in its coordinates from the "
        "measurements. The observer uses the voltage u_c_zoh_ab of the ongoing "
        "sampling period, and the output fbk.u_c is the voltage u_c_ab averaged over "
        "the previous and ongoing periods (GridConverterControlSystem.get_feedback).",
        [
            Param(
                "u_nom",
                "u_nom: Nominal grid voltage (V), line-to-neutral peak value",
                "u_nom",
            ),
            Param("w_nom", "w_nom: Nominal grid angular frequency (rad/s)", "w_nom"),
            Param("L", "L: Total inductance estimate (H)", "L"),
            Param("R", "R: Total series resistance estimate (Ω)", "R"),
            Param("alpha_o", "alpha_o: Observer bandwidth (rad/s)", "alpha_o"),
            T_S,
        ],
    )
    params = mask_params(mask)
    start = (
        checks(params, params)
        + "gfm_observer_init(&self, P(0, 0), P(1, 0), P(2, 0), P(3, 0), P(4, 0),\n"
        "                  P(5, 0));\n"
        "T_s = P(5, 0);\n"
    )
    output = (
        GFM_SIGNALS.read(0, "meas")
        + f"gfm_observer_compute_output(&self, {complex_in(2)}, meas.i_c_ab, &out);\n"
        "/* Voltage for the control laws (GridConverterControlSystem.get_feedback) */\n"
        f"out.u_c = cexp(-I * out.theta_c) * {complex_in(1)};\n"
        + GFM_SIGNALS.write(0, "fbk", "out")
    )
    fbk = GFM_SIGNALS.width("fbk")
    return CBlock(
        "DisturbanceObserver",
        [GFM_SIGNALS.port("meas"), Port("u_c_ab", 2), Port("u_c_zoh_ab", 2)],
        [Port("out", fbk)],
        GFM_SIGNALS.class_code(
            "GFMObserver",
            start,
            output,
            "gfm_observer_update(&self, T_s, &out);\n",
            SAMPLING + "static GFMFeedbacks out;\n",
        ),
        params,
        GFM_SIGNALS.sfunction("disturbance_observer"),
        mask=mask,
        mcode=MCode(
            start="self = gfm_observer_init(p.u_nom, p.w_nom, p.L, p.R, p.alpha_o, "
            "p.T_s);\n",
            output="out = gfm_observer_compute_output(self, u_c_zoh_ab, "
            "meas.i_c_ab);\n"
            "% Voltage for the control laws (GridConverterControlSystem.get_feedback)\n"
            "out.u_c = exp(-1i*out.theta_c)*u_c_ab;\n",
            update="self = gfm_observer_update(self, p.T_s, out);\n",
            inputs={
                "meas": GFM_SIGNALS.vector("meas"),
                "u_c_ab": COMPLEX,
                "u_c_zoh_ab": COMPLEX,
            },
            outputs={"out": GFM_SIGNALS.vector("fbk")},
            checks=required(*params),
        ),
    )


def _gfm_reactive_current_correction() -> CBlock:
    """
    Converter current with the reactive-current correction in the coordinates aligned
    with v_c (compute_output before the current limiter).
    """
    params = ["k_v_", "k_c"]
    start = checks(params, params) + "self.k_v = P(0, 0);\nself.k_c = P(1, 0);\n"
    output = (
        GFM_SIGNALS.read(1, "fbk") + "double complex i_c =\n"
        "    gfm_reactive_current_correction(&self, InputSignal(0, 0), &fbk);\n"
        + complex_out(0, "i_c")
    )
    return CBlock(
        "compute_output",
        [Port("v_c_ref", 1), GFM_SIGNALS.port("fbk")],
        [Port("i_c", 2)],
        GFM_SIGNALS.class_code("GFMController", start, output),
        params,
        GFM_SIGNALS.sfunction("reactive_current_correction"),
        sample_time=None,
        mcode=MCode(
            output="i_c = gfm_reactive_current_correction(p.k_v_, p.k_c, v_c_ref, "
            "fbk);\n",
            inputs={"fbk": GFM_SIGNALS.vector("fbk")},
            outputs={"i_c": COMPLEX},
            checks=required(*params),
        ),
    )


def _gfm_current_reference() -> CBlock:
    """
    References ref.p_g, ref.v_c, and ref.i_c (in compute_output), the active power and
    the active current being limited to the rest of the current limit.
    """
    params = ["i_max", "R_a_", "k_c"]
    start = (
        checks(params, params) + "self.i_max = P(0, 0);\n"
        "self.R_a = P(1, 0);\n"
        "self.k_c = P(2, 0);\n"
    )
    output = (
        GFM_SIGNALS.read(3, "fbk") + "GFMReferences ref = {0};\n"
        "gfm_current_reference(&self, InputSignal(0, 0), InputSignal(1, 0),\n"
        f"                      {complex_in(2)}, &fbk, &ref);\n"
        "OutputSignal(0, 0) = ref.p_g;\n"
        "OutputSignal(1, 0) = ref.v_c;\n" + complex_out(2, "ref.i_c")
    )
    return CBlock(
        "current_reference",
        [
            Port("p_g_ref", 1),
            Port("v_c_ref", 1),
            Port("i_lim", 2),
            GFM_SIGNALS.port("fbk"),
        ],
        [Port("p_g", 1), Port("v_c", 1), Port("i_c", 2)],
        GFM_SIGNALS.class_code("GFMController", start, output),
        params,
        GFM_SIGNALS.sfunction("current_reference"),
        sample_time=None,
        mcode=MCode(
            output="ref = gfm_current_reference(p.i_max, p.R_a_, p.k_c, p_g_ref, "
            "v_c_ref, i_lim, fbk);\n"
            "p_g = ref.p_g;\n"
            "v_c = ref.v_c;\n"
            "i_c = ref.i_c;\n",
            inputs={"i_lim": COMPLEX, "fbk": GFM_SIGNALS.vector("fbk")},
            outputs={"i_c": COMPLEX},
            checks=required(*params),
        ),
    )


def _gfm_voltage_reference() -> CBlock:
    """Voltage reference from the limited current reference (in compute_output)."""
    params = ["k_c", "R"]
    start = checks(params, params) + "self.k_c = P(0, 0);\nself.observer.R = P(1, 0);\n"
    output = (
        GFM_SIGNALS.read(1, "fbk")
        + "GFMReferences ref = {0};\n"
        + f"ref.i_c = {complex_in(0)};\n"
        + "gfm_voltage_reference(&self, &fbk, &ref);\n"
        + complex_out(0, "ref.u_c")
    )
    return CBlock(
        "voltage_reference",
        [Port("i_c", 2), GFM_SIGNALS.port("fbk")],
        [Port("u_c", 2)],
        GFM_SIGNALS.class_code("GFMController", start, output),
        params,
        GFM_SIGNALS.sfunction("voltage_reference"),
        sample_time=None,
        mcode=MCode(
            output="u_c = gfm_voltage_reference(p.k_c, p.R, i_c, fbk);\n",
            inputs={"i_c": COMPLEX, "fbk": GFM_SIGNALS.vector("fbk")},
            outputs={"u_c": COMPLEX},
            checks=required(*params),
        ),
    )


# Arguments of the ObserverBasedGridFormingController (without T_s)
GFM_PROMPTS = {
    "i_max": "i_max: Maximum current (A), peak value",
    "L": "L: Total inductance estimate (H)",
    "R": "R: Total series resistance estimate (Ω)",
    "u_nom": "u_nom: Nominal grid voltage (V), line-to-neutral peak value",
    "w_nom": "w_nom: Nominal grid angular frequency (rad/s)",
    "R_a": "R_a: Active resistance (Ω), [] = 0.25*u_nom/i_max",
    "k_v": "k_v: Voltage control gain, [] = alpha_o/w_nom",
    "alpha_o": "alpha_o: Observer bandwidth (rad/s)",
    "alpha_c": "alpha_c: Current-control bandwidth (rad/s)",
}
# Mask initialization: defaults and gain of ObserverBasedGridFormingController.__init__
GFM_INIT = (
    "% Defaults of R_a and k_v\n"
    "R_a_ = R_a;\n"
    "if isempty(R_a_)\n"
    "  R_a_ = 0.25*u_nom/i_max;\n"
    "end\n"
    "k_v_ = k_v;\n"
    "if isempty(k_v_)\n"
    "  k_v_ = alpha_o/w_nom;\n"
    "end\n"
    "% Current-control gain\n"
    "k_c = alpha_c*L;\n"
)


def _gfm_controller() -> Subsystem:
    """Grid-forming controller (ObserverBasedGridFormingController)."""
    sig = GFM_SIGNALS
    layout = [sig.index("ref", n) for n in ("p_g", "v_c", "i_c", "u_c")]
    if layout != [0, 1, 2, 4]:
        raise RuntimeError("The layout of ref does not match its multiplexer")
    mask = Mask(
        "ObserverBasedGridFormingController (motulator)",
        "Disturbance-observer-based grid-forming controller "
        "(ObserverBasedGridFormingController) in the power-control mode, with the "
        "transparent current limitation. The block compute_output is its "
        "compute_output before the current limiter (the correction of the reactive "
        "current), and the blocks current_reference and voltage_reference are that "
        "after it.",
        [
            *(Param(n, prompt, f"inner_ctrl.{n}") for n, prompt in GFM_PROMPTS.items()),
            T_S,
        ],
        init=GFM_INIT,
    )
    return Subsystem(
        "ObserverBasedGridFormingController",
        [
            Port(ENABLE, 1),
            Port("p_g_ref", 1),
            Port("v_c_ref", 1),
            sig.port("meas"),
            Port("u_c_ab", 2),
            Port("u_c_zoh_ab", 2),
        ],
        [sig.port("fbk"), sig.port("ref")],
        [
            _disturbance_observer(),
            _gfm_reactive_current_correction(),
            current_limiter(sig),
            _gfm_current_reference(),
            # Standby: the voltage reference equals the estimated quasi-static
            # converter voltage (the voltage reference of the measured current)
            _compute_standby_output(
                sig,
                [Port("p_g", 1), Port("v_c", 1), Port("i_c", 2)],
                ["fbk.p_g", "cabs(fbk.v_c)", "creal(fbk.i_c)", "cimag(fbk.i_c)"],
            ),
            _gfm_voltage_reference(),
            Mux(
                "Mux ref",
                [Port("p_g", 1), Port("v_c", 1), Port("i_c", 2), Port("u_c", 2)],
            ),
        ],
        [
            (ENABLE, "compute_standby_output:enable"),
            ("meas", "DisturbanceObserver:meas"),
            ("u_c_ab", "DisturbanceObserver:u_c_ab"),
            ("u_c_zoh_ab", "DisturbanceObserver:u_c_zoh_ab"),
            ("DisturbanceObserver:out", "compute_output:fbk"),
            ("DisturbanceObserver:out", "current_reference:fbk"),
            ("DisturbanceObserver:out", "compute_standby_output:fbk"),
            ("DisturbanceObserver:out", "voltage_reference:fbk"),
            ("DisturbanceObserver:out", "fbk"),
            ("v_c_ref", "compute_output:v_c_ref"),
            ("v_c_ref", "current_reference:v_c_ref"),
            ("p_g_ref", "current_reference:p_g_ref"),
            ("compute_output:i_c", "CurrentLimiter:i"),
            ("CurrentLimiter:i_lim", "current_reference:i_lim"),
            ("current_reference:p_g", "compute_standby_output:p_g_in"),
            ("current_reference:v_c", "compute_standby_output:v_c_in"),
            ("current_reference:i_c", "compute_standby_output:i_c_in"),
            ("compute_standby_output:i_c", "voltage_reference:i_c"),
            ("compute_standby_output:i_c", "Mux ref:i_c"),
            ("compute_standby_output:p_g", "Mux ref:p_g"),
            ("compute_standby_output:v_c", "Mux ref:v_c"),
            ("voltage_reference:u_c", "Mux ref:u_c"),
            ("Mux ref:y", "ref"),
        ],
        columns=[
            ["p_g_ref", "v_c_ref", "meas", "u_c_ab", "u_c_zoh_ab", ENABLE],
            ["DisturbanceObserver"],
            ["compute_output"],
            ["CurrentLimiter"],
            ["current_reference"],
            ["compute_standby_output"],
            ["voltage_reference"],
            ["Mux ref"],
            ["ref", "fbk"],
        ],
        align={
            "p_g_ref": "compute_output:v_c_ref-2",
            "v_c_ref": "compute_output:v_c_ref",
            "DisturbanceObserver:out": "compute_output:fbk+2",
            "meas": "DisturbanceObserver:meas",
            "CurrentLimiter:i": "compute_output:i_c",
            "current_reference:i_lim": "CurrentLimiter:i_lim",
            "compute_standby_output:i_c_in": "current_reference:i_c",
            "voltage_reference:i_c": "compute_standby_output:i_c",
            "Mux ref:u_c": "voltage_reference:u_c",
            "ref": "Mux ref:y",
            "fbk": "DisturbanceObserver:out",
        },
        lanes={
            "current_reference:p_g_ref": "over:compute_output:1",
            "current_reference:v_c_ref": "over:compute_output:0",
            "Mux ref:p_g": "above:1",
            "Mux ref:v_c": "above:0",
            "Mux ref:i_c": "over:voltage_reference:0",
        },
        tags=[ENABLE],
        mask=mask,
    )


GFM_MONITORED = {
    "p_g_ref": "ref.p_g",
    "p_g": "fbk.p_g",
    "q_g": "fbk.q_g",
    "v_c_ref": "ref.v_c",
    "v_c": "cabs(fbk.v_c)",
    "i_c_d_ref": "creal(conj(exp_j_theta) * ref.i_c)",
    "i_c_d": "creal(conj(exp_j_theta) * fbk.i_c)",
    "i_c_q_ref": "cimag(conj(exp_j_theta) * ref.i_c)",
    "i_c_q": "cimag(conj(exp_j_theta) * fbk.i_c)",
    "theta_c": "wrap(fbk.theta_c + carg(fbk.v_c))",
}


def gfm_control_system() -> Subsystem:
    """Contents of the control-system block of grid-forming control."""
    measurement = get_measurement(
        GFM_SIGNALS,
        GFM_INPUTS[3:],
        [
            ("i_c_ab", "abc2complex(i_c_abc)"),
            ("u_dc", "fmax(InputSignal(2, 0), U_DC_MIN)"),
            ("u_g_ab", "line2complex(u_g_line)"),
        ],
        abc_input("i_c_abc", 0) + pcc_voltage_input(1),
    )
    signals = monitor(
        GFM_SIGNALS,
        GFM_OUTPUTS,
        GFM_MONITORED,
        [],
        "/* The currents and the angle in the coordinates of v_c */\n"
        "double complex exp_j_theta = cexp(I * carg(fbk.v_c));\n",
    )
    return grid_converter_control_system(
        GFM_SIGNALS, GFM_NAME, GFM_INPUTS, measurement, _gfm_controller(), signals
    )


GFM_BLOCK = control_block(
    GFM_NAME,
    "Disturbance-observer-based grid-forming control in the power-control mode, "
    "with the transparent current limitation (GridConverterControlSystem with "
    "ObserverBasedGridFormingController).",
    GFM_INPUTS,
    GFM_OUTPUTS,
    gfm_control_system,
    "ObserverBasedGridFormingController",
    cls="GridConverterControlSystem",
)
