"""Signals of the system model at the solution points, computed as arrays."""

from types import SimpleNamespace
from typing import Any

import numpy as np
from motulator.common.model import (
    DCBus,
    DiodeBridge,
    Model,
    Sensor,
    Subsystem,
    ThreePhaseSource,
    VoltageSourceConverter,
)
from motulator.drive.model import (
    ExternalRotorSpeed,
    InductionMachine,
    MechanicalSystem,
    SynchronousMachine,
)
from motulator.grid.model import LCLFilter, LFilter

Signals = dict[str, np.ndarray]


def save_signals(mdl: Model, t: np.ndarray, known: dict[Subsystem, Signals]) -> None:
    """
    Compute the outputs from the known signals and save all the signals.

    Parameters
    ----------
    mdl : Model
        Continuous-time system model.
    t : ndarray, shape (N,)
        Solution points (s).
    known : dict[Subsystem, Signals]
        States, and the switching states and voltages of the converters.

    """
    signals = {}
    for s in mdl.subsystems.values():
        fields = vars(s.out) | (vars(s.inp) if s.inp is not None else {})
        signals[s] = {name: _sample(x, t) for name, x in fields.items()} | known[s]
    # The voltages of the blocked converters are known
    plan, _ = mdl._plan((False,) * len(mdl.converters))
    for s, outgoing in plan:
        signals[s] |= _outputs(s, t, SimpleNamespace(**signals[s]))
        for target, inp, out in outgoing:
            signals[target][inp] = signals[s][out]
    mdl.save_arrays(t, signals)


def _sample(y: Any, x: np.ndarray) -> np.ndarray:
    """Constant or function of `x`, e.g., the time, at the solution points."""
    return np.array([y(x_k) for x_k in x]) if callable(y) else np.full(len(x), y)


def _outputs(subsystem: Subsystem, t: np.ndarray, x: Any) -> Signals:  # noqa: PLR0911
    """Compute the outputs from the states and the inputs."""
    s: Any = subsystem
    if isinstance(s, ThreePhaseSource):
        exp_j_theta_g = np.exp(1j * x.theta_g)
        e_g_ab = [
            s.generate_space_vector(*point)
            for point in zip(t, exp_j_theta_g, strict=True)
        ]
        return {"e_g_ab": np.array(e_g_ab), "w_g": _sample(s.w_g, t)}
    if isinstance(s, SynchronousMachine):
        exp_j_theta_m = np.exp(1j * x.theta_m)
        y = s._compute_outputs(x.psi_s_dq, x.u_s_ab, exp_j_theta_m)
        return dict(zip(("i_s_dq", "i_s_ab", "tau_M"), y, strict=True))
    if isinstance(s, InductionMachine):
        exp_j_theta_m = np.exp(1j * x.theta_m)
        y = s._compute_outputs(x.psi_s_dq, x.psi_r_dq, x.u_s_ab, exp_j_theta_m)
        return dict(zip(("i_s_dq", "i_r_dq", "i_s_ab", "tau_M"), y, strict=True))
    if isinstance(s, VoltageSourceConverter):
        u_c_ab = x.q_c_ab * x.u_dc - s.u_th * x.s_c_ab
        return {"u_c_ab": np.where(x.enabled, u_c_ab, x.u_c_ab)}
    if isinstance(s, (LFilter, LCLFilter)):
        return {"u_g_ab": s._pcc_voltage(x, x)}
    if isinstance(s, MechanicalSystem):
        return {"B_L": _sample(s.B_L, x.w_M)}
    if isinstance(s, ExternalRotorSpeed):
        return {"w_M": _sample(s.w_M, t)}
    if isinstance(s, Sensor):
        return {"y": x.x}
    if not isinstance(s, (DCBus, DiodeBridge)) and s.state is None:
        raise NotImplementedError(f"{type(s).__name__} not supported")
    return {}  # The outputs are states or given signals
