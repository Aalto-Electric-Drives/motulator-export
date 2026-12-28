"""Simulation of PLECS models via the XML-RPC interface of PLECS Standalone."""

import xmlrpc.client
from pathlib import Path
from typing import Any

import numpy as np

URL = "http://localhost:1080/RPC2"  # Default port of the RPC interface of PLECS


def simulate_plecs(
    path: str | Path,
    t_eval: np.ndarray,
    mdl_outputs: list[str],
    ctrl_outputs: list[str],
) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
    """
    Simulate the PLECS model via the XML-RPC interface of PLECS Standalone.

    Parameters
    ----------
    path : str | Path
        Path of the model file.
    t_eval : ndarray
        Output times (s).
    mdl_outputs, ctrl_outputs : list[str]
        Names of the signals in the output ports "mdl" and "ctrl".

    Returns
    -------
    mdl : dict[str, ndarray]
        System-model signals and the time "t".
    ctrl : dict[str, ndarray]
        Controller signals and the time "t".

    """
    path = Path(path).resolve()
    server = xmlrpc.client.ServerProxy(URL)
    # Close the model first, since loading a model that is already open (e.g., in
    # the PLECS window) does not reload it from the file
    try:
        server.plecs.close(path.stem)
    except xmlrpc.client.Fault:
        pass
    server.plecs.load(str(path))
    opts: dict[str, Any] = {"SolverOpts": {"OutputTimes": [float(t) for t in t_eval]}}
    try:
        res: Any = server.plecs.simulate(path.stem, opts)
    finally:
        server.plecs.close(path.stem)
    t = np.array(res["Time"])
    values = np.array(res["Values"])
    n_mdl = len(mdl_outputs)
    if values.shape[0] != n_mdl + len(ctrl_outputs):
        raise RuntimeError(f"Unexpected number of output signals: {values.shape}")
    mdl = {"t": t, **dict(zip(mdl_outputs, values[:n_mdl], strict=True))}
    ctrl = {"t": t, **dict(zip(ctrl_outputs, values[n_mdl:], strict=True))}
    return mdl, ctrl
