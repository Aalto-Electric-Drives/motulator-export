"""
Test the lookup of the output times of the exported models in the comparison scripts
(`Comparison.at` of `examples/_compare.py`).

Run from the repository root:

    pytest tests/test_compare.py

"""

# %%
import importlib.util
from pathlib import Path

import numpy as np
import pytest

path = Path(__file__).parents[1] / "examples" / "_compare.py"
spec = importlib.util.spec_from_file_location("_compare", path)
assert spec is not None and spec.loader is not None
compare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compare)
at = compare.Comparison.at


def test_nearest_time() -> None:
    # The time 1 has an earlier neighbor within the tolerance of 1e-12
    signals = {"t": np.array([0.0, 1 - 0.5e-12, 1.0, 2.0]), "x": np.arange(4)}
    assert at(signals, "x", np.array([0.0, 1.0, 2.0])).tolist() == [0, 2, 3]
    assert at(signals, "x", np.array([1 + 0.5e-12])).tolist() == [2]


@pytest.mark.parametrize("t", [0.5, 2.5, -1.0, np.nan, np.inf, -np.inf])
def test_missing_time(t: float) -> None:
    signals = {"t": np.array([0.0, 1.0, 2.0]), "x": np.arange(3)}
    with pytest.raises(ValueError):
        at(signals, "x", np.array([1.0, t]))


def test_no_times() -> None:
    with pytest.raises(ValueError):
        at({"t": np.array([]), "x": np.array([])}, "x", np.array([1.0]))
