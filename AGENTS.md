# AGENTS.md

This file provides guidance to AI coding agents working with code in this repository.

## Commands

Development uses a virtual environment in `.venv` (pyright is configured to use it). Install with `pip install -e ".[dev]"`.

- Lint and format: `pre-commit run --all-files`
- Type check: `pyright`
- Run the tests (require gcc): `pytest`
- Rewrite the libraries after a change in the netlists, the writers, the C or MATLAB port, or the MATLAB classes (`tests/test_library.py` checks them): `python -m motulator_export.plecs._library` and `python -m motulator_export.simulink._library`
- Compare with PLECS (requires PLECS Standalone with the RPC interface on port 1080): `python examples/ipmsm_2kw_fvc.py`
- Compare with Simulink (requires MATLAB, a C compiler for `mex`, and the MATLAB Engine API for Python): `python examples/ipmsm_2kw_fvc_simulink.py`, or with MATLAB Function blocks (no compiler needed) `python examples/ipmsm_2kw_fvc_simulink.py --matlab`
- Run the tests in MATLAB (several minutes, before a release): `pytest tests/test_matlab_function.py`
- Compare the native simulation with *motulator*: `python examples/native/plot_2kw_ipmsm_fvc.py`
- Build the documentation (requires `pip install -e ".[doc]"`): `sphinx-build -b html docs/source docs/build/html`

## Architecture

The README of each folder describes its files and structure.

- `motulator_export/_common.py` has the parts shared by the exports and the native simulation, e.g., `StepSignal`, the references and the gate enable read from the *motulator* objects, and the checks of the supported systems.
- `motulator_export/plecs/` writes the PLECS models. `_sm.py`, `_im.py`, and `_grid.py` are the writers of the system types, and `export_values` in them gives the parameters of the control system as a nested dict, which the Simulink export and the native simulation use too.
- The control systems are netlists (`plecs/_netlist.py`, `plecs/_control.py`, and the modules `plecs/_*_control.py`), which are rendered both in PLECS and in Simulink. Each class of *motulator* is a block with a mask of the arguments of its class, nested as in *motulator*. The mask of the control system has its parts as structs (`TOP_ARGS`), named as in the examples of *motulator* (e.g., `vector_ctrl`, `speed_ctrl`, and `pwm`). Use `_netlist.preview` to draw a layout when changing the layout hints.
- `motulator_export/c/` is the C port of the control algorithms, run by the C-Script blocks of PLECS, the S-functions of Simulink, and the native simulation. It follows the code of *motulator* closely, including the order of the state updates. A change in the control algorithms of *motulator* is mirrored here.
- `motulator_export/matlab/` is the MATLAB port of the C port, run by the MATLAB Function blocks of Simulink. A change in the C port is mirrored here. The code must be valid for the code generation (fixed sizes and types, complex variables complex from their initialization).
- `motulator_export/simulink/` has the Simulink library and the MATLAB classes of *motulator* (the package `+motulator`), with which a MATLAB script builds a model as a *motulator* script builds the system. `write_model` writes such a script. The files in `library/` are written by `_library.py`, and MATLAB builds the library from them.
- `motulator_export/native/` simulates a system in C with the interface and the results of `Simulation` of *motulator*. The C sources are in `c/`: the simulation loop with the solver, the converter, and the PWM in `sim.c`, and the system models in `drive.c` and `grid.c`. A change in the corresponding parts of *motulator* is mirrored there.
- `tests/` compares the C port, the netlists executed as S-functions, and the native simulation with *motulator* step by step, without PLECS and MATLAB. `systems.py` builds the systems of the tests.
- `examples/` has the comparison scripts and the models that they write, and `examples/native/` the gallery of the documentation.
- `docs/` is the documentation for the users. Keep its pages short. The implementation details belong to the READMEs of the folders.

After changing the writers or the ports, rewrite the models by running the example scripts, and check that the differences stay at the level of the tables in `motulator_export/plecs/README.md` and `motulator_export/simulink/README.md`.

## Conventions

- Follow the conventions of *motulator*: peak-valued complex space vectors, SI units, NumPy-style docstrings, and line length 88.
- Import only from the public modules of *motulator*. The few exceptions are the default gains of the observers, which the exports compare with those of the control system.
- The package requires one minor release of *motulator* (the bounds in `pyproject.toml`), since a new release may change its API. An update to a new release raises both bounds and the version in `docs/source/index.md` and `docs/source/guide/getting_started.md`. The comparisons with PLECS and Simulink and the run times of the native simulation (`docs/source/guide/native.md`) are then rerun, and their tables updated.
- Releases: a GitHub release (tag `vX.Y.Z`, the version of `pyproject.toml`) publishes the package to PyPI (`.github/workflows/publish.yml`).
- PLECS: the schematic coordinates are chosen so that the wires do not cross and the labels are below the blocks. Only the signals fed back to the control system are measured with meters. The other signals use PLECS probes.
- Simulink: the blocks are aligned with the ports they connect to (`motulator.internal.align`), and the feedback lines are drawn through given corners (`motulator.internal.route`). The code of `+motulator` runs only in MATLAB, so keep it simple and have the changes checked there (`tests/test_matlab_function.py`).
