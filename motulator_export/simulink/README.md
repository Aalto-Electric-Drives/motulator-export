# Simulink export

Export of *motulator* systems to Simulink, corresponding to the PLECS export.
The models are built from the blocks of the Simulink library of *motulator*: each class of *motulator* is a block with a mask of the arguments of its class, in the hierarchy of *motulator*.
A model is built in MATLAB by a script that builds the system with the MATLAB classes of *motulator* (the package `+motulator`, see [MATLAB classes](#matlab-classes)), as a *motulator* script does, and `write_model` writes such a script from the *motulator* objects.
The blocks of the control systems run the same C code as in the PLECS model (the C port in `../c`), wrapped in generated C MEX S-functions.
With `code="matlab"`, they are MATLAB Function blocks running the MATLAB port of the same code (`../matlab`), and the model needs neither a C compiler nor the library (see [MATLAB Function blocks](#matlab-function-blocks)).
The system models are built from basic Simulink blocks, so no toolboxes are needed.

| System                                                                                                                                                                                                            | Example                                                                                                                                                                                                                                                                                            |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Synchronous machine drive (`SynchronousMachinePars`, or a GradNet current map with spatial harmonics), flux-vector control (also with a GradNet flux map), current-vector control, or observer-based V/Hz control | [ipmsm_2kw_fvc_simulink.py](../../examples/ipmsm_2kw_fvc_simulink.py), [pmsyrm_6kw_gn_fvc_simulink.py](../../examples/pmsyrm_6kw_gn_fvc_simulink.py), [ipmsm_2kw_cvc_simulink.py](../../examples/ipmsm_2kw_cvc_simulink.py), [ipmsm_2kw_vhz_simulink.py](../../examples/ipmsm_2kw_vhz_simulink.py) |
| Induction machine drive (constant parameters), current-vector control, flux-vector control, or observer-based or open-loop V/Hz control                                                                           | [im_2kw_cvc_simulink.py](../../examples/im_2kw_cvc_simulink.py), [im_2kw_cvc_discrete_simulink.py](../../examples/im_2kw_cvc_discrete_simulink.py), [im_2kw_fvc_simulink.py](../../examples/im_2kw_fvc_simulink.py), [im_2kw_vhz_simulink.py](../../examples/im_2kw_vhz_simulink.py)               |
| Grid converter system (LCL filter or L filter and grid inductance), grid-following or grid-forming control                                                                                                        | [gfl_10kva_lcl_simulink.py](../../examples/gfl_10kva_lcl_simulink.py), [gfm_13kva_do_simulink.py](../../examples/gfm_13kva_do_simulink.py)                                                                                                                                                         |

## Usage

The use of the models is described in the user guide ([Simulink models](https://aalto-electric-drives.github.io/motulator-export/guide/simulink.html)).
In the examples, `python examples/ipmsm_2kw_fvc_simulink.py` writes the build script `examples/simulink/build_ipmsm_2kw_fvc.m`, and with `--matlab`, `build_ipmsm_2kw_fvc_matlab.m`, which builds the model with MATLAB Function blocks.
With the MATLAB Engine API for Python, the script also builds and simulates the model and prints the maximum differences from *motulator*.
On Windows, the tests and the examples use the MinGW-w64 compiler of MATLAB (the MATLAB Support for MinGW-w64 C/C++ Compiler add-on). The compiled S-functions cannot be overwritten while they are loaded in MATLAB (`clear mex`).

## Files

| File                    | Contents                                                                                                                                                                                                   |
| ----------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `_export.py`            | `write_model` and `simulate` of the package, with the checks of the supported systems                                                                                                                      |
| `_script.py`            | Writer of the build scripts: the system with the MATLAB classes of *motulator*, from the *motulator* objects                                                                                               |
| `_library.py`           | Writer of the files of the library (`library/`): the data of the blocks of the control systems and the code of their blocks                                                                                |
| `_render.py`            | Control systems: the S-functions (or the MATLAB functions) of the blocks and the netlist rows (blocks, alignments, lines, and masks) for `motulator.internal.add_netlist`                                  |
| `_sfunction.py`         | Generator of the S-functions from the code sections of a C-Script block                                                                                                                                    |
| `_mfunction.py`         | Generator of the MATLAB functions of the MATLAB Function blocks from the MATLAB code of a block (`MCode`) and the MATLAB port, and of the functions of the parameters of the blocks of the control systems |
| `_common.py`            | The checks of the system model, the data of the blocks of the control systems, and the simulation via the MATLAB Engine API                                                                                |
| `+motulator/`           | The MATLAB classes of *motulator* (the packages `common`, `drive`, and `grid`), `motulator.build_library`, and `motulator.setup`                                                                           |
| `+motulator/+internal/` | The base class of the MATLAB classes and the builders of the library and the models: the blocks of the system models, the control-system blocks from their data (`add_netlist`), and the layout helpers    |
| `library/`              | The files written by `_library.py` (part of the package, checked by `tests/test_library.py`) and the library built from them (`motulator_lib.slx`, with the compiled S-functions)                          |

## MATLAB classes

The classes of the package `+motulator` have the names, the supported arguments, and the defaults of the classes of *motulator* (checked by `tests/test_library.py`), in the same packages (e.g., `motulator.drive.control.sm`).
The classes that *motulator* exports from several modules (e.g., `SpeedController` and `PWM`) are defined once and re-exported by functions.
The arguments are the public properties, set by name-value arguments (`motulator.internal.Object`), `[]` being `None`. The method `params` gives them as a struct, nested for the arguments that are objects.

`Simulation.build` puts the parts of the system model and the control system as structs in the model workspace, named as in the examples of *motulator* (`machine`, `mechanics`, `converter`, `vector_ctrl`, `speed_ctrl`, `pwm`, etc.), adds the blocks of the library, whose masks refer to them, and connects them (`motulator.internal.build_drive` and `build_grid`).
The references of the control system are sampled to switch at the same sampling instant as in *motulator* (`StepSignal.sampled`).
`Simulation.simulate` runs the model and returns the signals of its output ports (`SimulationResults`), which `plot` shows as the scope of the model.

## Library

`motulator.build_library` builds the library in MATLAB, on the first use by `Simulation.build`, from the files of `library/` (written by `_library.py`) and the functions of `+motulator/+internal`, which build the blocks of the system models.
The description of the built library is a hash of the inputs of the build, so a library built from other inputs is built again.
The library is registered in the Library Browser by `slblocks.m`, and the models add its folder to the MATLAB path when they are loaded (`motulator.setup`).

## S-function

The S-function defines the C-Script macros used in the code (`InputSignal`, `OutputSignal`, `ParamRealData`, `ParamDim`, `SetErrorMessage`, `ContState`, and `ContDeriv`) with the Simulink API and calls the code sections in its callbacks: the start function in `mdlStart`, the output function in `mdlOutputs`, and the update function in `mdlUpdate`.
It has the ports, the parameters, the sample time, and the continuous states of the C-Script block.
As in *motulator*, the outputs are computed from the measurements of the same sampling instant and the states are updated in `mdlUpdate`.
The state of the C code is in static variables, as in the C-Script block, so a model can contain one instance of a control system with S-functions.

## Gate enable

The first input of every control system is `enable`, the gate enable of *motulator* (see [the PLECS export](../plecs/README.md#structure-of-the-models)).
The system model of Simulink does not block the gates, so `enable` is 1 in the exported models. On the hardware, the gate enable also blocks the gates of the converter.

## MATLAB Function blocks

With `code="matlab"`, each block of a class runs a MATLAB function generated by `_mfunction.py` from the MATLAB code of the block (`MCode` in the netlists of `../plecs`) and the MATLAB port (`../matlab`), whose functions that the block uses are appended as local functions:

- The complex signals and the signal vectors (`meas`, `fbk`, and `ref`) are converted to complex numbers and structs (e.g., `meas = measurements_unpack(meas_in)`).
- The state is in persistent variables, initialized from the parameters at the first call. Each block has its own copy of them, so a model can contain several instances of a block.
- The blocks have no masks. The parameters of a block are its struct in the struct `ctrl_par`, nested as the blocks (e.g., `ctrl_par.FluxVectorController.ReferenceGenerator`).
- The struct `ctrl_par` is computed by the function of the parameters of the control system, e.g., `ctrl_par = fvc_params(vector_ctrl, speed_ctrl, pwm)`, which `params_mfunction` of `_mfunction.py` generates from the masks of the netlist, so that it gives the same parameters as the masks. An empty parameter is `NaN`, since a MATLAB Function block does not accept empty parameters.
- The lookup tables of the `ReferenceGenerator` of synchronous machines are computed by the function `sm_reference_luts.m` in the function of the parameters, and with S-functions in the mask initialization (`Mask.simulink_init`), so that the block does not compute them at its first step.
- All inputs of a MATLAB Function block have direct feedthrough. The inputs that are used only in the update of the state would close algebraic loops, so they come through Unit Delay blocks, and the update with them is done at the start of the next call, which gives the same result.
- `Simulation.build` adds the blocks to the model itself, copies the functions that they need into its folder (`motulator.internal.copy_functions`), and writes the initialization script `init_<model>.m` (`motulator.internal.write_init`), which the model runs at the start of a simulation (its callback `InitFcn`). The model therefore needs neither the library nor the package.
- Simulink resizes a MATLAB Function block when its code is set, so `motulator.internal.add_mfunction` restores the size of the layout.

The synchronous machine with a GradNet current map is a MATLAB Function block too (`mfun_gradnet_machine`), with the stator flux linkage in an Integrator block.

## Model structure

- **Control system**: a masked subsystem with the netlist of the blocks, as in the PLECS model (see [the PLECS export](../plecs/README.md#structure-of-the-models)), built by `motulator.internal.add_netlist`. The layout is computed in Python (`plecs/_netlist.py`), and the blocks are aligned with the actual ports of Simulink. The S-functions get their parameters after the lines are created and before the masks, since setting the parameters evaluates the mask of an S-function, which fails in the library.
- **Computational delay**: a Unit Delay block.
- **PWM**: a triangular carrier (Repeating Sequence, period `2*T_s`) compared with the duty ratios by a Relational Operator block. Simulink locates the switching instants by zero-crossing detection. This corresponds to `CarrierComparison` of *motulator* without the quantization of the duty ratios.
- **Converter**: the ideal two-level converter with a stiff DC bus, `u_s_ab = u_dc*q_ab`. The dead time and the threshold voltage are not modeled, but the control system can compensate for them, as on the hardware.
- **AC filter and grid** (grid converters): the LCL filter, or the L filter with the grid inductance, modeled with space vectors in stationary coordinates in a MATLAB Function block, with the states in an Integrator block. The grid voltage is generated by Sine Wave blocks.
- **References and the input `enable`**: Step blocks, or a sum of Step blocks for several steps, and Constant blocks.
- **Machine**: the flux linkages as the state (an Integrator block), and a MATLAB Function block with the currents, the voltage equations, and the torque. The synchronous machine is modeled in rotor coordinates, and the induction machine with the inverse-Γ model in stator coordinates.
- **Mechanics**: integrators for the speed and the angle (`MechanicalSystem` without friction), or for the angle only (`ExternalRotorSpeed`), starting from the state of the mechanics of *motulator*.
- **Solver**: `ode45` (Dormand–Prince) with the relative tolerance of 1e-6 and the maximum step `T_s`, as in PLECS.
- **Outputs**: the output ports `mdl` (the signals of the system model) and `ctrl` (the monitored signals), and a scope.

## Agreement with *motulator*

Maximum differences (Simulink − *motulator*) printed by the comparison scripts, with *motulator* 0.32.0 and MATLAB R2026b with gcc 14.2 on Linux (2026-12-28), at the level of the PLECS models (cf. [the PLECS export](../plecs/README.md#agreement-with-motulator)).

| Script                                 | System model                               | Control system                                               |
| -------------------------------------- | ------------------------------------------ | ------------------------------------------------------------ |
| `ipmsm_2kw_fvc_simulink.py`            | w_M 9.5e-7, tau_M 2.5e-6, i_s_ab 1.1e-6    | w_M 3.1e-6, tau_M 2.3e-6, tau_M_ref 2.4e-6, psi_s_ref 1.1e-8 |
| `ipmsm_2kw_cvc_simulink.py`            | w_M 1.8e-5, tau_M 1.3e-5, i_s_ab 5.3e-6    | w_M 1.5e-5, tau_M 1.3e-5, tau_M_ref 1.3e-5, i_q_ref 5.0e-6   |
| `ipmsm_2kw_cvc_simulink.py --discrete` | w_M 1.8e-5, tau_M 1.3e-5, i_s_ab 5.4e-6    | w_M 1.5e-5, tau_M 1.3e-5, tau_M_ref 1.3e-5, i_q_ref 5.1e-6   |
| `ipmsm_2kw_vhz_simulink.py`            | w_M 2.1e-5, tau_M 1.1e-5, i_s_ab 1.0e-5    | w_c 6.6e-5, tau_M 1.1e-5, tau_M_ref 1.8e-6, psi_s 1.2e-8     |
| `im_2kw_cvc_simulink.py`               | w_M 1.3e-5, tau_M 8.8e-6, i_s_ab 2.5e-6    | w_M 1.1e-5, tau_M 8.8e-6, tau_M_ref 9.0e-6, psi_r 3.9e-8     |
| `im_2kw_cvc_discrete_simulink.py`      | w_M 0, tau_M 2.0e-6, i_s_ab 3.7e-6         | w_M 1.8e-4, tau_M 1.3e-6, tau_M_ref 1.8e-15, psi_r 5.3e-8    |
| `im_2kw_fvc_simulink.py`               | w_M 5.1e-5, tau_M 3.7e-5, i_s_ab 4.0e-5    | w_M 4.7e-5, tau_M 3.6e-5, tau_M_ref 3.8e-5, psi_s_ref 5.8e-8 |
| `im_2kw_vhz_simulink.py`               | w_M 1.9e-6, tau_M 5.4e-6, i_s_ab 2.2e-6    | w_s 6.6e-6, tau_M 5.7e-6, tau_M_ref 2.0e-7, psi_s 1.8e-8     |
| `im_2kw_vhz_simulink.py --open-loop`   | w_M 2.5e-5, tau_M 2.8e-5, i_s_ab 1.0e-5    | w_s 0, u_s_ref 0, i_sd 3.7e-6, i_sq 9.5e-6                   |
| `pmsyrm_6kw_gn_fvc_simulink.py`        | w_M 5.4e-5, tau_M 2.5e-4, i_s_ab 9.6e-5    |                                                              |
| `gfl_10kva_lcl_simulink.py`            | i_c_ab 3.1e-6, i_g_ab 2.1e-6, i_c_a 3.1e-6 | p_g 1.3e-3, q_g 7.4e-4, u_g 0, w_g 8.5e-13                   |
| `gfm_13kva_do_simulink.py`             | i_c_ab 1.2e-6, i_c_a 1.2e-6                | p_g 5.1e-4, q_g 4.0e-4, v_c 3.0e-6, theta_c 1.8e-8           |

In these comparisons, the MATLAB Function blocks (`--matlab`) changed the maximum differences by less than 1 %.
In `pmsyrm_6kw_gn_fvc_simulink.py` and `im_2kw_fvc_simulink.py`, the differences are larger, as in the PLECS models.

## Run times

Run times of the simulation of the IPMSM drive (`ipmsm_2kw_fvc_simulink.py`, 1.2 s) with `sim` on a laptop with MATLAB R2026b, in a new MATLAB session with an empty cache folder (the times vary by about 30 % between the runs):

| Simulation                                         | S-functions | MATLAB Function blocks |
| -------------------------------------------------- | ----------: | ---------------------: |
| First after loading the model (compiles the model) |        10 s |                   20 s |
| Later, normal mode                                 |       2–3 s |                  2–3 s |
| Later, accelerator mode                            |         2 s |                    2 s |

The normal mode takes about 100 000 solver steps, mostly at the switching instants located by the zero-crossing detection.
The first simulation with MATLAB Function blocks compiles them just in time.
Most of the run time of a comparison script is the start of MATLAB, the build of the model, and the first simulation.

## Tests

- `tests/test_control.py` generates the S-functions of the blocks, compiles them with gcc against a mock of the Simulink API (`tests/simulink_mock`), and executes them in closed-loop simulations of *motulator*, with the parameters computed from the model initialization through the masks (`tests/matlab.py`). The results agree with *motulator* to about 1e-12 relative to the signal magnitudes.
- `tests/test_simulink.py` compares the S-function of the machine model with a GradNet current map with *motulator*.
- `tests/test_library.py` checks that the files of `library/` are up to date and that the MATLAB classes have the defaults of *motulator*.
- `tests/test_matlab_function.py` (with the MATLAB Engine API) checks that the MATLAB Function blocks give the outputs of the S-functions (see [the MATLAB port](../matlab/README.md)), builds the library and the models of the examples, and compares their simulations with the native simulation. Run it before a release.
