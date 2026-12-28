# PLECS export

Export of *motulator* systems to PLECS Standalone models (`write_model` and `simulate` of `motulator_export.plecs`).
The system model is built from the native blocks of PLECS, and the control system runs the C port of the *motulator* control algorithms (`../c`) in C-Script blocks.
The control systems are described as netlists, which the Simulink export renders too (see [the Simulink export](../simulink/README.md)).
The parts shared with the Simulink export and the native simulation, e.g., the step signals, the gate enable, and the checks of the PWM, are in `../_common.py`.
The example scripts are in [examples/](../../examples/README.md).

## Files

| File                                                                                                                                                                           | Contents                                                                                                                                                                                                                                                       |
| ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `_export.py`                                                                                                                                                                   | `write_model` and `simulate` of the package for all the system types, dispatching to the writers below                                                                                                                                                         |
| `_sm.py`, `_im.py`, `_grid.py`                                                                                                                                                 | Writers of the synchronous machine drives, the induction machine drives, and the grid converter systems: the checks, the parameters, the schematic, and `simulate`                                                                                             |
| `_drive.py`                                                                                                                                                                    | Building blocks of the drives: the mechanics, the speed controller values, and the scope                                                                                                                                                                       |
| `_common.py`                                                                                                                                                                   | Building blocks of all the models: the control-system block (`ControlBlock`), the C-Script code helpers, the PWM, the converter, the DC bus, and the model file                                                                                                |
| `_schematic.py`                                                                                                                                                                | PLECS file format: the schematic writer `_Schematic`, the probes, the scopes, the masks, and the C-Script parameters                                                                                                                                           |
| `_rpc.py`                                                                                                                                                                      | Simulation via the XML-RPC interface of PLECS Standalone                                                                                                                                                                                                       |
| `_netlist.py`                                                                                                                                                                  | Netlists of the control systems (C blocks, selectors, multiplexers, tags, and subsystems) and their layout engine for PLECS and Simulink                                                                                                                       |
| `_render.py`                                                                                                                                                                   | PLECS rendering of the netlists                                                                                                                                                                                                                                |
| `_control.py`                                                                                                                                                                  | Blocks shared by the control methods (`PWM`, `SpeedController`, `SpeedObserver`, `CurrentLimiter`, `RateLimiter`) and the top-level control systems                                                                                                            |
| `_sm_control.py`, `_sm_cvc_control.py`, `_sm_vhz_control.py`, `_im_control.py`, `_im_fvc_control.py`, `_im_vhz_control.py`, `_im_open_loop_vhz_control.py`, `_grid_control.py` | Control methods: flux-vector control, current-vector control, and observer-based V/Hz control of synchronous machines and of induction machines, open-loop V/Hz control of induction machines, and grid-following and grid-forming control, each class a block |
| `_library.py`                                                                                                                                                                  | The library `motulator_lib.plecs` (the control systems and the GradNet machine), written by `python -m motulator_export.plecs._library`                                                                                                                        |

## Structure of the models

### Control system

- Each class of *motulator* is a block, nested as in *motulator*: a masked subsystem with the arguments of its class, containing a C-Script block that runs the C code of the class. The masks of the composite classes pass the arguments to the blocks inside them and resolve the defaults, as the constructors of *motulator* do.
- `VectorControlSystem` contains the measurements (`get_measurement`), the `PWM` (with `compute_output` and `get_realized_voltages`), the `SpeedController`, the vector controller, `modulate` (the voltage reference in stationary coordinates, its angle advanced by `k_comp*T_s*w_c`), and the monitored signals. `VHzControlSystem` has the `RateLimiter` of the speed reference instead of the speed controller, and `GridConverterControlSystem` only the inner controller.
- The vector controllers contain their reference generator, control law, and observer. With the `DiscreteCurrentController` (`current_ctrl.discrete`), the current controller uses the limited voltage reference of the PWM (the output `u_c_lim_ab` of the `PWM`), and `k_comp` is zero.
- In the torque-control mode (without the speed controller), the control systems have their own blocks (e.g., `Flux-vector control (torque)`), whose second input is the torque reference.
- The V/Hz curve of the `OpenLoopVHzController` is affine, `u_s_ref = u_0 + k*w_s`, and given by its coefficients (`vhz_curve` of `_im.py`).
- The first input is `enable`, the gate enable of *motulator* (`ctrl.set_enable`), a Constant or a Step block. While it is zero, the gates are blocked, and the control system runs in standby as in *motulator*: in a drive, the observers run on their open-circuit model, and the vector controllers compute their output for zero torque (the block `standby`). In a grid converter, the block `compute_standby_output` gives the standby references. After the release, a sensorless drive catches the rotating machine with a flying start.
- The mask of the control system has its parts as structs, named as in the examples of *motulator*: `vector_ctrl`, `speed_ctrl`, and `pwm` of `VectorControlSystem`, `vhz_ctrl`, `slew_rate`, and `pwm` of `VHzControlSystem`, and `inner_ctrl` and `pwm` of `GridConverterControlSystem`. The structs are nested as the classes (e.g., `vector_ctrl.reference_gen`) and defined in the initialization commands of the model, `[]` being `None`. The sampling period is that of the inner controller (e.g., `vector_ctrl.T_s`), and the struct `observer` also has the initial speed estimate `w_M`.
- The measurements, the feedback signals, and the references are signal vectors (`meas`, `fbk`, and `ref`, defined in the C headers, e.g., `../c/sm_flux_vector.h`), whose fields are selected by Signal Selector blocks (e.g., `fbk.w_M`) where *motulator* accesses them. Goto and From blocks distribute the input `enable` and the signals used in many places.

### PWM and converter

- The references and the load torque are Step or Constant blocks. Several steps are vector parameters of one Step block, summed by a Gain block.
- The control system samples its inputs with the period `T_s`, and a Delay block models the computational delay of one sampling period.
- The Symmetrical PWM block of PLECS (regular sampling, carrier frequency `1/(2*T_s)` with double update and `1/T_s` with single update) gives the gate signals of the IGBT converter of PLECS with ideal IGBTs and diodes. They are multiplied by the sampled gate enable, so that the switches are off while the gates are blocked.
- The PWM corresponds to the carrier comparison of *motulator* (`CarrierComparison`), except that the quantization of the duty ratios is not modeled. The scripts therefore use a fine quantization in *motulator* (`CarrierComparison(N=2**24)`). With the default quantization of 4096 levels, the differences are about 1e-2.
- With the dead time of the converter (`t_d`), the Blanking Time block delays the turn-on of the switches. With the threshold voltage of the power semiconductor devices (`u_th`), the converter is the IGBT converter with parasitics, whose forward voltages are `u_th` (without on-resistances).
- The struct `pwm` has the arguments of `PWM` and those of its duty-ratio error model `InverterNonlinearity`. The current direction in the error model is `np.sign` (`pwm.i_0 = 0`) or `tanh(i/i_0)`.

### System model

- The synchronous machine is the PLECS permanent-magnet synchronous machine with the voltage-behind-reactance model, which suits the blocked gates, or a subsystem that looks like it for the GradNet current map: a C-Script block computes the currents and the torque, which are injected with controlled sources.
- The induction machine is the PLECS squirrel-cage induction machine, parametrized as the T model with zero rotor leakage inductance, which is identical to the inverse-Γ model.
- The machine starts from the speed and the angle of the mechanics of *motulator*. The external rotor speed (`ExternalRotorSpeed`) is imposed by a Controlled Rotational Speed source, the moment of inertia of the machine being zero.
- The DC bus of a drive is a DC voltage source or a capacitor (`DCBus`), which can be fed from a diode bridge through an L filter from the grid.
- The AC filter of a grid converter is an LCL filter or an L filter with its series resistance and the grid inductance, with the grid as three AC voltage sources.
- The circuits are not grounded, so there is no zero-sequence path, as in the space-vector models of *motulator*.
- Voltmeters and ammeters are used only for the signals fed back to the control system. The AC voltages are measured line to line. The other signals are measured with PLECS probes.
- A model written with `outputs=True` has the output ports `mdl` (the signals of the system model) and `ctrl` (the monitored signals), through which `simulate` gets the signals via the RPC interface.

## Library

The library `motulator_lib.plecs` has the blocks of the control systems (`CONTROL_BLOCKS` of `_library.py`) and the GradNet machine as in the self-contained models. It is part of the package, and `tests/test_library.py` checks that it is up to date. Rewrite it with `python -m motulator_export.plecs._library` after a change in the netlists or the writers.

- The C-Script blocks of the library include the C sources by paths relative to the library (`../c`), also when the blocks are used in a model in another folder.
- With `library=True`, the model refers to the blocks by Model References (`_add_reference` of `_common.py`), with the path of the library relative to the model, which need no settings of PLECS. The results equal those of the self-contained models exactly.
- The Library Browser shows the mask types of the blocks, so the mask types of the control systems are their names (e.g., `Flux-vector control (motulator)`).

## Agreement with *motulator*

Maximum differences (PLECS − *motulator*) printed by the example scripts, with *motulator* 0.32.0 and PLECS 5.0 (2026-12-28).
*motulator* uses the tolerances of 1e-9, and PLECS the variable-step Dormand–Prince solver with the relative tolerance of 1e-6 and the maximum step `T_s`.
After a change in the writers or the C port, regenerate the models by running the scripts and check that the differences stay at this level.

| Script                           | System model                               | Control system                                               |
| -------------------------------- | ------------------------------------------ | ------------------------------------------------------------ |
| `ipmsm_2kw_fvc.py`               | w_M 9.5e-7, tau_M 2.5e-6, i_s_ab 1.1e-6    | w_M 3.1e-6, tau_M 2.3e-6, tau_M_ref 2.4e-6, psi_s_ref 1.1e-8 |
| `ipmsm_2kw_fvc.py --diode`       | w_M 8.7e-6, tau_M 5.8e-6, i_s_ab 2.6e-6    | w_M 6.8e-6, tau_M 5.9e-6, tau_M_ref 6.0e-6, psi_s_ref 1.9e-8 |
| `ipmsm_2kw_fvc.py --blocked`     | w_M 2.5e-6, tau_M 2.7e-4, i_s_ab 1.1e-4    | w_M 3.2e-6, tau_M 1.6e-4, tau_M_ref 2.4e-6, psi_s_ref 1.3e-8 |
| `ipmsm_2kw_cvc.py`               | w_M 1.8e-5, tau_M 1.3e-5, i_s_ab 5.3e-6    | w_M 1.5e-5, tau_M 1.3e-5, tau_M_ref 1.3e-5, i_q_ref 5.0e-6   |
| `ipmsm_2kw_cvc.py --blocked`     | w_M 1.9e-6, tau_M 2.4e-4, i_s_ab 1.0e-4    | w_M 3.0e-6, tau_M 8.2e-5, tau_M_ref 1.7e-6, i_q_ref 5.9e-7   |
| `ipmsm_2kw_cvc.py --discrete`    | w_M 1.8e-5, tau_M 1.3e-5, i_s_ab 5.4e-6    | w_M 1.5e-5, tau_M 1.3e-5, tau_M_ref 1.3e-5, i_q_ref 5.1e-6   |
| `ipmsm_2kw_vhz.py`               | w_M 2.1e-5, tau_M 1.1e-5, i_s_ab 1.0e-5    | w_c 6.6e-5, tau_M 1.1e-5, tau_M_ref 1.8e-6, psi_s 1.2e-8     |
| `pmsyrm_6kw_gn_fvc.py`           | w_M 5.4e-5, tau_M 2.5e-4, i_s_ab 9.6e-5    |                                                              |
| `im_2kw_cvc.py`                  | w_M 1.3e-5, tau_M 8.8e-6, i_s_ab 2.5e-6    | w_M 1.1e-5, tau_M 8.8e-6, tau_M_ref 9.0e-6, psi_r 3.9e-8     |
| `im_2kw_cvc_discrete.py`         | w_M 0, tau_M 2.0e-6, i_s_ab 3.7e-6         | w_M 1.8e-4, tau_M 1.3e-6, tau_M_ref 1.8e-15, psi_r 5.3e-8    |
| `im_2kw_fvc.py`                  | w_M 5.1e-5, tau_M 3.7e-5, i_s_ab 4.0e-5    | w_M 4.7e-5, tau_M 3.6e-5, tau_M_ref 3.8e-5, psi_s_ref 5.8e-8 |
| `im_2kw_dead_time_cvc.py`        | w_M 0.73, tau_M 1.5, i_s_ab 0.92           | w_M 2.5, tau_M 1.8, tau_M_ref 2.0, psi_r 1.4e-2              |
| `im_2kw_dead_time_cvc.py --tanh` | w_M 0.38, tau_M 1.0, i_s_ab 0.63           | w_M 2.0, tau_M 1.3, tau_M_ref 1.6, psi_r 9.7e-3              |
| `im_2kw_vhz.py`                  | w_M 1.9e-6, tau_M 5.4e-6, i_s_ab 2.2e-6    | w_s 6.6e-6, tau_M 5.7e-6, tau_M_ref 2.0e-7, psi_s 1.8e-8     |
| `im_2kw_vhz.py --open-loop`      | w_M 2.5e-5, tau_M 2.8e-5, i_s_ab 1.0e-5    | w_s 0, u_s_ref 0, i_sd 3.7e-6, i_sq 9.5e-6                   |
| `gfl_10kva_lcl.py`               | i_c_ab 3.1e-6, i_g_ab 2.1e-6, i_c_a 3.1e-6 | p_g 1.3e-3, q_g 7.4e-4, u_g 0, w_g 1.5e-12                   |
| `gfm_13kva_do.py`                | i_c_ab 1.2e-6, i_c_a 1.2e-6                | p_g 5.1e-4, q_g 4.0e-4, v_c 3.0e-6, theta_c 1.8e-8           |

The differences are in SI units. Relative to the signal magnitudes, they are about 1e-6 or below (e.g., 1e-3 W of 10 kW).

- In `pmsyrm_6kw_gn_fvc.py`, the differences are larger. They decrease with the tolerances of *motulator*.
- In `im_2kw_fvc.py`, the differences arise at the load torque step, which falls on a sampling instant: *motulator* starts a solver step there with the load torque before the step, which the error estimate of the solver hardly detects.
- With the gates blocked (`--blocked`), the differences of the current and the torque are at the level of the tolerance of 1e-4 A of the transitions of the diode states in *motulator*.
- In `im_2kw_dead_time_cvc.py`, the differences are due to the switching transients during blanking and at the zero crossings of the currents, which *motulator* does not model in detail, and the sensorless low-speed operation amplifies them. With `--tanh`, the compensation is less sensitive to these differences.
