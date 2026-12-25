# Supported systems

| Feature                                                                    | PLECS  | Simulink | Native |
| -------------------------------------------------------------------------- | :----: | :------: | :----: |
| Synchronous machine drives: flux-vector control (also with GradNet models) |  yes   |   yes    |  yes   |
| Synchronous machine drives: current-vector control                         |  yes   |   yes    |  yes   |
| Synchronous machine drives: observer-based V/Hz control                    |  yes   |   yes    |  yes   |
| Induction machine drives: current-vector control                           |  yes   |   yes    |  yes   |
| Induction machine drives: flux-vector control                              |  yes   |   yes    |  yes   |
| Direct discrete-time current control (`discrete=True`)                     |  yes   |   yes    |  yes   |
| Torque-control mode (`VectorControlSystem` without `speed_ctrl`)           |  yes   |   yes    |  yes   |
| External rotor speed (`ExternalRotorSpeed`)                                |  yes   |   yes    |  yes   |
| Initial speed estimate of the observer (`vector_ctrl.observer.w_M`)        |  yes   |   yes    |  yes   |
| Induction machine drives: observer-based and open-loop V/Hz control        |  yes   |   yes    |  yes   |
| Grid-following control                                                     |  yes   |   yes    |  yes   |
| Grid-forming control (disturbance observer)                                |  yes   |   yes    |  yes   |
| Stiff DC bus                                                               |  yes   |   yes    |  yes   |
| Capacitive DC bus (`DCBus`)                                                | drives |    no    |  yes   |
| Diode bridge feeding the DC bus, through an L filter from the grid         | drives |    no    |  yes   |
| Dead time and threshold voltage of the converter                           | drives |    no    |  yes   |
| Their compensation in the control system (drives)                          |  yes   |   yes    |  yes   |
| Single update in the PWM of the control system (`PWM(single_update=True)`) |  yes   |   yes    |  yes   |
| Single update in the system model (`single_update`)                        |  yes   |    no    |  yes   |
| Gate blocking (`set_enable`)                                               |  yes   |    no    |  yes   |

The drives can be sensorless or sensored, and the induction machine models have constant parameters (`InductionMachineInvGammaPars`, or `InductionMachinePars` with a constant `L_s`) and a resistive cage (the rotor resistance, which can also be given as a `CageImpedance` without inductances). The induction machine controllers take constant parameters as well (`InductionMachineInvGammaPars`, or `InductionMachinePars` with a constant `L_s` and a resistance `R_r`, not a `CageImpedance`), and they use the default observer gain (`k_o=None`) without the stator resistance adaptation (`R_s_adaptation=None`). The exports and the native simulation have their own implementations of the classes of *motulator*, so own subclasses are not supported as the system model, the control system, or their parts (e.g., the machine parameters or an observer). The V/Hz curve of open-loop V/Hz control (`OpenLoopVHzController`) is affine, e.g., `lambda w_s: 1j*w_s*psi_s_nom`. Sensored control needs the position sensor (synchronous machine) or the speed sensor (induction machine) in the system model (`sensors` of `Drive`). The sensors are ideal, and the currents are sampled at the carrier extrema (no `sampling_delay` of the modulator). Other configurations raise `NotImplementedError` (or `ValueError` for a missing sensor) when the model is written or the native simulation is created.

**PLECS and Simulink.** The converter uses carrier comparison (`modulator=CarrierComparison()`) with the computational delay of one sampling period. Grid-following control is supported with an LCL filter without resistances and grid impedance, and grid-forming control with an L filter and the grid inductance, without the grid resistance. The grid voltage is balanced, with constant magnitude and frequency. The Simulink control systems support the standby while the gates are blocked, but the Simulink system model does not block the gates, so a system with gate blocking cannot be exported to Simulink. In PLECS, gate blocking is not supported with the GradNet machine model.

**Native simulation.** It is more general: it also supports gate blocking (also with a function of time as the gate enable), the zero-order hold (the default of *motulator*), other computational delays, both filters with their resistances and the grid impedance with either control, grid voltages that vary in time (e.g., voltage dips and unbalance), and the friction of the mechanics as a function of the speed.

**MATLAB classes.** The Simulink models are built with these MATLAB classes of *motulator* (see [](simulink.md)). `VoltageSourceConverter` models the carrier comparison (`modulator=CarrierComparison()` of *motulator*), and `StepSignal` is that of *motulator-export*:

| Package                                         | Classes                                                                                                                                                                                                                                                                                                                      |
| ----------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `motulator.drive.model`                         | `SynchronousMachinePars`, `SaturatedSynchronousMachinePars`, `SpatialSaturatedSynchronousMachinePars`, `InductionMachinePars`, `InductionMachineInvGammaPars`, `SynchronousMachine`, `InductionMachine`, `MechanicalSystem`, `ExternalRotorSpeed`, `VoltageSourceConverter`, `Sensor`, `DriveSensors`, `Drive`, `Simulation` |
| `motulator.drive.control.sm`                    | `FluxVectorControllerCfg`, `FluxVectorController`, `CurrentVectorControllerCfg`, `CurrentVectorController`, `ObserverBasedVHzControllerCfg`, `ObserverBasedVHzController`, `SpeedController`, `VectorControlSystem`, `VHzControlSystem`, `PWM`, `InverterNonlinearity`                                                       |
| `motulator.drive.control.im`                    | `CurrentVectorControllerCfg`, `CurrentVectorController`, `FluxVectorControllerCfg`, `FluxVectorController`, `ObserverBasedVHzControllerCfg`, `ObserverBasedVHzController`, `OpenLoopVHzController`, `SpeedController`, `VectorControlSystem`, `VHzControlSystem`, `PWM`, `InverterNonlinearity`                              |
| `motulator.grid.model`                          | `LCLFilter`, `LFilter`, `ThreePhaseSource`, `VoltageSourceConverter`, `GridConverterSystem`, `Simulation`                                                                                                                                                                                                                    |
| `motulator.grid.control`                        | `CurrentVectorControllerCfg`, `CurrentVectorController`, `ObserverBasedGridFormingControllerCfg`, `ObserverBasedGridFormingController`, `GridConverterControlSystem`, `PWM`, `InverterNonlinearity`                                                                                                                          |
| `motulator.drive.utils`, `motulator.grid.utils` | `BaseValues`, `NominalValues`, `StepSignal`                                                                                                                                                                                                                                                                                  |
