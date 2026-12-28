function [blocks, version, plant] = control_blocks_matlab()
%CONTROL_BLOCKS_MATLAB Data of the blocks of the control systems of the library.
%   [BLOCKS, VERSION, PLANT] = CONTROL_BLOCKS_MATLAB() gives the data of the blocks
%   of the control systems (see motulator.internal.add_control_system), the
%   version of the data, and the parameters of the S-function of the GradNet
%   machine. Written by motulator_export.simulink._library from the
%   netlists of the control systems, not to be edited.
version = '7c0a8873c416a0fb';
plant.gradnet_params = {'double(machine.n_p)', 'double(machine.R_s)', 'double(machine.k)', 'double(machine.current_map.in_dim)', 'double(machine.current_map.mu_dim)', 'double(machine.current_map.W)', 'double(machine.current_map.b)', 'double(machine.current_map.mu_log)', 'double(machine.current_map.bias)', 'double(machine.current_map.activation)', 'double(machine.current_map.beta_log)', 'double(machine.current_map.p)', 'double(machine.current_map.in_base)', 'double(machine.current_map.out_base)'};
blocks = cell(1, 13);

% Flux-vector control
c = struct();
c.name = 'Flux-vector control';
c.sfunction = [];
c.mask_type = 'Flux-vector control (motulator)';
c.description = 'Speed control of a synchronous machine drive with flux-vector control (VectorControlSystem with FluxVectorController and SpeedController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'fvc_params';
c.params_args = {'vector_ctrl', 'speed_ctrl', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc', 'theta_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'theta_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1005.0 476.0 1035.0 490.0], {'Port', '1'}
    'signals', 'Outport', [1735.0 523.0 1765.0 537.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [265.0 235.0 405.0 325.0], {'mfun_fvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1220.0 208.0 1290.0 222.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1220.0 373.0 1290.0 387.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [495.0 108.0 565.0 122.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [265.0 143.0 335.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [265.0 198.0 335.0 212.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From standby', 'From', [495.0 403.0 565.0 417.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1220.0 428.0 1290.0 442.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1220.0 483.0 1290.0 497.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1220.0 538.0 1290.0 552.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [265.0 40.0 405.0 100.0], {'mfun_fvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'fbk.w_M', 'Selector', [495.0 145.0 545.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[18]', 'InputPortWidth', '23'}
    'ref.tau_M', 'Selector', [495.0 200.0 545.0 230.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[2]', 'InputPortWidth', '4'}
    'SpeedController', 'Subsystem', [775.0 115.0 915.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', '2DOF PI speed controller (SpeedController). The inputs are the standby of the control system, the speed estimate fbk.w_M, the limited torque reference ref.tau_M (anti-windup), and the speed reference w_M_ref, and the output is the torque reference. In standby (the input standby nonzero), the torque reference is zero and the controller is not updated, as in VectorControlSystem.'}
    'PWM', 'Subsystem', [775.0 350.0 915.0 510.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'FluxVectorController', 'Subsystem', [1005.0 220.0 1145.0 380.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-vector controller (FluxVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'ref.u_s', 'Selector', [1220.0 320.0 1270.0 350.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1470.0 245.0 1610.0 335.0], {'mfun_fvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1470.0 470.0 1610.0 590.0], {'mfun_fvc_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 2.0 3.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1688.0 470.0 1693.0 590.0], {'Inputs', '[2 2 2 3]', 'ShowName', 'off'}
    'From SpeedController.w_M_ref', 'From', [680.0 213.0 750.0 227.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From Monitored signals.w_M_ref', 'From', [1375.0 563.0 1445.0 577.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'Goto w_M_ref', 'Goto', [110.0 118.0 180.0 132.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'SpeedController/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'SpeedController/w_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'SpeedController/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'SpeedController/w_M_ref', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'SpeedController/tau_M_ref', 'Outport', [425.0 93.0 455.0 107.0], {'Port', '1'}
    'SpeedController/mfun_fvc_speed_controller', 'MATLAB Function', [240.0 40.0 380.0 160.0], {'mfun_fvc_speed_controller', 'ctrl_par.SpeedController.T_s', [1.0], 'ctrl_par.SpeedController'}
    'SpeedController/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.SpeedController.T_s'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_fvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_fvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_fvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'FluxVectorController/tau_M_ref', 'Inport', [40.0 58.0 70.0 72.0], {'Port', '1'}
    'FluxVectorController/meas', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '2'}
    'FluxVectorController/u_c_ab', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '3'}
    'FluxVectorController/u_c_zoh_ab', 'Inport', [40.0 338.0 70.0 352.0], {'Port', '4'}
    'FluxVectorController/fbk', 'Outport', [950.0 268.0 980.0 282.0], {'Port', '1'}
    'FluxVectorController/ref', 'Outport', [950.0 88.0 980.0 102.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver', 'Subsystem', [160.0 215.0 300.0 335.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver). The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'FluxVectorController/meas.u_dc', 'Selector', [360.0 125.0 410.0 155.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'FluxVectorController/fbk.w_m', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[17]', 'InputPortWidth', '23'}
    'FluxVectorController/ReferenceGenerator', 'MATLAB Function', [485.0 50.0 625.0 140.0], {'mfun_fvc_reference_generator', '', [2.0], 'ctrl_par.FluxVectorController.ReferenceGenerator'}
    'FluxVectorController/FluxTorqueController', 'MATLAB Function', [700.0 80.0 840.0 140.0], {'mfun_fvc_flux_torque_controller', 'ctrl_par.FluxVectorController.FluxTorqueController.T_s', [2.0], 'ctrl_par.FluxVectorController.FluxTorqueController'}
    'FluxVectorController/Mux ref', 'Mux', [898.0 65.0 903.0 125.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'FluxVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 103.0 70.0 117.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/out', 'Outport', [705.0 123.0 735.0 137.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_fvc_flux_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver.T_s', [2.0 23.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver'}
    'FluxVectorController/SpeedFluxObserver/Goto init', 'Goto', [360.0 63.0 430.0 77.0], {'GotoTag', 'init', 'ShowName', 'off', 'TagVisibility', 'local'}
    'FluxVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '23'}
    'FluxVectorController/SpeedFluxObserver/From init', 'From', [360.0 228.0 430.0 242.0], {'GotoTag', 'init', 'ShowName', 'off'}
    'FluxVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 285.0 410.0 315.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[15]', 'InputPortWidth', '23'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [505.0 175.0 645.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given. The input init = [flag w_M] initializes the speed estimate to w_M at the flying start after the release of the gates (SpeedFluxObserver.catch).'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/init', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 55.0 520.0 69.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 101.0 520.0 115.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/mfun_fvc_speed_observer', 'MATLAB Function', [305.0 40.0 445.0 130.0], {'mfun_fvc_speed_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [133.0 40.0 168.0 70.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay init', 'UnitDelay', [223.0 70.0 258.0 100.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 45.0
    '', 'SpeedController', 'Inport', 2.0, 'fbk.w_M', 'Outport', 1.0, 0.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'FluxVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From SpeedController.w_M_ref', 'Outport', 1.0, 'SpeedController', 'Inport', 4.0, 0.0
    '', 'From Monitored signals.w_M_ref', 'Outport', 1.0, 'Monitored signals', 'Inport', 3.0, 0.0
    '', 'Goto w_M_ref', 'Inport', 1.0, 'w_M_ref', 'Outport', 1.0, 0.0
    'SpeedController', 'tau_M_ref', 'Inport', 1.0, 'mfun_fvc_speed_controller', 'Outport', 1.0, 0.0
    'SpeedController', 'standby', 'Outport', 1.0, 'mfun_fvc_speed_controller', 'Inport', 1.0, 0.0
    'SpeedController', 'Delay tau_M', 'Outport', 1.0, 'mfun_fvc_speed_controller', 'Inport', 3.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'FluxVectorController', 'FluxTorqueController', 'Inport', 1.0, 'ReferenceGenerator', 'Outport', 1.0, 0.0
    'FluxVectorController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'FluxVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'FluxVectorController', 'tau_M_ref', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 1.0, 0.0
    'FluxVectorController', 'meas.u_dc', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 2.0, 45.0
    'FluxVectorController', 'SpeedFluxObserver', 'Inport', 1.0, 'fbk.w_m', 'Outport', 1.0, 45.0
    'FluxVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'Goto init', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_fvc_speed_observer', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_L', 'Inport', 1.0, 'mfun_fvc_speed_observer', 'Outport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 3.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'enable/1', 'standby/1', []
    '', 'standby/1', 'SpeedController/1', {'x', 605.0}
    '', 'standby/1', 'Goto standby/1', {'x', 460.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1345.0}
    '', 'From SpeedController.w_M_ref/1', 'SpeedController/4', []
    '', 'From Monitored signals.w_M_ref/1', 'Monitored signals/3', []
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 230.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'theta_M/1', 'get_measurement/3', {'x', 200.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 620.0}
    '', 'get_measurement/1', 'FluxVectorController/2', []
    '', 'From fbk/1', 'fbk.w_M/1', {'x', 430.0}
    '', 'From ref/1', 'ref.tau_M/1', {'x', 445.0}
    '', 'fbk.w_M/1', 'SpeedController/2', []
    '', 'ref.tau_M/1', 'SpeedController/3', {'x', 590.0}
    '', 'SpeedController/1', 'FluxVectorController/1', {'x', 955.0}
    '', 'PWM/1', 'FluxVectorController/3', {'x', 940.0}
    '', 'PWM/2', 'FluxVectorController/4', {'x', 970.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'FluxVectorController/1', 'Goto fbk/1', {'x', 1170.0}
    '', 'FluxVectorController/1', 'modulate/1', []
    '', 'FluxVectorController/2', 'Goto ref/1', {'x', 1185.0}
    '', 'FluxVectorController/2', 'ref.u_s/1', {'x', 1185.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1330.0}
    '', 'modulate/1', 'PWM/3', {'x', 1650.0, 'y', 645.0, 'x', 635.0}
    '', 'modulate/2', 'PWM/4', {'x', 1635.0, 'y', 630.0, 'x', 650.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1315.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'w_M_ref/1', 'Goto w_M_ref/1', []
    'SpeedController', 'standby/1', 'mfun_fvc_speed_controller/1', []
    'SpeedController', 'w_M/1', 'mfun_fvc_speed_controller/2', {'x', 190.0}
    'SpeedController', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'SpeedController', 'Delay tau_M/1', 'mfun_fvc_speed_controller/3', []
    'SpeedController', 'w_M_ref/1', 'mfun_fvc_speed_controller/4', {'x', 205.0}
    'SpeedController', 'mfun_fvc_speed_controller/1', 'tau_M_ref/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 215.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 200.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 230.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_fvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_fvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_fvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_fvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_fvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'FluxVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'FluxVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 95.0}
    'FluxVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 110.0}
    'FluxVectorController', 'meas/1', 'meas.u_dc/1', {'x', 125.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk.w_m/1', {'x', 325.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxTorqueController/2', {'x', 665.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'FluxVectorController', 'tau_M_ref/1', 'ReferenceGenerator/1', []
    'FluxVectorController', 'meas.u_dc/1', 'ReferenceGenerator/2', {'x', 435.0}
    'FluxVectorController', 'fbk.w_m/1', 'ReferenceGenerator/3', {'x', 450.0}
    'FluxVectorController', 'ReferenceGenerator/1', 'FluxTorqueController/1', []
    'FluxVectorController', 'ReferenceGenerator/1', 'Mux ref/1', {'x', 650.0, 'y', 40.0, 'x', 865.0}
    'FluxVectorController', 'FluxTorqueController/1', 'Mux ref/2', []
    'FluxVectorController', 'Mux ref/1', 'ref/1', []
    'FluxVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 670.0, 'y', 355.0, 'x', 125.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'out/1', []
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.eps/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.tau_M/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'Goto init/1', []
    'FluxVectorController/SpeedFluxObserver', 'From init/1', 'SpeedObserver/2', {'x', 455.0}
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/3', {'x', 470.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_fvc_speed_observer/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'init/1', 'Delay init/1', {'x', 190.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init/1', 'mfun_fvc_speed_observer/2', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_fvc_speed_observer/3', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_fvc_speed_observer/1', 'w_M/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_fvc_speed_observer/2', 'tau_L/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M_ref', 'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'theta_m', 'i_d', 'i_q'};
c.outputs = { ...
    'Speed (w_M_ref, w_M)', {'w_M_ref', 'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s)', {'psi_s_ref', 'psi_s'}
    'Angle and current (theta_m, i_d, i_q)', {'theta_m', 'i_d', 'i_q'}
    };
blocks{1} = c;

% Current-vector control (SM)
c = struct();
c.name = 'Current-vector control (SM)';
c.sfunction = [];
c.mask_type = 'Current-vector control (SM) (motulator)';
c.description = 'Speed control of a synchronous machine drive with current-vector control (VectorControlSystem with CurrentVectorController and SpeedController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'smcvc_params';
c.params_args = {'vector_ctrl', 'speed_ctrl', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc', 'theta_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'theta_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1200.0 483.0 1230.0 497.0], {'Port', '1'}
    'signals', 'Outport', [1930.0 543.0 1960.0 557.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [355.0 235.0 495.0 325.0], {'mfun_smcvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1415.0 228.0 1485.0 242.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1415.0 393.0 1485.0 407.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [585.0 108.0 655.0 122.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [355.0 143.0 425.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [355.0 198.0 425.0 212.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From standby', 'From', [585.0 403.0 655.0 417.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1415.0 448.0 1485.0 462.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1415.0 503.0 1485.0 517.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1415.0 558.0 1485.0 572.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [355.0 40.0 495.0 100.0], {'mfun_smcvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'fbk.w_M', 'Selector', [585.0 145.0 635.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[18]', 'InputPortWidth', '23'}
    'ref.tau_M', 'Selector', [585.0 200.0 635.0 230.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[2]', 'InputPortWidth', '6'}
    'SpeedController', 'Subsystem', [865.0 115.0 1005.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', '2DOF PI speed controller (SpeedController). The inputs are the standby of the control system, the speed estimate fbk.w_M, the limited torque reference ref.tau_M (anti-windup), and the speed reference w_M_ref, and the output is the torque reference. In standby (the input standby nonzero), the torque reference is zero and the controller is not updated, as in VectorControlSystem.'}
    'PWM', 'Subsystem', [865.0 350.0 1005.0 510.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'CurrentVectorController', 'Subsystem', [1200.0 220.0 1340.0 460.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current-vector controller (CurrentVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The inputs u_c_lim_ab (the limited voltage reference of the PWM) and enable (the gate enable) are used by the direct discrete-time current controller. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'ref.u_s', 'Selector', [1415.0 340.0 1465.0 370.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[5 6]', 'InputPortWidth', '6'}
    'modulate', 'MATLAB Function', [1665.0 265.0 1805.0 355.0], {'mfun_smcvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1665.0 490.0 1805.0 610.0], {'mfun_smcvc_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 2.0 4.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1878.0 490.0 1883.0 610.0], {'Inputs', '[2 2 2 4]', 'ShowName', 'off'}
    'From standby.enable', 'From', [260.0 63.0 330.0 77.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From SpeedController.w_M_ref', 'From', [770.0 213.0 840.0 227.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From Monitored signals.w_M_ref', 'From', [1570.0 583.0 1640.0 597.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From CurrentVectorController.enable', 'From', [1105.0 433.0 1175.0 447.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto w_M_ref', 'Goto', [110.0 118.0 180.0 132.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto enable', 'Goto', [110.0 63.0 180.0 77.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'SpeedController/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'SpeedController/w_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'SpeedController/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'SpeedController/w_M_ref', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'SpeedController/tau_M_ref', 'Outport', [425.0 93.0 455.0 107.0], {'Port', '1'}
    'SpeedController/mfun_smcvc_speed_controller', 'MATLAB Function', [240.0 40.0 380.0 160.0], {'mfun_smcvc_speed_controller', 'ctrl_par.SpeedController.T_s', [1.0], 'ctrl_par.SpeedController'}
    'SpeedController/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.SpeedController.T_s'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 55.0 785.0 69.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/u_c_lim_ab', 'Outport', [755.0 205.0 785.0 219.0], {'Port', '3'}
    'PWM/d_abc', 'Outport', [755.0 251.0 785.0 265.0], {'Port', '4'}
    'PWM/compute_output', 'MATLAB Function', [265.0 190.0 405.0 280.0], {'mfun_smcvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [2.0 3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/Goto d_abc', 'Goto', [555.0 296.0 625.0 310.0], {'GotoTag', 'd_abc', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/From d_abc', 'From', [265.0 108.0 335.0 122.0], {'GotoTag', 'd_abc', 'ShowName', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_smcvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_smcvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'CurrentVectorController/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/meas', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '2'}
    'CurrentVectorController/u_c_ab', 'Inport', [40.0 213.0 70.0 227.0], {'Port', '3'}
    'CurrentVectorController/u_c_zoh_ab', 'Inport', [40.0 268.0 70.0 282.0], {'Port', '4'}
    'CurrentVectorController/u_c_lim_ab', 'Inport', [40.0 323.0 70.0 337.0], {'Port', '5'}
    'CurrentVectorController/enable', 'Inport', [40.0 378.0 70.0 392.0], {'Port', '6'}
    'CurrentVectorController/fbk', 'Outport', [1190.0 198.0 1220.0 212.0], {'Port', '1'}
    'CurrentVectorController/ref', 'Outport', [1190.0 116.0 1220.0 130.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver', 'Subsystem', [265.0 145.0 405.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver). The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'CurrentVectorController/meas.u_dc', 'Selector', [465.0 115.0 515.0 145.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'CurrentVectorController/ReferenceGenerator', 'MATLAB Function', [590.0 40.0 730.0 130.0], {'mfun_smcvc_reference_generator', 'ctrl_par.CurrentVectorController.ReferenceGenerator.T_s', [2.0 2.0], 'ctrl_par.CurrentVectorController.ReferenceGenerator'}
    'CurrentVectorController/CurrentController', 'Subsystem', [910.0 93.0 1050.0 213.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-linkage-based current controller (CurrentController, or if discrete = 1, DiscreteCurrentController): the currents are mapped to the flux linkages by the machine model, which are controlled by the 2DOF PI controller or the direct discrete-time controller. The inputs are the current reference, the feedback signals fbk (the current fbk.i_s, and the realized voltage fbk.u_s and the angular speed fbk.w_c of the coordinates for the update), and for the update of the discrete-time controller, the limited voltage reference u_c_lim_ab of the PWM in stationary coordinates, used while the gates are enabled (the input enable nonzero). The output is the voltage reference. When the observer catches the machine (fbk.caught), the integral state is preset to the back-EMF of the caught speed. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'CurrentVectorController/Mux ref', 'Mux', [1128.0 78.0 1133.0 168.0], {'Inputs', '[2 2 2]', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.u_c_lim_ab', 'From', [815.0 161.0 885.0 175.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.enable', 'From', [815.0 191.0 885.0 205.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_c_lim_ab', 'Goto', [110.0 323.0 180.0 337.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/Goto enable', 'Goto', [110.0 378.0 180.0 392.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 103.0 70.0 117.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/out', 'Outport', [705.0 123.0 735.0 137.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_smcvc_flux_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver.T_s', [2.0 23.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver'}
    'CurrentVectorController/SpeedFluxObserver/Goto init', 'Goto', [360.0 63.0 430.0 77.0], {'GotoTag', 'init', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '23'}
    'CurrentVectorController/SpeedFluxObserver/From init', 'From', [360.0 228.0 430.0 242.0], {'GotoTag', 'init', 'ShowName', 'off'}
    'CurrentVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 285.0 410.0 315.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[15]', 'InputPortWidth', '23'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [505.0 175.0 645.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given. The input init = [flag w_M] initializes the speed estimate to w_M at the flying start after the release of the gates (SpeedFluxObserver.catch).'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/init', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 55.0 520.0 69.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 101.0 520.0 115.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/mfun_smcvc_speed_observer', 'MATLAB Function', [305.0 40.0 445.0 130.0], {'mfun_smcvc_speed_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [133.0 40.0 168.0 70.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay init', 'UnitDelay', [223.0 70.0 258.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/CurrentController/i_s_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/fbk', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentController/u_c_lim_ab', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentController/enable', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentController/u_s', 'Outport', [505.0 93.0 535.0 107.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/mfun_smcvc_current_controller', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_smcvc_current_controller', 'ctrl_par.CurrentVectorController.CurrentController.T_s', [2.0], 'ctrl_par.CurrentVectorController.CurrentController'}
    'CurrentVectorController/CurrentController/Delay u_c_lim_ab', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    'CurrentVectorController/CurrentController/Delay enable', 'UnitDelay', [223.0 130.0 258.0 160.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 45.0
    '', 'SpeedController', 'Inport', 2.0, 'fbk.w_M', 'Outport', 1.0, 0.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'CurrentVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 4.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From standby.enable', 'Outport', 1.0, 'standby', 'Inport', 1.0, 0.0
    '', 'From SpeedController.w_M_ref', 'Outport', 1.0, 'SpeedController', 'Inport', 4.0, 0.0
    '', 'From Monitored signals.w_M_ref', 'Outport', 1.0, 'Monitored signals', 'Inport', 3.0, 0.0
    '', 'From CurrentVectorController.enable', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 6.0, 0.0
    '', 'Goto w_M_ref', 'Inport', 1.0, 'w_M_ref', 'Outport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'SpeedController', 'tau_M_ref', 'Inport', 1.0, 'mfun_smcvc_speed_controller', 'Outport', 1.0, 0.0
    'SpeedController', 'standby', 'Outport', 1.0, 'mfun_smcvc_speed_controller', 'Inport', 1.0, 0.0
    'SpeedController', 'Delay tau_M', 'Outport', 1.0, 'mfun_smcvc_speed_controller', 'Inport', 3.0, 0.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From d_abc', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 0.0
    'PWM', 'compute_output', 'Inport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 90.0
    'PWM', 'Goto d_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 45.0
    'PWM', 'u_c_lim_ab', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'CurrentController', 'Inport', 1.0, 'ReferenceGenerator', 'Outport', 2.0, 0.0
    'CurrentVectorController', 'Mux ref', 'Inport', 3.0, 'CurrentController', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'tau_M_ref', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 3.0, 90.0
    'CurrentVectorController', 'meas.u_dc', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 2.0, 45.0
    'CurrentVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab', 'Outport', 1.0, 'CurrentController', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'From CurrentController.enable', 'Outport', 1.0, 'CurrentController', 'Inport', 4.0, 0.0
    'CurrentVectorController', 'Goto u_c_lim_ab', 'Inport', 1.0, 'u_c_lim_ab', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'Goto init', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_smcvc_speed_observer', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_L', 'Inport', 1.0, 'mfun_smcvc_speed_observer', 'Outport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 3.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'u_s', 'Inport', 1.0, 'mfun_smcvc_current_controller', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'i_s_ref', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay enable', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 4.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From standby.enable/1', 'standby/1', []
    '', 'standby/1', 'SpeedController/1', {'x', 695.0}
    '', 'standby/1', 'Goto standby/1', {'x', 550.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1540.0}
    '', 'From SpeedController.w_M_ref/1', 'SpeedController/4', []
    '', 'From Monitored signals.w_M_ref/1', 'Monitored signals/3', []
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 230.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'theta_M/1', 'get_measurement/3', {'x', 200.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 710.0}
    '', 'get_measurement/1', 'CurrentVectorController/2', []
    '', 'From fbk/1', 'fbk.w_M/1', {'x', 520.0}
    '', 'From ref/1', 'ref.tau_M/1', {'x', 535.0}
    '', 'fbk.w_M/1', 'SpeedController/2', []
    '', 'ref.tau_M/1', 'SpeedController/3', {'x', 680.0}
    '', 'SpeedController/1', 'CurrentVectorController/1', {'x', 1075.0}
    '', 'PWM/1', 'CurrentVectorController/3', {'x', 1030.0}
    '', 'PWM/2', 'CurrentVectorController/4', {'x', 1045.0}
    '', 'PWM/3', 'CurrentVectorController/5', {'x', 1060.0}
    '', 'From CurrentVectorController.enable/1', 'CurrentVectorController/6', []
    '', 'PWM/4', 'd_abc/1', []
    '', 'CurrentVectorController/1', 'Goto fbk/1', {'x', 1365.0}
    '', 'CurrentVectorController/1', 'modulate/1', []
    '', 'CurrentVectorController/2', 'Goto ref/1', []
    '', 'CurrentVectorController/2', 'ref.u_s/1', {'x', 1380.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1525.0}
    '', 'modulate/1', 'PWM/3', {'x', 1845.0, 'y', 665.0, 'x', 725.0}
    '', 'modulate/2', 'PWM/4', {'x', 1830.0, 'y', 650.0, 'x', 740.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1510.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'w_M_ref/1', 'Goto w_M_ref/1', []
    '', 'enable/1', 'Goto enable/1', []
    'SpeedController', 'standby/1', 'mfun_smcvc_speed_controller/1', []
    'SpeedController', 'w_M/1', 'mfun_smcvc_speed_controller/2', {'x', 190.0}
    'SpeedController', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'SpeedController', 'Delay tau_M/1', 'mfun_smcvc_speed_controller/3', []
    'SpeedController', 'w_M_ref/1', 'mfun_smcvc_speed_controller/4', {'x', 205.0}
    'SpeedController', 'mfun_smcvc_speed_controller/1', 'tau_M_ref/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/2', 'd_abc/1', []
    'PWM', 'compute_output/2', 'Goto d_abc/1', {'x', 430.0}
    'PWM', 'From d_abc/1', 'get_realized_voltages/3', []
    'PWM', 'compute_output/1', 'u_c_lim_ab/1', []
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_smcvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_smcvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_smcvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_smcvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_smcvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'CurrentVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'CurrentVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'CurrentVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'CurrentVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'ReferenceGenerator/3', {'x', 555.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentController/2', {'x', 785.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'fbk/1', {'x', 430.0, 'y', 255.0, 'x', 1155.0}
    'CurrentVectorController', 'tau_M_ref/1', 'ReferenceGenerator/1', []
    'CurrentVectorController', 'meas.u_dc/1', 'ReferenceGenerator/2', {'x', 540.0}
    'CurrentVectorController', 'ReferenceGenerator/2', 'CurrentController/1', []
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab/1', 'CurrentController/3', []
    'CurrentVectorController', 'From CurrentController.enable/1', 'CurrentController/4', []
    'CurrentVectorController', 'ReferenceGenerator/1', 'Mux ref/1', {'x', 755.0, 'y', 40.0, 'x', 1090.0}
    'CurrentVectorController', 'ReferenceGenerator/2', 'Mux ref/2', {'x', 770.0, 'y', 55.0, 'x', 1075.0}
    'CurrentVectorController', 'CurrentController/1', 'Mux ref/3', []
    'CurrentVectorController', 'Mux ref/1', 'ref/1', []
    'CurrentVectorController', 'u_c_lim_ab/1', 'Goto u_c_lim_ab/1', []
    'CurrentVectorController', 'enable/1', 'Goto enable/1', []
    'CurrentVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 670.0, 'y', 355.0, 'x', 125.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'out/1', []
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.eps/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.tau_M/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'Goto init/1', []
    'CurrentVectorController/SpeedFluxObserver', 'From init/1', 'SpeedObserver/2', {'x', 455.0}
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/3', {'x', 470.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_smcvc_speed_observer/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'init/1', 'Delay init/1', {'x', 190.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init/1', 'mfun_smcvc_speed_observer/2', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_smcvc_speed_observer/3', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_smcvc_speed_observer/1', 'w_M/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_smcvc_speed_observer/2', 'tau_L/1', []
    'CurrentVectorController/CurrentController', 'i_s_ref/1', 'mfun_smcvc_current_controller/1', []
    'CurrentVectorController/CurrentController', 'fbk/1', 'mfun_smcvc_current_controller/2', {'x', 285.0}
    'CurrentVectorController/CurrentController', 'u_c_lim_ab/1', 'Delay u_c_lim_ab/1', {'x', 95.0}
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab/1', 'mfun_smcvc_current_controller/3', []
    'CurrentVectorController/CurrentController', 'enable/1', 'Delay enable/1', {'x', 190.0}
    'CurrentVectorController/CurrentController', 'Delay enable/1', 'mfun_smcvc_current_controller/4', []
    'CurrentVectorController/CurrentController', 'mfun_smcvc_current_controller/1', 'u_s/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M_ref', 'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'i_d_ref', 'i_d', 'i_q_ref', 'i_q'};
c.outputs = { ...
    'Speed (w_M_ref, w_M)', {'w_M_ref', 'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s)', {'psi_s_ref', 'psi_s'}
    'Current (i_d_ref, i_d, i_q_ref, i_q)', {'i_d_ref', 'i_d', 'i_q_ref', 'i_q'}
    };
blocks{2} = c;

% Current-vector control
c = struct();
c.name = 'Current-vector control';
c.sfunction = [];
c.mask_type = 'Current-vector control (motulator)';
c.description = 'Speed control of an induction machine drive with current-vector control (VectorControlSystem with CurrentVectorController and SpeedController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'cvc_params';
c.params_args = {'vector_ctrl', 'speed_ctrl', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc', 'w_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'w_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1200.0 483.0 1230.0 497.0], {'Port', '1'}
    'signals', 'Outport', [1930.0 543.0 1960.0 557.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [355.0 235.0 495.0 325.0], {'mfun_cvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1415.0 228.0 1485.0 242.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1415.0 393.0 1485.0 407.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [585.0 108.0 655.0 122.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [355.0 143.0 425.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [355.0 198.0 425.0 212.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From standby', 'From', [585.0 403.0 655.0 417.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1415.0 448.0 1485.0 462.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1415.0 503.0 1485.0 517.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1415.0 558.0 1485.0 572.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [355.0 40.0 495.0 100.0], {'mfun_cvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'fbk.w_M', 'Selector', [585.0 145.0 635.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[16]', 'InputPortWidth', '22'}
    'ref.tau_M', 'Selector', [585.0 200.0 635.0 230.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[1]', 'InputPortWidth', '5'}
    'SpeedController', 'Subsystem', [865.0 115.0 1005.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', '2DOF PI speed controller (SpeedController). The inputs are the standby of the control system, the speed estimate fbk.w_M, the limited torque reference ref.tau_M (anti-windup), and the speed reference w_M_ref, and the output is the torque reference. In standby (the input standby nonzero), the torque reference is zero and the controller is not updated, as in VectorControlSystem.'}
    'PWM', 'Subsystem', [865.0 350.0 1005.0 510.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'CurrentVectorController', 'Subsystem', [1200.0 220.0 1340.0 460.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current-vector controller (CurrentVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The inputs u_c_lim_ab (the limited voltage reference of the PWM) and enable (the gate enable) are used by the direct discrete-time current controller. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'ref.u_s', 'Selector', [1415.0 340.0 1465.0 370.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5]', 'InputPortWidth', '5'}
    'modulate', 'MATLAB Function', [1665.0 265.0 1805.0 355.0], {'mfun_cvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1665.0 490.0 1805.0 610.0], {'mfun_cvc_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 2.0 4.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1878.0 490.0 1883.0 610.0], {'Inputs', '[2 2 2 4]', 'ShowName', 'off'}
    'From standby.enable', 'From', [260.0 63.0 330.0 77.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From SpeedController.w_M_ref', 'From', [770.0 213.0 840.0 227.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From Monitored signals.w_M_ref', 'From', [1570.0 583.0 1640.0 597.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From CurrentVectorController.enable', 'From', [1105.0 433.0 1175.0 447.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto w_M_ref', 'Goto', [110.0 118.0 180.0 132.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto enable', 'Goto', [110.0 63.0 180.0 77.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'SpeedController/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'SpeedController/w_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'SpeedController/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'SpeedController/w_M_ref', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'SpeedController/tau_M_ref', 'Outport', [425.0 93.0 455.0 107.0], {'Port', '1'}
    'SpeedController/mfun_cvc_speed_controller', 'MATLAB Function', [240.0 40.0 380.0 160.0], {'mfun_cvc_speed_controller', 'ctrl_par.SpeedController.T_s', [1.0], 'ctrl_par.SpeedController'}
    'SpeedController/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.SpeedController.T_s'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 55.0 785.0 69.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/u_c_lim_ab', 'Outport', [755.0 205.0 785.0 219.0], {'Port', '3'}
    'PWM/d_abc', 'Outport', [755.0 251.0 785.0 265.0], {'Port', '4'}
    'PWM/compute_output', 'MATLAB Function', [265.0 190.0 405.0 280.0], {'mfun_cvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [2.0 3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/Goto d_abc', 'Goto', [555.0 296.0 625.0 310.0], {'GotoTag', 'd_abc', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/From d_abc', 'From', [265.0 108.0 335.0 122.0], {'GotoTag', 'd_abc', 'ShowName', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_cvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_cvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'CurrentVectorController/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/meas', 'Inport', [40.0 233.0 70.0 247.0], {'Port', '2'}
    'CurrentVectorController/u_c_ab', 'Inport', [40.0 288.0 70.0 302.0], {'Port', '3'}
    'CurrentVectorController/u_c_zoh_ab', 'Inport', [40.0 343.0 70.0 357.0], {'Port', '4'}
    'CurrentVectorController/u_c_lim_ab', 'Inport', [40.0 398.0 70.0 412.0], {'Port', '5'}
    'CurrentVectorController/enable', 'Inport', [40.0 453.0 70.0 467.0], {'Port', '6'}
    'CurrentVectorController/fbk', 'Outport', [1260.0 273.0 1290.0 287.0], {'Port', '1'}
    'CurrentVectorController/ref', 'Outport', [1260.0 138.0 1290.0 152.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver', 'Subsystem', [265.0 220.0 405.0 340.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver) with the default observer gain k_o. The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/From u_s', 'From', [450.0 78.0 520.0 92.0], {'GotoTag', 'u_s', 'ShowName', 'off'}
    'CurrentVectorController/meas.u_dc', 'Selector', [450.0 145.0 500.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'CurrentVectorController/CurrentReferenceGenerator', 'Subsystem', [595.0 40.0 735.0 160.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current reference generator with field weakening (CurrentReferenceGenerator). The inputs are the torque reference, the unlimited voltage reference ref.u_s and the DC-bus voltage meas.u_dc for the field weakening, and the feedback signals fbk (the estimates fbk.psi_s and fbk.i_s give the rotor flux psi_s - L_sgm*i_s of the inverse-Gamma model, with the inverse-Gamma parameters at the operating point, inv_gamma_pars). The outputs are the limited torque reference and the current reference in the coordinates of the feedback signals. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/CurrentController', 'Subsystem', [915.0 115.0 1055.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current controller (CurrentController, or if discrete = 1, DiscreteCurrentController): the currents are mapped at the rotor flux estimate to the stator flux linkages relative to that at zero current, which are controlled by the 2DOF PI controller or the direct discrete-time controller. The inputs are the current reference, the feedback signals fbk (the estimates fbk.psi_s and fbk.psi_r, and the realized voltage fbk.u_s and the angular speed fbk.w_c of the coordinates for the update), and for the update of the discrete-time controller, the limited voltage reference u_c_lim_ab of the PWM in stationary coordinates, used while the gates are enabled (the input enable nonzero). The output is the voltage reference. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/Mux ref', 'Mux', [1148.0 100.0 1153.0 190.0], {'Inputs', '[1 2 2]', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_s', 'Goto', [1145.0 233.0 1215.0 247.0], {'GotoTag', 'u_s', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/From CurrentController.u_c_lim_ab', 'From', [820.0 183.0 890.0 197.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.enable', 'From', [820.0 213.0 890.0 227.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_c_lim_ab', 'Goto', [110.0 398.0 180.0 412.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/Goto enable', 'Goto', [110.0 453.0 180.0 467.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/out', 'Outport', [670.0 93.0 700.0 107.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_cvc_flux_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver.T_s', [22.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver'}
    'CurrentVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[20]', 'InputPortWidth', '22'}
    'CurrentVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 245.0 410.0 275.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '22'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [470.0 175.0 610.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given.'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 48.0 520.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 83.0 520.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/mfun_cvc_speed_observer', 'MATLAB Function', [290.0 40.0 430.0 100.0], {'mfun_cvc_speed_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [113.0 40.0 148.0 70.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [213.0 70.0 248.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/CurrentReferenceGenerator/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentReferenceGenerator/u_s', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentReferenceGenerator/u_dc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentReferenceGenerator/fbk', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentReferenceGenerator/tau_M', 'Outport', [505.0 63.0 535.0 77.0], {'Port', '1'}
    'CurrentVectorController/CurrentReferenceGenerator/i_s', 'Outport', [505.0 123.0 535.0 137.0], {'Port', '2'}
    'CurrentVectorController/CurrentReferenceGenerator/mfun_cvc_current_reference_generator', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_cvc_current_reference_generator', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s', [1.0 2.0], 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator'}
    'CurrentVectorController/CurrentReferenceGenerator/Delay u_s', 'UnitDelay', [133.0 70.0 168.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s'}
    'CurrentVectorController/CurrentReferenceGenerator/Delay u_dc', 'UnitDelay', [223.0 100.0 258.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s'}
    'CurrentVectorController/CurrentController/i_s_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/fbk', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentController/u_c_lim_ab', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentController/enable', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentController/u_s', 'Outport', [505.0 93.0 535.0 107.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/mfun_cvc_current_controller', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_cvc_current_controller', 'ctrl_par.CurrentVectorController.CurrentController.T_s', [2.0], 'ctrl_par.CurrentVectorController.CurrentController'}
    'CurrentVectorController/CurrentController/Delay u_c_lim_ab', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    'CurrentVectorController/CurrentController/Delay enable', 'UnitDelay', [223.0 130.0 258.0 160.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 45.0
    '', 'SpeedController', 'Inport', 2.0, 'fbk.w_M', 'Outport', 1.0, 0.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'CurrentVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 4.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From standby.enable', 'Outport', 1.0, 'standby', 'Inport', 1.0, 0.0
    '', 'From SpeedController.w_M_ref', 'Outport', 1.0, 'SpeedController', 'Inport', 4.0, 0.0
    '', 'From Monitored signals.w_M_ref', 'Outport', 1.0, 'Monitored signals', 'Inport', 3.0, 0.0
    '', 'From CurrentVectorController.enable', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 6.0, 0.0
    '', 'Goto w_M_ref', 'Inport', 1.0, 'w_M_ref', 'Outport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'SpeedController', 'tau_M_ref', 'Inport', 1.0, 'mfun_cvc_speed_controller', 'Outport', 1.0, 0.0
    'SpeedController', 'standby', 'Outport', 1.0, 'mfun_cvc_speed_controller', 'Inport', 1.0, 0.0
    'SpeedController', 'Delay tau_M', 'Outport', 1.0, 'mfun_cvc_speed_controller', 'Inport', 3.0, 0.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From d_abc', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 0.0
    'PWM', 'compute_output', 'Inport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 90.0
    'PWM', 'Goto d_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 45.0
    'PWM', 'u_c_lim_ab', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'CurrentController', 'Inport', 1.0, 'CurrentReferenceGenerator', 'Outport', 2.0, 0.0
    'CurrentVectorController', 'Mux ref', 'Inport', 3.0, 'CurrentController', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'tau_M_ref', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 4.0, 135.0
    'CurrentVectorController', 'From u_s', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 2.0, 0.0
    'CurrentVectorController', 'meas.u_dc', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 3.0, 45.0
    'CurrentVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab', 'Outport', 1.0, 'CurrentController', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'From CurrentController.enable', 'Outport', 1.0, 'CurrentController', 'Inport', 4.0, 0.0
    'CurrentVectorController', 'Goto u_c_lim_ab', 'Inport', 1.0, 'u_c_lim_ab', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab', 'Outport', 1.0, 'FluxObserver', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_cvc_speed_observer', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_cvc_speed_observer', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_cvc_speed_observer', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M', 'Inport', 1.0, 'mfun_cvc_current_reference_generator', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'i_s', 'Inport', 1.0, 'mfun_cvc_current_reference_generator', 'Outport', 2.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M_ref', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_s', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 2.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_dc', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'u_s', 'Inport', 1.0, 'mfun_cvc_current_controller', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'i_s_ref', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay enable', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 4.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From standby.enable/1', 'standby/1', []
    '', 'standby/1', 'SpeedController/1', {'x', 695.0}
    '', 'standby/1', 'Goto standby/1', {'x', 550.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1540.0}
    '', 'From SpeedController.w_M_ref/1', 'SpeedController/4', []
    '', 'From Monitored signals.w_M_ref/1', 'Monitored signals/3', []
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 230.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'w_M/1', 'get_measurement/3', {'x', 200.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 710.0}
    '', 'get_measurement/1', 'CurrentVectorController/2', []
    '', 'From fbk/1', 'fbk.w_M/1', {'x', 520.0}
    '', 'From ref/1', 'ref.tau_M/1', {'x', 535.0}
    '', 'fbk.w_M/1', 'SpeedController/2', []
    '', 'ref.tau_M/1', 'SpeedController/3', {'x', 680.0}
    '', 'SpeedController/1', 'CurrentVectorController/1', {'x', 1075.0}
    '', 'PWM/1', 'CurrentVectorController/3', {'x', 1030.0}
    '', 'PWM/2', 'CurrentVectorController/4', {'x', 1045.0}
    '', 'PWM/3', 'CurrentVectorController/5', {'x', 1060.0}
    '', 'From CurrentVectorController.enable/1', 'CurrentVectorController/6', []
    '', 'PWM/4', 'd_abc/1', []
    '', 'CurrentVectorController/1', 'Goto fbk/1', {'x', 1365.0}
    '', 'CurrentVectorController/1', 'modulate/1', []
    '', 'CurrentVectorController/2', 'Goto ref/1', []
    '', 'CurrentVectorController/2', 'ref.u_s/1', {'x', 1380.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1525.0}
    '', 'modulate/1', 'PWM/3', {'x', 1845.0, 'y', 665.0, 'x', 725.0}
    '', 'modulate/2', 'PWM/4', {'x', 1830.0, 'y', 650.0, 'x', 740.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1510.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'w_M_ref/1', 'Goto w_M_ref/1', []
    '', 'enable/1', 'Goto enable/1', []
    'SpeedController', 'standby/1', 'mfun_cvc_speed_controller/1', []
    'SpeedController', 'w_M/1', 'mfun_cvc_speed_controller/2', {'x', 190.0}
    'SpeedController', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'SpeedController', 'Delay tau_M/1', 'mfun_cvc_speed_controller/3', []
    'SpeedController', 'w_M_ref/1', 'mfun_cvc_speed_controller/4', {'x', 205.0}
    'SpeedController', 'mfun_cvc_speed_controller/1', 'tau_M_ref/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/2', 'd_abc/1', []
    'PWM', 'compute_output/2', 'Goto d_abc/1', {'x', 430.0}
    'PWM', 'From d_abc/1', 'get_realized_voltages/3', []
    'PWM', 'compute_output/1', 'u_c_lim_ab/1', []
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_cvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_cvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_cvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_cvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_cvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'CurrentVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'CurrentVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'CurrentVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'CurrentVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentReferenceGenerator/4', {'x', 560.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentController/2', {'x', 790.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'CurrentVectorController', 'tau_M_ref/1', 'CurrentReferenceGenerator/1', []
    'CurrentVectorController', 'From u_s/1', 'CurrentReferenceGenerator/2', []
    'CurrentVectorController', 'meas.u_dc/1', 'CurrentReferenceGenerator/3', {'x', 545.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/2', 'CurrentController/1', []
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab/1', 'CurrentController/3', []
    'CurrentVectorController', 'From CurrentController.enable/1', 'CurrentController/4', []
    'CurrentVectorController', 'CurrentReferenceGenerator/1', 'Mux ref/1', {'x', 760.0, 'y', 60.0, 'x', 1110.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/2', 'Mux ref/2', {'x', 775.0, 'y', 75.0, 'x', 1095.0}
    'CurrentVectorController', 'CurrentController/1', 'Mux ref/3', []
    'CurrentVectorController', 'CurrentController/1', 'Goto u_s/1', {'x', 1080.0}
    'CurrentVectorController', 'Mux ref/1', 'ref/1', []
    'CurrentVectorController', 'u_c_lim_ab/1', 'Goto u_c_lim_ab/1', []
    'CurrentVectorController', 'enable/1', 'Goto enable/1', []
    'CurrentVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', []
    'CurrentVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 635.0, 'y', 315.0, 'x', 125.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'out/1', []
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.eps/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/2', {'x', 435.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_cvc_speed_observer/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 175.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_cvc_speed_observer/2', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_cvc_speed_observer/1', 'w_M/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_cvc_speed_observer/2', 'tau_L/1', {'x', 455.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M_ref/1', 'mfun_cvc_current_reference_generator/1', []
    'CurrentVectorController/CurrentReferenceGenerator', 'u_s/1', 'Delay u_s/1', {'x', 95.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_s/1', 'mfun_cvc_current_reference_generator/2', []
    'CurrentVectorController/CurrentReferenceGenerator', 'u_dc/1', 'Delay u_dc/1', {'x', 190.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_dc/1', 'mfun_cvc_current_reference_generator/3', []
    'CurrentVectorController/CurrentReferenceGenerator', 'fbk/1', 'mfun_cvc_current_reference_generator/4', {'x', 285.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'mfun_cvc_current_reference_generator/1', 'tau_M/1', []
    'CurrentVectorController/CurrentReferenceGenerator', 'mfun_cvc_current_reference_generator/2', 'i_s/1', []
    'CurrentVectorController/CurrentController', 'i_s_ref/1', 'mfun_cvc_current_controller/1', []
    'CurrentVectorController/CurrentController', 'fbk/1', 'mfun_cvc_current_controller/2', {'x', 285.0}
    'CurrentVectorController/CurrentController', 'u_c_lim_ab/1', 'Delay u_c_lim_ab/1', {'x', 95.0}
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab/1', 'mfun_cvc_current_controller/3', []
    'CurrentVectorController/CurrentController', 'enable/1', 'Delay enable/1', {'x', 190.0}
    'CurrentVectorController/CurrentController', 'Delay enable/1', 'mfun_cvc_current_controller/4', []
    'CurrentVectorController/CurrentController', 'mfun_cvc_current_controller/1', 'u_s/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M_ref', 'w_M', 'tau_M_ref', 'tau_M', 'psi_s', 'psi_r', 'i_sd_ref', 'i_sd', 'i_sq_ref', 'i_sq'};
c.outputs = { ...
    'Speed (w_M_ref, w_M)', {'w_M_ref', 'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s, psi_r)', {'psi_s', 'psi_r'}
    'Current (i_sd_ref, i_sd, i_sq_ref, i_sq)', {'i_sd_ref', 'i_sd', 'i_sq_ref', 'i_sq'}
    };
blocks{3} = c;

% Flux-vector control (IM)
c = struct();
c.name = 'Flux-vector control (IM)';
c.sfunction = [];
c.mask_type = 'Flux-vector control (IM) (motulator)';
c.description = 'Speed control of an induction machine drive with flux-vector control (VectorControlSystem with FluxVectorController and SpeedController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'imfvc_params';
c.params_args = {'vector_ctrl', 'speed_ctrl', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc', 'w_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'w_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1005.0 476.0 1035.0 490.0], {'Port', '1'}
    'signals', 'Outport', [1735.0 523.0 1765.0 537.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [265.0 235.0 405.0 325.0], {'mfun_imfvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1220.0 208.0 1290.0 222.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1220.0 373.0 1290.0 387.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [495.0 108.0 565.0 122.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [265.0 143.0 335.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [265.0 198.0 335.0 212.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From standby', 'From', [495.0 403.0 565.0 417.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1220.0 428.0 1290.0 442.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1220.0 483.0 1290.0 497.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1220.0 538.0 1290.0 552.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [265.0 40.0 405.0 100.0], {'mfun_imfvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'fbk.w_M', 'Selector', [495.0 145.0 545.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[16]', 'InputPortWidth', '22'}
    'ref.tau_M', 'Selector', [495.0 200.0 545.0 230.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[2]', 'InputPortWidth', '4'}
    'SpeedController', 'Subsystem', [775.0 115.0 915.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', '2DOF PI speed controller (SpeedController). The inputs are the standby of the control system, the speed estimate fbk.w_M, the limited torque reference ref.tau_M (anti-windup), and the speed reference w_M_ref, and the output is the torque reference. In standby (the input standby nonzero), the torque reference is zero and the controller is not updated, as in VectorControlSystem.'}
    'PWM', 'Subsystem', [775.0 350.0 915.0 510.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'FluxVectorController', 'Subsystem', [1005.0 220.0 1145.0 380.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-vector controller (FluxVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'ref.u_s', 'Selector', [1220.0 320.0 1270.0 350.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1470.0 245.0 1610.0 335.0], {'mfun_imfvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1470.0 470.0 1610.0 590.0], {'mfun_imfvc_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 3.0 2.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1688.0 470.0 1693.0 590.0], {'Inputs', '[2 2 3 2]', 'ShowName', 'off'}
    'From SpeedController.w_M_ref', 'From', [680.0 213.0 750.0 227.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'From Monitored signals.w_M_ref', 'From', [1375.0 563.0 1445.0 577.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off'}
    'Goto w_M_ref', 'Goto', [110.0 118.0 180.0 132.0], {'GotoTag', 'w_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'SpeedController/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'SpeedController/w_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'SpeedController/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'SpeedController/w_M_ref', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'SpeedController/tau_M_ref', 'Outport', [425.0 93.0 455.0 107.0], {'Port', '1'}
    'SpeedController/mfun_imfvc_speed_controller', 'MATLAB Function', [240.0 40.0 380.0 160.0], {'mfun_imfvc_speed_controller', 'ctrl_par.SpeedController.T_s', [1.0], 'ctrl_par.SpeedController'}
    'SpeedController/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.SpeedController.T_s'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_imfvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_imfvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_imfvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'FluxVectorController/tau_M_ref', 'Inport', [40.0 53.0 70.0 67.0], {'Port', '1'}
    'FluxVectorController/meas', 'Inport', [40.0 123.0 70.0 137.0], {'Port', '2'}
    'FluxVectorController/u_c_ab', 'Inport', [40.0 178.0 70.0 192.0], {'Port', '3'}
    'FluxVectorController/u_c_zoh_ab', 'Inport', [40.0 233.0 70.0 247.0], {'Port', '4'}
    'FluxVectorController/fbk', 'Outport', [1115.0 163.0 1145.0 177.0], {'Port', '1'}
    'FluxVectorController/ref', 'Outport', [1115.0 88.0 1145.0 102.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver', 'Subsystem', [265.0 110.0 405.0 230.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver) with the default observer gain k_o. The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'FluxVectorController/meas.u_dc', 'Selector', [450.0 50.0 500.0 80.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'FluxVectorController/FluxReferenceGenerator', 'MATLAB Function', [650.0 50.0 790.0 140.0], {'mfun_imfvc_flux_reference_generator', '', [2.0], 'ctrl_par.FluxVectorController.FluxReferenceGenerator'}
    'FluxVectorController/FluxTorqueController', 'MATLAB Function', [865.0 80.0 1005.0 140.0], {'mfun_imfvc_flux_torque_controller', 'ctrl_par.FluxVectorController.FluxTorqueController.T_s', [2.0], 'ctrl_par.FluxVectorController.FluxTorqueController'}
    'FluxVectorController/Mux ref', 'Mux', [1068.0 65.0 1073.0 125.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'FluxVectorController/From FluxReferenceGenerator.tau_M_ref', 'From', [555.0 88.0 625.0 102.0], {'GotoTag', 'tau_M_ref', 'ShowName', 'off'}
    'FluxVectorController/Goto tau_M_ref', 'Goto', [110.0 53.0 180.0 67.0], {'GotoTag', 'tau_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'FluxVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/out', 'Outport', [670.0 93.0 700.0 107.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_imfvc_flux_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver.T_s', [22.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver'}
    'FluxVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[20]', 'InputPortWidth', '22'}
    'FluxVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 245.0 410.0 275.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '22'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [470.0 175.0 610.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given.'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 48.0 520.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 83.0 520.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/mfun_imfvc_speed_observer', 'MATLAB Function', [290.0 40.0 430.0 100.0], {'mfun_imfvc_speed_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [113.0 40.0 148.0 70.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [213.0 70.0 248.0 100.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 45.0
    '', 'SpeedController', 'Inport', 2.0, 'fbk.w_M', 'Outport', 1.0, 0.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'FluxVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From SpeedController.w_M_ref', 'Outport', 1.0, 'SpeedController', 'Inport', 4.0, 0.0
    '', 'From Monitored signals.w_M_ref', 'Outport', 1.0, 'Monitored signals', 'Inport', 3.0, 0.0
    '', 'Goto w_M_ref', 'Inport', 1.0, 'w_M_ref', 'Outport', 1.0, 0.0
    'SpeedController', 'tau_M_ref', 'Inport', 1.0, 'mfun_imfvc_speed_controller', 'Outport', 1.0, 0.0
    'SpeedController', 'standby', 'Outport', 1.0, 'mfun_imfvc_speed_controller', 'Inport', 1.0, 0.0
    'SpeedController', 'Delay tau_M', 'Outport', 1.0, 'mfun_imfvc_speed_controller', 'Inport', 3.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'FluxVectorController', 'FluxTorqueController', 'Inport', 1.0, 'FluxReferenceGenerator', 'Outport', 1.0, 0.0
    'FluxVectorController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'FluxVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'FluxVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 3.0, 45.0
    'FluxVectorController', 'meas.u_dc', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 1.0, 0.0
    'FluxVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController', 'From FluxReferenceGenerator.tau_M_ref', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 2.0, 0.0
    'FluxVectorController', 'Goto tau_M_ref', 'Inport', 1.0, 'tau_M_ref', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab', 'Outport', 1.0, 'FluxObserver', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_imfvc_speed_observer', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_imfvc_speed_observer', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_imfvc_speed_observer', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'enable/1', 'standby/1', []
    '', 'standby/1', 'SpeedController/1', {'x', 605.0}
    '', 'standby/1', 'Goto standby/1', {'x', 460.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1345.0}
    '', 'From SpeedController.w_M_ref/1', 'SpeedController/4', []
    '', 'From Monitored signals.w_M_ref/1', 'Monitored signals/3', []
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 230.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'w_M/1', 'get_measurement/3', {'x', 200.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 620.0}
    '', 'get_measurement/1', 'FluxVectorController/2', []
    '', 'From fbk/1', 'fbk.w_M/1', {'x', 430.0}
    '', 'From ref/1', 'ref.tau_M/1', {'x', 445.0}
    '', 'fbk.w_M/1', 'SpeedController/2', []
    '', 'ref.tau_M/1', 'SpeedController/3', {'x', 590.0}
    '', 'SpeedController/1', 'FluxVectorController/1', {'x', 955.0}
    '', 'PWM/1', 'FluxVectorController/3', {'x', 940.0}
    '', 'PWM/2', 'FluxVectorController/4', {'x', 970.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'FluxVectorController/1', 'Goto fbk/1', {'x', 1170.0}
    '', 'FluxVectorController/1', 'modulate/1', []
    '', 'FluxVectorController/2', 'Goto ref/1', {'x', 1185.0}
    '', 'FluxVectorController/2', 'ref.u_s/1', {'x', 1185.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1330.0}
    '', 'modulate/1', 'PWM/3', {'x', 1650.0, 'y', 645.0, 'x', 635.0}
    '', 'modulate/2', 'PWM/4', {'x', 1635.0, 'y', 630.0, 'x', 650.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1315.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'w_M_ref/1', 'Goto w_M_ref/1', []
    'SpeedController', 'standby/1', 'mfun_imfvc_speed_controller/1', []
    'SpeedController', 'w_M/1', 'mfun_imfvc_speed_controller/2', {'x', 190.0}
    'SpeedController', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'SpeedController', 'Delay tau_M/1', 'mfun_imfvc_speed_controller/3', []
    'SpeedController', 'w_M_ref/1', 'mfun_imfvc_speed_controller/4', {'x', 205.0}
    'SpeedController', 'mfun_imfvc_speed_controller/1', 'tau_M_ref/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 215.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 200.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 230.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_imfvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_imfvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_imfvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_imfvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_imfvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'FluxVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'FluxVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'FluxVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'FluxVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxReferenceGenerator/3', {'x', 525.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxTorqueController/2', {'x', 815.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'FluxVectorController', 'From FluxReferenceGenerator.tau_M_ref/1', 'FluxReferenceGenerator/2', []
    'FluxVectorController', 'meas.u_dc/1', 'FluxReferenceGenerator/1', []
    'FluxVectorController', 'FluxReferenceGenerator/1', 'FluxTorqueController/1', []
    'FluxVectorController', 'FluxReferenceGenerator/1', 'Mux ref/1', {'x', 830.0, 'y', 40.0, 'x', 1030.0}
    'FluxVectorController', 'FluxTorqueController/1', 'Mux ref/2', []
    'FluxVectorController', 'Mux ref/1', 'ref/1', []
    'FluxVectorController', 'tau_M_ref/1', 'Goto tau_M_ref/1', []
    'FluxVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', []
    'FluxVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 635.0, 'y', 315.0, 'x', 125.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'out/1', []
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.eps/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/2', {'x', 435.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_imfvc_speed_observer/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 175.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_imfvc_speed_observer/2', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_imfvc_speed_observer/1', 'w_M/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_imfvc_speed_observer/2', 'tau_L/1', {'x', 455.0}
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M_ref', 'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'psi_r', 'i_sd', 'i_sq'};
c.outputs = { ...
    'Speed (w_M_ref, w_M)', {'w_M_ref', 'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s, psi_r)', {'psi_s_ref', 'psi_s', 'psi_r'}
    'Current (i_sd, i_sq)', {'i_sd', 'i_sq'}
    };
blocks{4} = c;

% Observer-based VHz control
c = struct();
c.name = 'Observer-based VHz control';
c.sfunction = [];
c.mask_type = 'Observer-based VHz control (motulator)';
c.description = 'Observer-based V/Hz control of an induction machine drive (VHzControlSystem with ObserverBasedVHzController). The speed reference is in mechanical rad/s. Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VHzControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'ovhz_params';
c.params_args = {'vhz_ctrl', 'slew_rate', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 73.0 70.0 87.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 108.0 70.0 122.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 163.0 70.0 177.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 218.0 70.0 232.0], {'Port', '4'}
    'd_abc', 'Outport', [830.0 331.0 860.0 345.0], {'Port', '1'}
    'signals', 'Outport', [1470.0 318.0 1500.0 332.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [265.0 145.0 405.0 205.0], {'mfun_ovhz_get_measurement', 'ctrl_par.get_measurement.T_s', [3.0], 'ctrl_par.get_measurement'}
    'RateLimiter', 'MATLAB Function', [265.0 60.0 405.0 120.0], {'mfun_ovhz_rate_limiter', 'ctrl_par.RateLimiter.T_s', [1.0], 'ctrl_par.RateLimiter'}
    'PWM', 'Subsystem', [600.0 205.0 740.0 365.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. While the gates are blocked (the input enable is zero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'ObserverBasedVHzController', 'Subsystem', [830.0 70.0 970.0 230.0], {'ContentPreviewEnabled', 'off', 'Description', 'Observer-based V/Hz controller (ObserverBasedVHzController) with the default observer gain. The block tau_M_lpf is the low-pass filter of the torque estimate, whose output is the torque reference. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'Goto w_M', 'Goto', [600.0 38.0 670.0 52.0], {'GotoTag', 'w_M', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto fbk', 'Goto', [1045.0 58.0 1115.0 72.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1045.0 223.0 1115.0 237.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [1045.0 278.0 1115.0 292.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [1045.0 333.0 1115.0 347.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From w_M', 'From', [1045.0 388.0 1115.0 402.0], {'GotoTag', 'w_M', 'ShowName', 'off'}
    'ref.u_s', 'Selector', [1045.0 170.0 1095.0 200.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1205.0 95.0 1345.0 155.0], {'mfun_ovhz_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1205.0 265.0 1345.0 385.0], {'mfun_ovhz_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 3.0 2.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1418.0 265.0 1423.0 385.0], {'Inputs', '[2 2 3 2]', 'ShowName', 'off'}
    'From PWM.enable', 'From', [505.0 218.0 575.0 232.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 73.0 180.0 87.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/enable', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '1'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_ovhz_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.enable', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'PWM/Goto enable', 'Goto', [110.0 243.0 180.0 257.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/enable', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_ovhz_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_ovhz_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'ObserverBasedVHzController/w_M', 'Inport', [40.0 298.0 70.0 312.0], {'Port', '1'}
    'ObserverBasedVHzController/meas', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '2'}
    'ObserverBasedVHzController/u_c_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'ObserverBasedVHzController/u_c_zoh_ab', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'ObserverBasedVHzController/fbk', 'Outport', [1150.0 198.0 1180.0 212.0], {'Port', '1'}
    'ObserverBasedVHzController/ref', 'Outport', [1150.0 123.0 1180.0 137.0], {'Port', '2'}
    'ObserverBasedVHzController/FluxObserver', 'MATLAB Function', [175.0 145.0 315.0 265.0], {'mfun_ovhz_flux_observer', 'ctrl_par.ObserverBasedVHzController.FluxObserver.T_s', [22.0], 'ctrl_par.ObserverBasedVHzController.FluxObserver'}
    'ObserverBasedVHzController/meas.u_dc', 'Selector', [375.0 40.0 425.0 70.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '3'}
    'ObserverBasedVHzController/fbk.tau_M', 'Selector', [375.0 115.0 425.0 145.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '22'}
    'ObserverBasedVHzController/tau_M_lpf', 'Subsystem', [470.0 100.0 610.0 160.0], {'ContentPreviewEnabled', 'off'}
    'ObserverBasedVHzController/FluxReferenceGenerator', 'MATLAB Function', [685.0 85.0 825.0 175.0], {'mfun_ovhz_flux_reference_generator', '', [2.0], 'ctrl_par.ObserverBasedVHzController.FluxReferenceGenerator'}
    'ObserverBasedVHzController/FluxTorqueController', 'MATLAB Function', [900.0 115.0 1040.0 175.0], {'mfun_ovhz_flux_torque_controller', 'ctrl_par.ObserverBasedVHzController.FluxTorqueController.T_s', [2.0], 'ctrl_par.ObserverBasedVHzController.FluxTorqueController'}
    'ObserverBasedVHzController/Mux ref', 'Mux', [1098.0 100.0 1103.0 160.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'ObserverBasedVHzController/tau_M_lpf/tau_M', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'ObserverBasedVHzController/tau_M_lpf/tau_M_lpf', 'Outport', [380.0 63.0 410.0 77.0], {'Port', '1'}
    'ObserverBasedVHzController/tau_M_lpf/mfun_ovhz_torque_filter', 'MATLAB Function', [195.0 40.0 335.0 100.0], {'mfun_ovhz_torque_filter', 'ctrl_par.ObserverBasedVHzController.tau_M_lpf.T_s', [1.0], 'ctrl_par.ObserverBasedVHzController.tau_M_lpf'}
    'ObserverBasedVHzController/tau_M_lpf/Delay tau_M', 'UnitDelay', [113.0 55.0 148.0 85.0], {'SampleTime', 'ctrl_par.ObserverBasedVHzController.tau_M_lpf.T_s'}
    };
c.netlist.aligns = { ...
    '', 'Goto fbk', 'Inport', 1.0, 'ObserverBasedVHzController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'ObserverBasedVHzController', 'Outport', 1.0, 0.0
    '', 'RateLimiter', 'Outport', 1.0, 'ObserverBasedVHzController', 'Inport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'ObserverBasedVHzController', 'Inport', 2.0, 45.0
    '', 'Goto w_M', 'Inport', 1.0, 'RateLimiter', 'Outport', 1.0, -45.0
    '', 'PWM', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From PWM.enable', 'Outport', 1.0, 'PWM', 'Inport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.enable', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_ovhz_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_ovhz_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'enable', 'Outport', 1.0, 'mfun_ovhz_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_ovhz_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'ObserverBasedVHzController', 'FluxTorqueController', 'Inport', 1.0, 'FluxReferenceGenerator', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'FluxObserver', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 3.0, 45.0
    'ObserverBasedVHzController', 'meas.u_dc', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 1.0, -45.0
    'ObserverBasedVHzController', 'tau_M_lpf', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 2.0, 0.0
    'ObserverBasedVHzController', 'fbk', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController', 'fbk.tau_M', 'Outport', 1.0, 'tau_M_lpf', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M_lpf', 'Inport', 1.0, 'mfun_ovhz_torque_filter', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'Delay tau_M', 'Outport', 1.0, 'mfun_ovhz_torque_filter', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M', 'Outport', 1.0, 'Delay tau_M', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From PWM.enable/1', 'PWM/1', []
    '', 'w_M_ref/1', 'RateLimiter/1', {'x', 215.0}
    '', 'RateLimiter/1', 'ObserverBasedVHzController/1', []
    '', 'RateLimiter/1', 'Goto w_M/1', {'x', 430.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 230.0}
    '', 'get_measurement/1', 'PWM/2', {'x', 445.0}
    '', 'get_measurement/1', 'ObserverBasedVHzController/2', {'x', 765.0}
    '', 'PWM/1', 'ObserverBasedVHzController/3', {'x', 780.0}
    '', 'PWM/2', 'ObserverBasedVHzController/4', {'x', 795.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'ObserverBasedVHzController/1', 'Goto fbk/1', {'x', 995.0}
    '', 'ObserverBasedVHzController/1', 'modulate/1', []
    '', 'ObserverBasedVHzController/2', 'Goto ref/1', {'x', 1010.0}
    '', 'ObserverBasedVHzController/2', 'ref.u_s/1', {'x', 1010.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1170.0}
    '', 'modulate/1', 'PWM/3', {'x', 1385.0, 'y', 455.0, 'x', 460.0}
    '', 'modulate/2', 'PWM/4', {'x', 1370.0, 'y', 440.0, 'x', 475.0}
    '', 'From fbk/1', 'Monitored signals/1', []
    '', 'From ref/1', 'Monitored signals/2', {'x', 1140.0}
    '', 'From w_M/1', 'Monitored signals/3', {'x', 1155.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.enable/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'enable/1', 'Goto enable/1', []
    'PWM/get_realized_voltages', 'enable/1', 'mfun_ovhz_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_ovhz_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_ovhz_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_ovhz_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_ovhz_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'ObserverBasedVHzController', 'meas/1', 'FluxObserver/1', []
    'ObserverBasedVHzController', 'u_c_ab/1', 'FluxObserver/2', {'x', 95.0}
    'ObserverBasedVHzController', 'u_c_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'ObserverBasedVHzController', 'w_M/1', 'FluxObserver/4', {'x', 125.0}
    'ObserverBasedVHzController', 'meas/1', 'meas.u_dc/1', {'x', 140.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 340.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'FluxReferenceGenerator/3', {'x', 635.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'FluxTorqueController/2', {'x', 850.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'fbk/1', []
    'ObserverBasedVHzController', 'fbk.tau_M/1', 'tau_M_lpf/1', []
    'ObserverBasedVHzController', 'meas.u_dc/1', 'FluxReferenceGenerator/1', {'x', 650.0}
    'ObserverBasedVHzController', 'tau_M_lpf/1', 'FluxReferenceGenerator/2', []
    'ObserverBasedVHzController', 'FluxReferenceGenerator/1', 'FluxTorqueController/1', []
    'ObserverBasedVHzController', 'FluxReferenceGenerator/1', 'Mux ref/1', {'x', 865.0, 'y', 75.0, 'x', 1065.0}
    'ObserverBasedVHzController', 'FluxTorqueController/1', 'Mux ref/2', []
    'ObserverBasedVHzController', 'Mux ref/1', 'ref/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M/1', 'Delay tau_M/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'Delay tau_M/1', 'mfun_ovhz_torque_filter/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'mfun_ovhz_torque_filter/1', 'tau_M_lpf/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0];
c.signals = {'w_M_ref', 'w_s', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'psi_r', 'i_sd', 'i_sq'};
c.outputs = { ...
    'Speed (w_M_ref, w_s)', {'w_M_ref', 'w_s'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s, psi_r)', {'psi_s_ref', 'psi_s', 'psi_r'}
    'Current (i_sd, i_sq)', {'i_sd', 'i_sq'}
    };
blocks{5} = c;

% Open-loop VHz control
c = struct();
c.name = 'Open-loop VHz control';
c.sfunction = [];
c.mask_type = 'Open-loop VHz control (motulator)';
c.description = 'Open-loop V/Hz control of an induction machine drive (VHzControlSystem with OpenLoopVHzController). The speed reference is in mechanical rad/s, and the monitored current is in the coordinates of the controller. Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VHzControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'olvhz_params';
c.params_args = {'vhz_ctrl', 'slew_rate', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 113.0 70.0 127.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 168.0 70.0 182.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 223.0 70.0 237.0], {'Port', '4'}
    'd_abc', 'Outport', [830.0 331.0 860.0 345.0], {'Port', '1'}
    'signals', 'Outport', [1470.0 303.0 1500.0 317.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [265.0 145.0 405.0 205.0], {'mfun_olvhz_get_measurement', 'ctrl_par.get_measurement.T_s', [3.0], 'ctrl_par.get_measurement'}
    'RateLimiter', 'MATLAB Function', [265.0 60.0 405.0 120.0], {'mfun_olvhz_rate_limiter', 'ctrl_par.RateLimiter.T_s', [1.0], 'ctrl_par.RateLimiter'}
    'PWM', 'Subsystem', [600.0 205.0 740.0 365.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. While the gates are blocked (the input enable is zero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'OpenLoopVHzController', 'MATLAB Function', [830.0 75.0 970.0 195.0], {'mfun_olvhz_vhz_controller', 'ctrl_par.OpenLoopVHzController.T_s', [10.0 2.0], 'ctrl_par.OpenLoopVHzController'}
    'Goto w_M', 'Goto', [600.0 38.0 670.0 52.0], {'GotoTag', 'w_M', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto fbk', 'Goto', [1045.0 53.0 1115.0 67.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1045.0 218.0 1115.0 232.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [1045.0 273.0 1115.0 287.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [1045.0 328.0 1115.0 342.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From w_M', 'From', [1045.0 383.0 1115.0 397.0], {'GotoTag', 'w_M', 'ShowName', 'off'}
    'ref.u_s', 'Selector', [1045.0 165.0 1095.0 195.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'InputPortWidth', '2'}
    'modulate', 'MATLAB Function', [1205.0 90.0 1345.0 150.0], {'mfun_olvhz_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1205.0 265.0 1345.0 355.0], {'mfun_olvhz_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 2.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1418.0 265.0 1423.0 355.0], {'Inputs', '[2 2 2]', 'ShowName', 'off'}
    'From PWM.enable', 'From', [505.0 218.0 575.0 232.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 78.0 180.0 92.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/enable', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '1'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_olvhz_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.enable', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'PWM/Goto enable', 'Goto', [110.0 243.0 180.0 257.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/enable', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_olvhz_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_olvhz_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    };
c.netlist.aligns = { ...
    '', 'Goto fbk', 'Inport', 1.0, 'OpenLoopVHzController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'OpenLoopVHzController', 'Outport', 1.0, 0.0
    '', 'RateLimiter', 'Outport', 1.0, 'OpenLoopVHzController', 'Inport', 1.0, 0.0
    '', 'Goto w_M', 'Inport', 1.0, 'RateLimiter', 'Outport', 1.0, -45.0
    '', 'PWM', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From PWM.enable', 'Outport', 1.0, 'PWM', 'Inport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.enable', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_olvhz_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_olvhz_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'enable', 'Outport', 1.0, 'mfun_olvhz_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_olvhz_pwm_realized_voltage', 'Inport', 3.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From PWM.enable/1', 'PWM/1', []
    '', 'w_M_ref/1', 'RateLimiter/1', {'x', 215.0}
    '', 'RateLimiter/1', 'OpenLoopVHzController/1', []
    '', 'RateLimiter/1', 'Goto w_M/1', {'x', 430.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 230.0}
    '', 'get_measurement/1', 'PWM/2', {'x', 445.0}
    '', 'get_measurement/1', 'OpenLoopVHzController/2', {'x', 765.0}
    '', 'PWM/1', 'OpenLoopVHzController/3', {'x', 780.0}
    '', 'PWM/2', 'OpenLoopVHzController/4', {'x', 795.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'OpenLoopVHzController/1', 'Goto fbk/1', {'x', 995.0}
    '', 'OpenLoopVHzController/1', 'modulate/1', []
    '', 'OpenLoopVHzController/2', 'Goto ref/1', {'x', 1010.0}
    '', 'OpenLoopVHzController/2', 'ref.u_s/1', {'x', 1010.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1155.0}
    '', 'modulate/1', 'PWM/3', {'x', 1385.0, 'y', 450.0, 'x', 460.0}
    '', 'modulate/2', 'PWM/4', {'x', 1370.0, 'y', 435.0, 'x', 475.0}
    '', 'From fbk/1', 'Monitored signals/1', []
    '', 'From ref/1', 'Monitored signals/2', {'x', 1140.0}
    '', 'From w_M/1', 'Monitored signals/3', {'x', 1170.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.enable/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'enable/1', 'Goto enable/1', []
    'PWM/get_realized_voltages', 'enable/1', 'mfun_olvhz_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_olvhz_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_olvhz_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_olvhz_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_olvhz_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0];
c.signals = {'w_M_ref', 'w_s', 'u_s_ref', 'u_s', 'i_sd', 'i_sq'};
c.outputs = { ...
    'Speed (w_M_ref, w_s)', {'w_M_ref', 'w_s'}
    'Voltage (u_s_ref, u_s)', {'u_s_ref', 'u_s'}
    'Current (i_sd, i_sq)', {'i_sd', 'i_sq'}
    };
blocks{6} = c;

% Observer-based VHz control (SM)
c = struct();
c.name = 'Observer-based VHz control (SM)';
c.sfunction = [];
c.mask_type = 'Observer-based VHz control (SM) (motulator)';
c.description = 'Observer-based V/Hz control of a synchronous machine drive (VHzControlSystem with ObserverBasedVHzController). The speed reference is in mechanical rad/s. Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VHzControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'smvhz_params';
c.params_args = {'vhz_ctrl', 'slew_rate', 'pwm'};
c.inputs = {'enable', 'w_M_ref', 'i_s_abc', 'u_dc'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 73.0 70.0 87.0], {'Port', '1'}
    'w_M_ref', 'Inport', [40.0 108.0 70.0 122.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 163.0 70.0 177.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 218.0 70.0 232.0], {'Port', '4'}
    'd_abc', 'Outport', [830.0 331.0 860.0 345.0], {'Port', '1'}
    'signals', 'Outport', [1470.0 318.0 1500.0 332.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [265.0 145.0 405.0 205.0], {'mfun_smvhz_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'RateLimiter', 'MATLAB Function', [265.0 60.0 405.0 120.0], {'mfun_smvhz_rate_limiter', 'ctrl_par.RateLimiter.T_s', [1.0], 'ctrl_par.RateLimiter'}
    'PWM', 'Subsystem', [600.0 205.0 740.0 365.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. While the gates are blocked (the input enable is zero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'ObserverBasedVHzController', 'Subsystem', [830.0 70.0 970.0 230.0], {'ContentPreviewEnabled', 'off', 'Description', 'Observer-based V/Hz controller (ObserverBasedVHzController). The mask initialization resolves the defaults ([]). The block tau_M_lpf is the low-pass filter of the torque estimate, whose output is the torque reference. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'Goto w_M', 'Goto', [600.0 38.0 670.0 52.0], {'GotoTag', 'w_M', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto fbk', 'Goto', [1045.0 58.0 1115.0 72.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1045.0 223.0 1115.0 237.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [1045.0 278.0 1115.0 292.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [1045.0 333.0 1115.0 347.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'From w_M', 'From', [1045.0 388.0 1115.0 402.0], {'GotoTag', 'w_M', 'ShowName', 'off'}
    'ref.u_s', 'Selector', [1045.0 170.0 1095.0 200.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1205.0 95.0 1345.0 155.0], {'mfun_smvhz_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1205.0 265.0 1345.0 385.0], {'mfun_smvhz_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [2.0 2.0 2.0 3.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1418.0 265.0 1423.0 385.0], {'Inputs', '[2 2 2 3]', 'ShowName', 'off'}
    'From PWM.enable', 'From', [505.0 218.0 575.0 232.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 73.0 180.0 87.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/enable', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '1'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_smvhz_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.enable', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'PWM/Goto enable', 'Goto', [110.0 243.0 180.0 257.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/enable', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_smvhz_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_smvhz_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'ObserverBasedVHzController/w_M', 'Inport', [40.0 358.0 70.0 372.0], {'Port', '1'}
    'ObserverBasedVHzController/meas', 'Inport', [40.0 213.0 70.0 227.0], {'Port', '2'}
    'ObserverBasedVHzController/u_c_ab', 'Inport', [40.0 248.0 70.0 262.0], {'Port', '3'}
    'ObserverBasedVHzController/u_c_zoh_ab', 'Inport', [40.0 303.0 70.0 317.0], {'Port', '4'}
    'ObserverBasedVHzController/fbk', 'Outport', [1170.0 258.0 1200.0 272.0], {'Port', '1'}
    'ObserverBasedVHzController/ref', 'Outport', [1170.0 93.0 1200.0 107.0], {'Port', '2'}
    'ObserverBasedVHzController/FluxObserver', 'MATLAB Function', [175.0 205.0 315.0 325.0], {'mfun_smvhz_flux_observer', 'ctrl_par.ObserverBasedVHzController.FluxObserver.T_s', [23.0], 'ctrl_par.ObserverBasedVHzController.FluxObserver'}
    'ObserverBasedVHzController/Goto meas', 'Goto', [175.0 58.0 245.0 72.0], {'GotoTag', 'meas', 'ShowName', 'off', 'TagVisibility', 'local'}
    'ObserverBasedVHzController/From meas', 'From', [375.0 138.0 445.0 152.0], {'GotoTag', 'meas', 'ShowName', 'off'}
    'ObserverBasedVHzController/meas.u_dc', 'Selector', [490.0 130.0 540.0 160.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'ObserverBasedVHzController/fbk.tau_M', 'Selector', [375.0 55.0 425.0 85.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[15]', 'InputPortWidth', '23'}
    'ObserverBasedVHzController/fbk.w_m', 'Selector', [375.0 205.0 425.0 235.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[17]', 'InputPortWidth', '23'}
    'ObserverBasedVHzController/tau_M_lpf', 'Subsystem', [490.0 40.0 630.0 100.0], {'ContentPreviewEnabled', 'off'}
    'ObserverBasedVHzController/ReferenceGenerator', 'MATLAB Function', [705.0 55.0 845.0 145.0], {'mfun_smvhz_reference_generator', '', [2.0], 'ctrl_par.ObserverBasedVHzController.ReferenceGenerator'}
    'ObserverBasedVHzController/FluxTorqueController', 'MATLAB Function', [920.0 85.0 1060.0 145.0], {'mfun_smvhz_flux_torque_controller', 'ctrl_par.ObserverBasedVHzController.FluxTorqueController.T_s', [2.0], 'ctrl_par.ObserverBasedVHzController.FluxTorqueController'}
    'ObserverBasedVHzController/Mux ref', 'Mux', [1118.0 70.0 1123.0 130.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'ObserverBasedVHzController/tau_M_lpf/tau_M', 'Inport', [40.0 63.0 70.0 77.0], {'Port', '1'}
    'ObserverBasedVHzController/tau_M_lpf/tau_M_lpf', 'Outport', [380.0 63.0 410.0 77.0], {'Port', '1'}
    'ObserverBasedVHzController/tau_M_lpf/mfun_smvhz_torque_filter', 'MATLAB Function', [195.0 40.0 335.0 100.0], {'mfun_smvhz_torque_filter', 'ctrl_par.ObserverBasedVHzController.tau_M_lpf.T_s', [1.0], 'ctrl_par.ObserverBasedVHzController.tau_M_lpf'}
    'ObserverBasedVHzController/tau_M_lpf/Delay tau_M', 'UnitDelay', [113.0 55.0 148.0 85.0], {'SampleTime', 'ctrl_par.ObserverBasedVHzController.tau_M_lpf.T_s'}
    };
c.netlist.aligns = { ...
    '', 'Goto fbk', 'Inport', 1.0, 'ObserverBasedVHzController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'ObserverBasedVHzController', 'Outport', 1.0, 0.0
    '', 'RateLimiter', 'Outport', 1.0, 'ObserverBasedVHzController', 'Inport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'ObserverBasedVHzController', 'Inport', 2.0, 45.0
    '', 'Goto w_M', 'Inport', 1.0, 'RateLimiter', 'Outport', 1.0, -45.0
    '', 'PWM', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From PWM.enable', 'Outport', 1.0, 'PWM', 'Inport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.enable', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_smvhz_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_smvhz_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'enable', 'Outport', 1.0, 'mfun_smvhz_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_smvhz_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'ObserverBasedVHzController', 'FluxTorqueController', 'Inport', 1.0, 'ReferenceGenerator', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'tau_M_lpf', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController', 'meas.u_dc', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 2.0, 45.0
    'ObserverBasedVHzController', 'fbk.tau_M', 'Outport', 1.0, 'tau_M_lpf', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController', 'From meas', 'Outport', 1.0, 'meas.u_dc', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController', 'fbk.w_m', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 3.0, 90.0
    'ObserverBasedVHzController', 'FluxObserver', 'Outport', 1.0, 'fbk.w_m', 'Outport', 1.0, 45.0
    'ObserverBasedVHzController', 'fbk', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M_lpf', 'Inport', 1.0, 'mfun_smvhz_torque_filter', 'Outport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'Delay tau_M', 'Outport', 1.0, 'mfun_smvhz_torque_filter', 'Inport', 1.0, 0.0
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M', 'Outport', 1.0, 'Delay tau_M', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From PWM.enable/1', 'PWM/1', []
    '', 'w_M_ref/1', 'RateLimiter/1', {'x', 215.0}
    '', 'RateLimiter/1', 'ObserverBasedVHzController/1', []
    '', 'RateLimiter/1', 'Goto w_M/1', {'x', 430.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 230.0}
    '', 'get_measurement/1', 'PWM/2', {'x', 445.0}
    '', 'get_measurement/1', 'ObserverBasedVHzController/2', {'x', 765.0}
    '', 'PWM/1', 'ObserverBasedVHzController/3', {'x', 780.0}
    '', 'PWM/2', 'ObserverBasedVHzController/4', {'x', 795.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'ObserverBasedVHzController/1', 'Goto fbk/1', {'x', 995.0}
    '', 'ObserverBasedVHzController/1', 'modulate/1', []
    '', 'ObserverBasedVHzController/2', 'Goto ref/1', {'x', 1010.0}
    '', 'ObserverBasedVHzController/2', 'ref.u_s/1', {'x', 1010.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1170.0}
    '', 'modulate/1', 'PWM/3', {'x', 1385.0, 'y', 455.0, 'x', 460.0}
    '', 'modulate/2', 'PWM/4', {'x', 1370.0, 'y', 440.0, 'x', 475.0}
    '', 'From fbk/1', 'Monitored signals/1', []
    '', 'From ref/1', 'Monitored signals/2', {'x', 1140.0}
    '', 'From w_M/1', 'Monitored signals/3', {'x', 1155.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.enable/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'enable/1', 'Goto enable/1', []
    'PWM/get_realized_voltages', 'enable/1', 'mfun_smvhz_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_smvhz_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_smvhz_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_smvhz_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_smvhz_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'ObserverBasedVHzController', 'meas/1', 'FluxObserver/1', []
    'ObserverBasedVHzController', 'meas/1', 'Goto meas/1', {'x', 140.0}
    'ObserverBasedVHzController', 'u_c_ab/1', 'FluxObserver/2', {'x', 95.0}
    'ObserverBasedVHzController', 'u_c_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'ObserverBasedVHzController', 'w_M/1', 'FluxObserver/4', {'x', 125.0}
    'ObserverBasedVHzController', 'From meas/1', 'meas.u_dc/1', []
    'ObserverBasedVHzController', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 340.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'fbk.w_m/1', {'x', 340.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'FluxTorqueController/2', {'x', 885.0}
    'ObserverBasedVHzController', 'FluxObserver/1', 'fbk/1', []
    'ObserverBasedVHzController', 'fbk.tau_M/1', 'tau_M_lpf/1', []
    'ObserverBasedVHzController', 'tau_M_lpf/1', 'ReferenceGenerator/1', []
    'ObserverBasedVHzController', 'meas.u_dc/1', 'ReferenceGenerator/2', {'x', 655.0}
    'ObserverBasedVHzController', 'fbk.w_m/1', 'ReferenceGenerator/3', {'x', 670.0}
    'ObserverBasedVHzController', 'ReferenceGenerator/1', 'FluxTorqueController/1', []
    'ObserverBasedVHzController', 'ReferenceGenerator/1', 'Mux ref/1', {'x', 870.0, 'y', 45.0, 'x', 1085.0}
    'ObserverBasedVHzController', 'FluxTorqueController/1', 'Mux ref/2', []
    'ObserverBasedVHzController', 'Mux ref/1', 'ref/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'tau_M/1', 'Delay tau_M/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'Delay tau_M/1', 'mfun_smvhz_torque_filter/1', []
    'ObserverBasedVHzController/tau_M_lpf', 'mfun_smvhz_torque_filter/1', 'tau_M_lpf/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0];
c.signals = {'w_M_ref', 'w_c', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'theta_m', 'i_d', 'i_q'};
c.outputs = { ...
    'Speed (w_M_ref, w_c)', {'w_M_ref', 'w_c'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s)', {'psi_s_ref', 'psi_s'}
    'Angle and current (theta_m, i_d, i_q)', {'theta_m', 'i_d', 'i_q'}
    };
blocks{7} = c;

% Grid-following control
c = struct();
c.name = 'Grid-following control';
c.sfunction = [];
c.mask_type = 'Grid-following control (motulator)';
c.description = 'Current-vector grid-following control with a PLL in the power-control mode (GridConverterControlSystem with CurrentVectorController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of GridConverterControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'gfl_params';
c.params_args = {'inner_ctrl', 'pwm'};
c.inputs = {'enable', 'p_g_ref', 'q_g_ref', 'i_c_abc', 'u_g_line', 'u_dc'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'p_g_ref', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'q_g_ref', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'i_c_abc', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'u_g_line', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '5'}
    'u_dc', 'Inport', [40.0 298.0 70.0 312.0], {'Port', '6'}
    'd_abc', 'Outport', [890.0 381.0 920.0 395.0], {'Port', '1'}
    'signals', 'Outport', [1530.0 280.0 1560.0 294.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [250.0 180.0 390.0 270.0], {'mfun_gfl_get_measurement', 'ctrl_par.get_measurement.T_s', [5.0], 'ctrl_par.get_measurement'}
    'PWM', 'Subsystem', [570.0 255.0 710.0 415.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. While the gates are blocked (the input enable is zero), the realized voltage is the measured PCC voltage, as in get_feedback of the control system.'}
    'CurrentVectorController', 'Subsystem', [890.0 40.0 1030.0 240.0], {'ContentPreviewEnabled', 'off', 'Description', 'Grid-following current-vector controller (CurrentVectorController) in the power-control mode. Its parts are structs of their arguments, passed to the blocks inside it. While the gates are blocked (the input enable is zero), the power references are zero (compute_standby_output).'}
    'Goto fbk', 'Goto', [1105.0 38.0 1175.0 52.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1105.0 203.0 1175.0 217.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [1105.0 258.0 1175.0 272.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [1105.0 313.0 1175.0 327.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'ref.u_c', 'Selector', [1105.0 150.0 1155.0 180.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[5 6]', 'InputPortWidth', '6'}
    'modulate', 'MATLAB Function', [1265.0 75.0 1405.0 135.0], {'mfun_gfl_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1265.0 242.0 1405.0 332.0], {'mfun_gfl_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [4.0 4.0 3.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1478.0 242.0 1483.0 332.0], {'Inputs', '[4 4 3]', 'ShowName', 'off'}
    'From PWM.enable', 'From', [475.0 268.0 545.0 282.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From CurrentVectorController.enable', 'From', [795.0 53.0 865.0 67.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 43.0 180.0 57.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/enable', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '1'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_gfl_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.enable', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'PWM/Goto enable', 'Goto', [110.0 243.0 180.0 257.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/enable', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_gfl_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_gfl_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'CurrentVectorController/enable', 'Inport', [40.0 358.0 70.0 372.0], {'Port', '1'}
    'CurrentVectorController/p_g_ref', 'Inport', [40.0 88.0 70.0 102.0], {'Port', '2'}
    'CurrentVectorController/q_g_ref', 'Inport', [40.0 123.0 70.0 137.0], {'Port', '3'}
    'CurrentVectorController/meas', 'Inport', [40.0 245.0 70.0 259.0], {'Port', '4'}
    'CurrentVectorController/u_c_ab', 'Inport', [40.0 303.0 70.0 317.0], {'Port', '5'}
    'CurrentVectorController/fbk', 'Outport', [1190.0 260.0 1220.0 274.0], {'Port', '1'}
    'CurrentVectorController/ref', 'Outport', [1190.0 95.0 1220.0 109.0], {'Port', '2'}
    'CurrentVectorController/PLL', 'MATLAB Function', [340.0 237.0 480.0 297.0], {'mfun_gfl_pll', 'ctrl_par.CurrentVectorController.PLL.T_s', [13.0], 'ctrl_par.CurrentVectorController.PLL'}
    'CurrentVectorController/fbk.u_g', 'Selector', [540.0 162.0 590.0 192.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[5]', 'InputPortWidth', '13'}
    'CurrentVectorController/compute_standby_output', 'MATLAB Function', [340.0 50.0 480.0 140.0], {'mfun_gfl_standby_output', '', [1.0 1.0], ''}
    'CurrentVectorController/CurrentReferenceGenerator', 'MATLAB Function', [665.0 57.0 805.0 147.0], {'mfun_gfl_current_reference_generator', '', [1.0 1.0 2.0], 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator'}
    'CurrentVectorController/CurrentController', 'MATLAB Function', [910.0 117.0 1050.0 177.0], {'mfun_gfl_current_controller', 'ctrl_par.CurrentVectorController.CurrentController.T_s', [2.0], 'ctrl_par.CurrentVectorController.CurrentController'}
    'CurrentVectorController/Mux ref', 'Mux', [1138.0 42.0 1143.0 162.0], {'Inputs', '[1 1 2 2]', 'ShowName', 'off'}
    'CurrentVectorController/From compute_standby_output.enable', 'From', [245.0 58.0 315.0 72.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'CurrentVectorController/Goto enable', 'Goto', [110.0 358.0 180.0 372.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    };
c.netlist.aligns = { ...
    '', 'Goto fbk', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, 0.0
    '', 'q_g_ref', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 3.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 4.0, 45.0
    '', 'PWM', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'ref.u_c', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_c', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From PWM.enable', 'Outport', 1.0, 'PWM', 'Inport', 1.0, 0.0
    '', 'From CurrentVectorController.enable', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.enable', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_gfl_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_gfl_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'enable', 'Outport', 1.0, 'mfun_gfl_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_gfl_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'CurrentReferenceGenerator', 'Inport', 1.0, 'compute_standby_output', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'CurrentController', 'Inport', 1.0, 'CurrentReferenceGenerator', 'Outport', 3.0, 0.0
    'CurrentVectorController', 'Mux ref', 'Inport', 4.0, 'CurrentController', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'p_g_ref', 'Outport', 1.0, 'compute_standby_output', 'Inport', 2.0, 0.0
    'CurrentVectorController', 'fbk.u_g', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 3.0, 45.0
    'CurrentVectorController', 'PLL', 'Outport', 1.0, 'fbk.u_g', 'Inport', 1.0, 90.0
    'CurrentVectorController', 'fbk', 'Inport', 1.0, 'PLL', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'meas', 'Outport', 1.0, 'PLL', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'From compute_standby_output.enable', 'Outport', 1.0, 'compute_standby_output', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From PWM.enable/1', 'PWM/1', []
    '', 'From CurrentVectorController.enable/1', 'CurrentVectorController/1', []
    '', 'p_g_ref/1', 'CurrentVectorController/2', {'x', 735.0}
    '', 'q_g_ref/1', 'CurrentVectorController/3', []
    '', 'i_c_abc/1', 'get_measurement/1', []
    '', 'u_g_line/1', 'get_measurement/2', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/3', {'x', 215.0}
    '', 'get_measurement/1', 'PWM/2', {'x', 415.0}
    '', 'get_measurement/1', 'CurrentVectorController/4', {'x', 750.0}
    '', 'PWM/1', 'CurrentVectorController/5', {'x', 765.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'CurrentVectorController/1', 'Goto fbk/1', {'x', 1055.0}
    '', 'CurrentVectorController/1', 'modulate/1', []
    '', 'CurrentVectorController/2', 'Goto ref/1', {'x', 1070.0}
    '', 'CurrentVectorController/2', 'ref.u_c/1', {'x', 1070.0}
    '', 'ref.u_c/1', 'modulate/2', {'x', 1230.0}
    '', 'modulate/1', 'PWM/3', {'x', 1445.0, 'y', 470.0, 'x', 430.0}
    '', 'modulate/2', 'PWM/4', {'x', 1430.0, 'y', 455.0, 'x', 445.0}
    '', 'From fbk/1', 'Monitored signals/1', {'x', 1200.0}
    '', 'From ref/1', 'Monitored signals/2', {'x', 1215.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.enable/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'enable/1', 'Goto enable/1', []
    'PWM/get_realized_voltages', 'enable/1', 'mfun_gfl_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_gfl_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_gfl_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_gfl_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_gfl_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'CurrentVectorController', 'From compute_standby_output.enable/1', 'compute_standby_output/1', []
    'CurrentVectorController', 'p_g_ref/1', 'compute_standby_output/2', []
    'CurrentVectorController', 'q_g_ref/1', 'compute_standby_output/3', {'x', 200.0}
    'CurrentVectorController', 'meas/1', 'PLL/1', []
    'CurrentVectorController', 'u_c_ab/1', 'PLL/2', {'x', 215.0}
    'CurrentVectorController', 'PLL/1', 'fbk.u_g/1', {'x', 505.0}
    'CurrentVectorController', 'PLL/1', 'CurrentController/2', {'x', 875.0}
    'CurrentVectorController', 'PLL/1', 'fbk/1', []
    'CurrentVectorController', 'compute_standby_output/1', 'CurrentReferenceGenerator/1', []
    'CurrentVectorController', 'compute_standby_output/2', 'CurrentReferenceGenerator/2', {'x', 615.0}
    'CurrentVectorController', 'fbk.u_g/1', 'CurrentReferenceGenerator/3', {'x', 630.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/3', 'CurrentController/1', []
    'CurrentVectorController', 'CurrentReferenceGenerator/3', 'Mux ref/3', {'x', 860.0, 'y', 75.0, 'x', 1090.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/1', 'Mux ref/1', {'x', 830.0, 'y', 45.0, 'x', 1075.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/2', 'Mux ref/2', {'x', 845.0, 'y', 60.0, 'x', 1105.0}
    'CurrentVectorController', 'CurrentController/1', 'Mux ref/4', []
    'CurrentVectorController', 'Mux ref/1', 'ref/1', []
    'CurrentVectorController', 'enable/1', 'Goto enable/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 1.0 3.0 2.0 1.0];
c.signals = {'p_g_ref', 'p_g', 'q_g_ref', 'q_g', 'i_c_d_ref', 'i_c_d', 'i_c_q_ref', 'i_c_q', 'u_g', 'w_g', 'theta_c'};
c.outputs = { ...
    'Power (p_g_ref, p_g, q_g_ref, q_g)', {'p_g_ref', 'p_g', 'q_g_ref', 'q_g'}
    'Current (i_c_d_ref, i_c_d, i_c_q_ref, i_c_q)', {'i_c_d_ref', 'i_c_d', 'i_c_q_ref', 'i_c_q'}
    'PLL (u_g, w_g, theta_c)', {'u_g', 'w_g', 'theta_c'}
    };
blocks{8} = c;

% Grid-forming control
c = struct();
c.name = 'Grid-forming control';
c.sfunction = [];
c.mask_type = 'Grid-forming control (motulator)';
c.description = 'Disturbance-observer-based grid-forming control in the power-control mode, with the transparent current limitation (GridConverterControlSystem with ObserverBasedGridFormingController). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of GridConverterControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'gfm_params';
c.params_args = {'inner_ctrl', 'pwm'};
c.inputs = {'enable', 'p_g_ref', 'v_c_ref', 'i_c_abc', 'u_g_line', 'u_dc'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'p_g_ref', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'v_c_ref', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'i_c_abc', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'u_g_line', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '5'}
    'u_dc', 'Inport', [40.0 298.0 70.0 312.0], {'Port', '6'}
    'd_abc', 'Outport', [905.0 381.0 935.0 395.0], {'Port', '1'}
    'signals', 'Outport', [1530.0 298.0 1560.0 312.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [250.0 180.0 390.0 270.0], {'mfun_gfm_get_measurement', 'ctrl_par.get_measurement.T_s', [5.0], 'ctrl_par.get_measurement'}
    'PWM', 'Subsystem', [570.0 255.0 710.0 415.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. While the gates are blocked (the input enable is zero), the realized voltage is the measured PCC voltage, as in get_feedback of the control system.'}
    'ObserverBasedGridFormingController', 'Subsystem', [905.0 40.0 1045.0 280.0], {'ContentPreviewEnabled', 'off', 'Description', 'Disturbance-observer-based grid-forming controller (ObserverBasedGridFormingController) in the power-control mode, with the transparent current limitation. The block compute_output is its compute_output before the current limiter (the correction of the reactive current), and the blocks current_reference and voltage_reference are that after it.'}
    'Goto fbk', 'Goto', [1120.0 48.0 1190.0 62.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1120.0 213.0 1190.0 227.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From fbk', 'From', [1120.0 268.0 1190.0 282.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref', 'From', [1120.0 323.0 1190.0 337.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'ref.u_c', 'Selector', [1120.0 160.0 1170.0 190.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[5 6]', 'InputPortWidth', '6'}
    'modulate', 'MATLAB Function', [1265.0 85.0 1405.0 145.0], {'mfun_gfm_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1265.0 245.0 1405.0 365.0], {'mfun_gfm_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [3.0 2.0 4.0 1.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1478.0 245.0 1483.0 365.0], {'Inputs', '[3 2 4 1]', 'ShowName', 'off'}
    'From PWM.enable', 'From', [475.0 268.0 545.0 282.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From ObserverBasedGridFormingController.enable', 'From', [810.0 53.0 880.0 67.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 43.0 180.0 57.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/enable', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '1'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_gfm_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.enable', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'PWM/Goto enable', 'Goto', [110.0 243.0 180.0 257.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/enable', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_gfm_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_gfm_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'ObserverBasedGridFormingController/enable', 'Inport', [40.0 438.0 70.0 452.0], {'Port', '1'}
    'ObserverBasedGridFormingController/p_g_ref', 'Inport', [40.0 93.0 70.0 107.0], {'Port', '2'}
    'ObserverBasedGridFormingController/v_c_ref', 'Inport', [40.0 183.0 70.0 197.0], {'Port', '3'}
    'ObserverBasedGridFormingController/meas', 'Inport', [40.0 273.0 70.0 287.0], {'Port', '4'}
    'ObserverBasedGridFormingController/u_c_ab', 'Inport', [40.0 328.0 70.0 342.0], {'Port', '5'}
    'ObserverBasedGridFormingController/u_c_zoh_ab', 'Inport', [40.0 383.0 70.0 397.0], {'Port', '6'}
    'ObserverBasedGridFormingController/fbk', 'Outport', [1740.0 303.0 1770.0 317.0], {'Port', '1'}
    'ObserverBasedGridFormingController/ref', 'Outport', [1740.0 213.0 1770.0 227.0], {'Port', '2'}
    'ObserverBasedGridFormingController/DisturbanceObserver', 'MATLAB Function', [280.0 265.0 420.0 355.0], {'mfun_gfm_disturbance_observer', 'ctrl_par.ObserverBasedGridFormingController.DisturbanceObserver.T_s', [14.0], 'ctrl_par.ObserverBasedGridFormingController.DisturbanceObserver'}
    'ObserverBasedGridFormingController/compute_output', 'MATLAB Function', [480.0 175.0 620.0 235.0], {'mfun_gfm_reactive_current_correction', '', [2.0], 'ctrl_par.ObserverBasedGridFormingController.compute_output'}
    'ObserverBasedGridFormingController/CurrentLimiter', 'MATLAB Function', [665.0 175.0 805.0 235.0], {'mfun_gfm_current_limiter', '', [2.0], 'ctrl_par.ObserverBasedGridFormingController.CurrentLimiter'}
    'ObserverBasedGridFormingController/current_reference', 'MATLAB Function', [895.0 130.0 1035.0 250.0], {'mfun_gfm_current_reference', '', [1.0 1.0 2.0], 'ctrl_par.ObserverBasedGridFormingController.current_reference'}
    'ObserverBasedGridFormingController/compute_standby_output', 'MATLAB Function', [1215.0 125.0 1355.0 275.0], {'mfun_gfm_standby_output', '', [1.0 1.0 2.0], ''}
    'ObserverBasedGridFormingController/voltage_reference', 'MATLAB Function', [1460.0 235.0 1600.0 295.0], {'mfun_gfm_voltage_reference', '', [2.0], 'ctrl_par.ObserverBasedGridFormingController.voltage_reference'}
    'ObserverBasedGridFormingController/Mux ref', 'Mux', [1688.0 160.0 1693.0 280.0], {'Inputs', '[1 1 2 2]', 'ShowName', 'off'}
    'ObserverBasedGridFormingController/From compute_standby_output.enable', 'From', [1120.0 133.0 1190.0 147.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'ObserverBasedGridFormingController/Goto enable', 'Goto', [110.0 438.0 180.0 452.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    };
c.netlist.aligns = { ...
    '', 'Goto fbk', 'Inport', 1.0, 'ObserverBasedGridFormingController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'ObserverBasedGridFormingController', 'Outport', 1.0, 0.0
    '', 'v_c_ref', 'Outport', 1.0, 'ObserverBasedGridFormingController', 'Inport', 3.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'ObserverBasedGridFormingController', 'Inport', 4.0, 45.0
    '', 'PWM', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'ref.u_c', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_c', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From PWM.enable', 'Outport', 1.0, 'PWM', 'Inport', 1.0, 0.0
    '', 'From ObserverBasedGridFormingController.enable', 'Outport', 1.0, 'ObserverBasedGridFormingController', 'Inport', 1.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.enable', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_gfm_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_gfm_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'enable', 'Outport', 1.0, 'mfun_gfm_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_gfm_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'ObserverBasedGridFormingController', 'CurrentLimiter', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'current_reference', 'Inport', 3.0, 'CurrentLimiter', 'Outport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'compute_standby_output', 'Inport', 4.0, 'current_reference', 'Outport', 3.0, 0.0
    'ObserverBasedGridFormingController', 'voltage_reference', 'Inport', 1.0, 'compute_standby_output', 'Outport', 3.0, 0.0
    'ObserverBasedGridFormingController', 'Mux ref', 'Inport', 4.0, 'voltage_reference', 'Outport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'p_g_ref', 'Outport', 1.0, 'compute_output', 'Inport', 1.0, -90.0
    'ObserverBasedGridFormingController', 'v_c_ref', 'Outport', 1.0, 'compute_output', 'Inport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'DisturbanceObserver', 'Outport', 1.0, 'compute_output', 'Inport', 2.0, 90.0
    'ObserverBasedGridFormingController', 'fbk', 'Inport', 1.0, 'DisturbanceObserver', 'Outport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'meas', 'Outport', 1.0, 'DisturbanceObserver', 'Inport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'From compute_standby_output.enable', 'Outport', 1.0, 'compute_standby_output', 'Inport', 1.0, 0.0
    'ObserverBasedGridFormingController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From PWM.enable/1', 'PWM/1', []
    '', 'From ObserverBasedGridFormingController.enable/1', 'ObserverBasedGridFormingController/1', []
    '', 'p_g_ref/1', 'ObserverBasedGridFormingController/2', {'x', 735.0}
    '', 'v_c_ref/1', 'ObserverBasedGridFormingController/3', []
    '', 'i_c_abc/1', 'get_measurement/1', []
    '', 'u_g_line/1', 'get_measurement/2', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/3', {'x', 215.0}
    '', 'get_measurement/1', 'PWM/2', {'x', 415.0}
    '', 'get_measurement/1', 'ObserverBasedGridFormingController/4', {'x', 750.0}
    '', 'PWM/1', 'ObserverBasedGridFormingController/5', {'x', 765.0}
    '', 'PWM/2', 'ObserverBasedGridFormingController/6', {'x', 780.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'ObserverBasedGridFormingController/1', 'Goto fbk/1', {'x', 1070.0}
    '', 'ObserverBasedGridFormingController/1', 'modulate/1', []
    '', 'ObserverBasedGridFormingController/2', 'Goto ref/1', []
    '', 'ObserverBasedGridFormingController/2', 'ref.u_c/1', {'x', 1085.0}
    '', 'ref.u_c/1', 'modulate/2', {'x', 1230.0}
    '', 'modulate/1', 'PWM/3', {'x', 1445.0, 'y', 470.0, 'x', 430.0}
    '', 'modulate/2', 'PWM/4', {'x', 1430.0, 'y', 455.0, 'x', 445.0}
    '', 'From fbk/1', 'Monitored signals/1', []
    '', 'From ref/1', 'Monitored signals/2', {'x', 1215.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.enable/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'enable/1', 'Goto enable/1', []
    'PWM/get_realized_voltages', 'enable/1', 'mfun_gfm_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_gfm_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_gfm_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_gfm_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_gfm_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'ObserverBasedGridFormingController', 'From compute_standby_output.enable/1', 'compute_standby_output/1', []
    'ObserverBasedGridFormingController', 'meas/1', 'DisturbanceObserver/1', []
    'ObserverBasedGridFormingController', 'u_c_ab/1', 'DisturbanceObserver/2', {'x', 215.0}
    'ObserverBasedGridFormingController', 'u_c_zoh_ab/1', 'DisturbanceObserver/3', {'x', 230.0}
    'ObserverBasedGridFormingController', 'DisturbanceObserver/1', 'compute_output/2', {'x', 445.0}
    'ObserverBasedGridFormingController', 'DisturbanceObserver/1', 'current_reference/4', {'x', 860.0}
    'ObserverBasedGridFormingController', 'DisturbanceObserver/1', 'compute_standby_output/5', {'x', 1090.0}
    'ObserverBasedGridFormingController', 'DisturbanceObserver/1', 'voltage_reference/2', {'x', 1380.0}
    'ObserverBasedGridFormingController', 'DisturbanceObserver/1', 'fbk/1', []
    'ObserverBasedGridFormingController', 'v_c_ref/1', 'compute_output/1', []
    'ObserverBasedGridFormingController', 'v_c_ref/1', 'current_reference/2', {'x', 245.0, 'y', 135.0, 'x', 830.0}
    'ObserverBasedGridFormingController', 'p_g_ref/1', 'current_reference/1', {'x', 200.0, 'y', 120.0, 'x', 845.0}
    'ObserverBasedGridFormingController', 'compute_output/1', 'CurrentLimiter/1', []
    'ObserverBasedGridFormingController', 'CurrentLimiter/1', 'current_reference/3', []
    'ObserverBasedGridFormingController', 'current_reference/1', 'compute_standby_output/2', {'x', 1075.0}
    'ObserverBasedGridFormingController', 'current_reference/2', 'compute_standby_output/3', {'x', 1060.0}
    'ObserverBasedGridFormingController', 'current_reference/3', 'compute_standby_output/4', []
    'ObserverBasedGridFormingController', 'compute_standby_output/3', 'voltage_reference/1', []
    'ObserverBasedGridFormingController', 'compute_standby_output/3', 'Mux ref/3', {'x', 1425.0, 'y', 195.0, 'x', 1625.0}
    'ObserverBasedGridFormingController', 'compute_standby_output/1', 'Mux ref/1', {'x', 1395.0, 'y', 40.0, 'x', 1655.0}
    'ObserverBasedGridFormingController', 'compute_standby_output/2', 'Mux ref/2', {'x', 1410.0, 'y', 55.0, 'x', 1640.0}
    'ObserverBasedGridFormingController', 'voltage_reference/1', 'Mux ref/4', []
    'ObserverBasedGridFormingController', 'Mux ref/1', 'ref/1', []
    'ObserverBasedGridFormingController', 'enable/1', 'Goto enable/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 1.0 3.0 2.0 1.0];
c.signals = {'p_g_ref', 'p_g', 'q_g', 'v_c_ref', 'v_c', 'i_c_d_ref', 'i_c_d', 'i_c_q_ref', 'i_c_q', 'theta_c'};
c.outputs = { ...
    'Power (p_g_ref, p_g, q_g)', {'p_g_ref', 'p_g', 'q_g'}
    'Voltage (v_c_ref, v_c)', {'v_c_ref', 'v_c'}
    'Current (i_c_d_ref, i_c_d, i_c_q_ref, i_c_q)', {'i_c_d_ref', 'i_c_d', 'i_c_q_ref', 'i_c_q'}
    'Angle (theta_c)', {'theta_c'}
    };
blocks{9} = c;

% Flux-vector control (torque)
c = struct();
c.name = 'Flux-vector control (torque)';
c.sfunction = [];
c.mask_type = 'Flux-vector control (torque) (motulator)';
c.description = 'Torque control of a synchronous machine drive with flux-vector control (VectorControlSystem with FluxVectorController, without the speed controller). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'fvc_torque_params';
c.params_args = {'vector_ctrl', 'pwm'};
c.inputs = {'enable', 'tau_M_ref', 'i_s_abc', 'u_dc', 'theta_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '1'}
    'tau_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'theta_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [765.0 391.0 795.0 405.0], {'Port', '1'}
    'signals', 'Outport', [1405.0 428.0 1435.0 442.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [160.0 150.0 300.0 240.0], {'mfun_fvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [980.0 123.0 1050.0 137.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [980.0 288.0 1050.0 302.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [360.0 38.0 430.0 52.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From standby', 'From', [360.0 318.0 430.0 332.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [980.0 343.0 1050.0 357.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [980.0 398.0 1050.0 412.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [980.0 453.0 1050.0 467.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [160.0 60.0 300.0 120.0], {'mfun_fvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'torque_reference', 'MATLAB Function', [535.0 75.0 675.0 135.0], {'mfun_fvc_torque_reference', 'ctrl_par.torque_reference.T_s', [1.0], 'ctrl_par.torque_reference'}
    'PWM', 'Subsystem', [535.0 265.0 675.0 425.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'FluxVectorController', 'Subsystem', [765.0 135.0 905.0 295.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-vector controller (FluxVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'ref.u_s', 'Selector', [980.0 235.0 1030.0 265.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1140.0 160.0 1280.0 250.0], {'mfun_fvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1140.0 375.0 1280.0 495.0], {'mfun_fvc_torque_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [1.0 2.0 2.0 3.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1358.0 375.0 1363.0 495.0], {'Inputs', '[1 2 2 3]', 'ShowName', 'off'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_fvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_fvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_fvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'FluxVectorController/tau_M_ref', 'Inport', [40.0 58.0 70.0 72.0], {'Port', '1'}
    'FluxVectorController/meas', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '2'}
    'FluxVectorController/u_c_ab', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '3'}
    'FluxVectorController/u_c_zoh_ab', 'Inport', [40.0 338.0 70.0 352.0], {'Port', '4'}
    'FluxVectorController/fbk', 'Outport', [950.0 268.0 980.0 282.0], {'Port', '1'}
    'FluxVectorController/ref', 'Outport', [950.0 88.0 980.0 102.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver', 'Subsystem', [160.0 215.0 300.0 335.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver). The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'FluxVectorController/meas.u_dc', 'Selector', [360.0 125.0 410.0 155.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'FluxVectorController/fbk.w_m', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[17]', 'InputPortWidth', '23'}
    'FluxVectorController/ReferenceGenerator', 'MATLAB Function', [485.0 50.0 625.0 140.0], {'mfun_fvc_reference_generator', '', [2.0], 'ctrl_par.FluxVectorController.ReferenceGenerator'}
    'FluxVectorController/FluxTorqueController', 'MATLAB Function', [700.0 80.0 840.0 140.0], {'mfun_fvc_flux_torque_controller', 'ctrl_par.FluxVectorController.FluxTorqueController.T_s', [2.0], 'ctrl_par.FluxVectorController.FluxTorqueController'}
    'FluxVectorController/Mux ref', 'Mux', [898.0 65.0 903.0 125.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'FluxVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 103.0 70.0 117.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/out', 'Outport', [705.0 123.0 735.0 137.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_fvc_flux_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver.T_s', [2.0 23.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver'}
    'FluxVectorController/SpeedFluxObserver/Goto init', 'Goto', [360.0 63.0 430.0 77.0], {'GotoTag', 'init', 'ShowName', 'off', 'TagVisibility', 'local'}
    'FluxVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '23'}
    'FluxVectorController/SpeedFluxObserver/From init', 'From', [360.0 228.0 430.0 242.0], {'GotoTag', 'init', 'ShowName', 'off'}
    'FluxVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 285.0 410.0 315.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[15]', 'InputPortWidth', '23'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [505.0 175.0 645.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given. The input init = [flag w_M] initializes the speed estimate to w_M at the flying start after the release of the gates (SpeedFluxObserver.catch).'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/init', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 55.0 520.0 69.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 101.0 520.0 115.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/mfun_fvc_speed_observer', 'MATLAB Function', [305.0 40.0 445.0 130.0], {'mfun_fvc_speed_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [133.0 40.0 168.0 70.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay init', 'UnitDelay', [223.0 70.0 258.0 100.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, -45.0
    '', 'torque_reference', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'torque_reference', 'Outport', 1.0, 90.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'FluxVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_fvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'FluxVectorController', 'FluxTorqueController', 'Inport', 1.0, 'ReferenceGenerator', 'Outport', 1.0, 0.0
    'FluxVectorController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'FluxVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'FluxVectorController', 'tau_M_ref', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 1.0, 0.0
    'FluxVectorController', 'meas.u_dc', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 2.0, 45.0
    'FluxVectorController', 'SpeedFluxObserver', 'Inport', 1.0, 'fbk.w_m', 'Outport', 1.0, 45.0
    'FluxVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'Goto init', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_fvc_speed_observer', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_L', 'Inport', 1.0, 'mfun_fvc_speed_observer', 'Outport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 3.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init', 'Outport', 1.0, 'mfun_fvc_speed_observer', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'enable/1', 'standby/1', []
    '', 'standby/1', 'torque_reference/1', []
    '', 'standby/1', 'Goto standby/1', {'x', 325.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1105.0}
    '', 'tau_M_ref/1', 'torque_reference/2', {'x', 455.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 95.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 110.0}
    '', 'theta_M/1', 'get_measurement/3', {'x', 125.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 470.0}
    '', 'get_measurement/1', 'FluxVectorController/2', []
    '', 'torque_reference/1', 'FluxVectorController/1', {'x', 700.0}
    '', 'PWM/1', 'FluxVectorController/3', {'x', 715.0}
    '', 'PWM/2', 'FluxVectorController/4', {'x', 730.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'FluxVectorController/1', 'Goto fbk/1', {'x', 930.0}
    '', 'FluxVectorController/1', 'modulate/1', []
    '', 'FluxVectorController/2', 'Goto ref/1', {'x', 945.0}
    '', 'FluxVectorController/2', 'ref.u_s/1', {'x', 945.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1090.0}
    '', 'modulate/1', 'PWM/3', {'x', 1320.0, 'y', 550.0, 'x', 485.0}
    '', 'modulate/2', 'PWM/4', {'x', 1305.0, 'y', 535.0, 'x', 500.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1075.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 215.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 200.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 230.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_fvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_fvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_fvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_fvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_fvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'FluxVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'FluxVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 95.0}
    'FluxVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 110.0}
    'FluxVectorController', 'meas/1', 'meas.u_dc/1', {'x', 125.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk.w_m/1', {'x', 325.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxTorqueController/2', {'x', 665.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'FluxVectorController', 'tau_M_ref/1', 'ReferenceGenerator/1', []
    'FluxVectorController', 'meas.u_dc/1', 'ReferenceGenerator/2', {'x', 435.0}
    'FluxVectorController', 'fbk.w_m/1', 'ReferenceGenerator/3', {'x', 450.0}
    'FluxVectorController', 'ReferenceGenerator/1', 'FluxTorqueController/1', []
    'FluxVectorController', 'ReferenceGenerator/1', 'Mux ref/1', {'x', 650.0, 'y', 40.0, 'x', 865.0}
    'FluxVectorController', 'FluxTorqueController/1', 'Mux ref/2', []
    'FluxVectorController', 'Mux ref/1', 'ref/1', []
    'FluxVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 670.0, 'y', 355.0, 'x', 125.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'out/1', []
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.eps/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.tau_M/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'Goto init/1', []
    'FluxVectorController/SpeedFluxObserver', 'From init/1', 'SpeedObserver/2', {'x', 455.0}
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/3', {'x', 470.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_fvc_speed_observer/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'init/1', 'Delay init/1', {'x', 190.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init/1', 'mfun_fvc_speed_observer/2', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_fvc_speed_observer/3', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_fvc_speed_observer/1', 'w_M/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_fvc_speed_observer/2', 'tau_L/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'theta_m', 'i_d', 'i_q'};
c.outputs = { ...
    'Speed (w_M)', {'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s)', {'psi_s_ref', 'psi_s'}
    'Angle and current (theta_m, i_d, i_q)', {'theta_m', 'i_d', 'i_q'}
    };
blocks{10} = c;

% Current-vector control (SM, torque)
c = struct();
c.name = 'Current-vector control (SM, torque)';
c.sfunction = [];
c.mask_type = 'Current-vector control (SM, torque) (motulator)';
c.description = 'Torque control of a synchronous machine drive with current-vector control (VectorControlSystem with CurrentVectorController, without the speed controller). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'smcvc_torque_params';
c.params_args = {'vector_ctrl', 'pwm'};
c.inputs = {'enable', 'tau_M_ref', 'i_s_abc', 'u_dc', 'theta_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '1'}
    'tau_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'theta_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1065.0 398.0 1095.0 412.0], {'Port', '1'}
    'signals', 'Outport', [1705.0 448.0 1735.0 462.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [355.0 150.0 495.0 240.0], {'mfun_smcvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1280.0 143.0 1350.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1280.0 308.0 1350.0 322.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [555.0 38.0 625.0 52.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From standby', 'From', [555.0 318.0 625.0 332.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1280.0 363.0 1350.0 377.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1280.0 418.0 1350.0 432.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1280.0 473.0 1350.0 487.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [355.0 60.0 495.0 120.0], {'mfun_smcvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'torque_reference', 'MATLAB Function', [730.0 75.0 870.0 135.0], {'mfun_smcvc_torque_reference', 'ctrl_par.torque_reference.T_s', [1.0], 'ctrl_par.torque_reference'}
    'PWM', 'Subsystem', [730.0 265.0 870.0 425.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'CurrentVectorController', 'Subsystem', [1065.0 135.0 1205.0 375.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current-vector controller (CurrentVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The inputs u_c_lim_ab (the limited voltage reference of the PWM) and enable (the gate enable) are used by the direct discrete-time current controller. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'ref.u_s', 'Selector', [1280.0 255.0 1330.0 285.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[5 6]', 'InputPortWidth', '6'}
    'modulate', 'MATLAB Function', [1440.0 180.0 1580.0 270.0], {'mfun_smcvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1440.0 395.0 1580.0 515.0], {'mfun_smcvc_torque_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [1.0 2.0 2.0 4.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1658.0 395.0 1663.0 515.0], {'Inputs', '[1 2 2 4]', 'ShowName', 'off'}
    'From standby.enable', 'From', [260.0 83.0 330.0 97.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From CurrentVectorController.enable', 'From', [970.0 348.0 1040.0 362.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 83.0 180.0 97.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 55.0 785.0 69.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/u_c_lim_ab', 'Outport', [755.0 205.0 785.0 219.0], {'Port', '3'}
    'PWM/d_abc', 'Outport', [755.0 251.0 785.0 265.0], {'Port', '4'}
    'PWM/compute_output', 'MATLAB Function', [265.0 190.0 405.0 280.0], {'mfun_smcvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [2.0 3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/Goto d_abc', 'Goto', [555.0 296.0 625.0 310.0], {'GotoTag', 'd_abc', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/From d_abc', 'From', [265.0 108.0 335.0 122.0], {'GotoTag', 'd_abc', 'ShowName', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_smcvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_smcvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'CurrentVectorController/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/meas', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '2'}
    'CurrentVectorController/u_c_ab', 'Inport', [40.0 213.0 70.0 227.0], {'Port', '3'}
    'CurrentVectorController/u_c_zoh_ab', 'Inport', [40.0 268.0 70.0 282.0], {'Port', '4'}
    'CurrentVectorController/u_c_lim_ab', 'Inport', [40.0 323.0 70.0 337.0], {'Port', '5'}
    'CurrentVectorController/enable', 'Inport', [40.0 378.0 70.0 392.0], {'Port', '6'}
    'CurrentVectorController/fbk', 'Outport', [1190.0 198.0 1220.0 212.0], {'Port', '1'}
    'CurrentVectorController/ref', 'Outport', [1190.0 116.0 1220.0 130.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver', 'Subsystem', [265.0 145.0 405.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver). The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'CurrentVectorController/meas.u_dc', 'Selector', [465.0 115.0 515.0 145.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'CurrentVectorController/ReferenceGenerator', 'MATLAB Function', [590.0 40.0 730.0 130.0], {'mfun_smcvc_reference_generator', 'ctrl_par.CurrentVectorController.ReferenceGenerator.T_s', [2.0 2.0], 'ctrl_par.CurrentVectorController.ReferenceGenerator'}
    'CurrentVectorController/CurrentController', 'Subsystem', [910.0 93.0 1050.0 213.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-linkage-based current controller (CurrentController, or if discrete = 1, DiscreteCurrentController): the currents are mapped to the flux linkages by the machine model, which are controlled by the 2DOF PI controller or the direct discrete-time controller. The inputs are the current reference, the feedback signals fbk (the current fbk.i_s, and the realized voltage fbk.u_s and the angular speed fbk.w_c of the coordinates for the update), and for the update of the discrete-time controller, the limited voltage reference u_c_lim_ab of the PWM in stationary coordinates, used while the gates are enabled (the input enable nonzero). The output is the voltage reference. When the observer catches the machine (fbk.caught), the integral state is preset to the back-EMF of the caught speed. The machine model par is a struct with the fields n_p, R_s, L_d, L_q, and psi_f of SynchronousMachinePars, or n_p, R_s, and psi_s_dq_fcn (a GradNet flux map) of SaturatedSynchronousMachinePars.'}
    'CurrentVectorController/Mux ref', 'Mux', [1128.0 78.0 1133.0 168.0], {'Inputs', '[2 2 2]', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.u_c_lim_ab', 'From', [815.0 161.0 885.0 175.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.enable', 'From', [815.0 191.0 885.0 205.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_c_lim_ab', 'Goto', [110.0 323.0 180.0 337.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/Goto enable', 'Goto', [110.0 378.0 180.0 392.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 103.0 70.0 117.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 158.0 70.0 172.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/out', 'Outport', [705.0 123.0 735.0 137.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_smcvc_flux_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver.T_s', [2.0 23.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver'}
    'CurrentVectorController/SpeedFluxObserver/Goto init', 'Goto', [360.0 63.0 430.0 77.0], {'GotoTag', 'init', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '23'}
    'CurrentVectorController/SpeedFluxObserver/From init', 'From', [360.0 228.0 430.0 242.0], {'GotoTag', 'init', 'ShowName', 'off'}
    'CurrentVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 285.0 410.0 315.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[15]', 'InputPortWidth', '23'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [505.0 175.0 645.0 265.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given. The input init = [flag w_M] initializes the speed estimate to w_M at the flying start after the release of the gates (SpeedFluxObserver.catch).'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/init', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 55.0 520.0 69.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 101.0 520.0 115.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/mfun_smcvc_speed_observer', 'MATLAB Function', [305.0 40.0 445.0 130.0], {'mfun_smcvc_speed_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [133.0 40.0 168.0 70.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay init', 'UnitDelay', [223.0 70.0 258.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/CurrentController/i_s_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/fbk', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentController/u_c_lim_ab', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentController/enable', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentController/u_s', 'Outport', [505.0 93.0 535.0 107.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/mfun_smcvc_current_controller', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_smcvc_current_controller', 'ctrl_par.CurrentVectorController.CurrentController.T_s', [2.0], 'ctrl_par.CurrentVectorController.CurrentController'}
    'CurrentVectorController/CurrentController/Delay u_c_lim_ab', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    'CurrentVectorController/CurrentController/Delay enable', 'UnitDelay', [223.0 130.0 258.0 160.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, -45.0
    '', 'torque_reference', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'torque_reference', 'Outport', 1.0, 90.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'CurrentVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 4.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From standby.enable', 'Outport', 1.0, 'standby', 'Inport', 1.0, 0.0
    '', 'From CurrentVectorController.enable', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 6.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From d_abc', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 0.0
    'PWM', 'compute_output', 'Inport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 90.0
    'PWM', 'Goto d_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 45.0
    'PWM', 'u_c_lim_ab', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_smcvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'CurrentController', 'Inport', 1.0, 'ReferenceGenerator', 'Outport', 2.0, 0.0
    'CurrentVectorController', 'Mux ref', 'Inport', 3.0, 'CurrentController', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'tau_M_ref', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 3.0, 90.0
    'CurrentVectorController', 'meas.u_dc', 'Outport', 1.0, 'ReferenceGenerator', 'Inport', 2.0, 45.0
    'CurrentVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab', 'Outport', 1.0, 'CurrentController', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'From CurrentController.enable', 'Outport', 1.0, 'CurrentController', 'Inport', 4.0, 0.0
    'CurrentVectorController', 'Goto u_c_lim_ab', 'Inport', 1.0, 'u_c_lim_ab', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'Goto init', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'meas', 'Outport', 1.0, 'FluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_smcvc_speed_observer', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_L', 'Inport', 1.0, 'mfun_smcvc_speed_observer', 'Outport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 3.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init', 'Outport', 1.0, 'mfun_smcvc_speed_observer', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'u_s', 'Inport', 1.0, 'mfun_smcvc_current_controller', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'i_s_ref', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay enable', 'Outport', 1.0, 'mfun_smcvc_current_controller', 'Inport', 4.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From standby.enable/1', 'standby/1', []
    '', 'standby/1', 'torque_reference/1', []
    '', 'standby/1', 'Goto standby/1', {'x', 520.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1405.0}
    '', 'tau_M_ref/1', 'torque_reference/2', {'x', 650.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'theta_M/1', 'get_measurement/3', {'x', 230.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 665.0}
    '', 'get_measurement/1', 'CurrentVectorController/2', []
    '', 'torque_reference/1', 'CurrentVectorController/1', {'x', 940.0}
    '', 'PWM/1', 'CurrentVectorController/3', {'x', 895.0}
    '', 'PWM/2', 'CurrentVectorController/4', {'x', 910.0}
    '', 'PWM/3', 'CurrentVectorController/5', {'x', 925.0}
    '', 'From CurrentVectorController.enable/1', 'CurrentVectorController/6', []
    '', 'PWM/4', 'd_abc/1', []
    '', 'CurrentVectorController/1', 'Goto fbk/1', {'x', 1230.0}
    '', 'CurrentVectorController/1', 'modulate/1', []
    '', 'CurrentVectorController/2', 'Goto ref/1', []
    '', 'CurrentVectorController/2', 'ref.u_s/1', {'x', 1245.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1390.0}
    '', 'modulate/1', 'PWM/3', {'x', 1620.0, 'y', 570.0, 'x', 680.0}
    '', 'modulate/2', 'PWM/4', {'x', 1605.0, 'y', 555.0, 'x', 695.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1375.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/2', 'd_abc/1', []
    'PWM', 'compute_output/2', 'Goto d_abc/1', {'x', 430.0}
    'PWM', 'From d_abc/1', 'get_realized_voltages/3', []
    'PWM', 'compute_output/1', 'u_c_lim_ab/1', []
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_smcvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_smcvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_smcvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_smcvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_smcvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'CurrentVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'CurrentVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'CurrentVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'CurrentVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'ReferenceGenerator/3', {'x', 555.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentController/2', {'x', 785.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'fbk/1', {'x', 430.0, 'y', 255.0, 'x', 1155.0}
    'CurrentVectorController', 'tau_M_ref/1', 'ReferenceGenerator/1', []
    'CurrentVectorController', 'meas.u_dc/1', 'ReferenceGenerator/2', {'x', 540.0}
    'CurrentVectorController', 'ReferenceGenerator/2', 'CurrentController/1', []
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab/1', 'CurrentController/3', []
    'CurrentVectorController', 'From CurrentController.enable/1', 'CurrentController/4', []
    'CurrentVectorController', 'ReferenceGenerator/1', 'Mux ref/1', {'x', 755.0, 'y', 40.0, 'x', 1090.0}
    'CurrentVectorController', 'ReferenceGenerator/2', 'Mux ref/2', {'x', 770.0, 'y', 55.0, 'x', 1075.0}
    'CurrentVectorController', 'CurrentController/1', 'Mux ref/3', []
    'CurrentVectorController', 'Mux ref/1', 'ref/1', []
    'CurrentVectorController', 'u_c_lim_ab/1', 'Goto u_c_lim_ab/1', []
    'CurrentVectorController', 'enable/1', 'Goto enable/1', []
    'CurrentVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 670.0, 'y', 355.0, 'x', 125.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'out/1', []
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.eps/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/2', 'fbk.tau_M/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'Goto init/1', []
    'CurrentVectorController/SpeedFluxObserver', 'From init/1', 'SpeedObserver/2', {'x', 455.0}
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/3', {'x', 470.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_smcvc_speed_observer/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'init/1', 'Delay init/1', {'x', 190.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay init/1', 'mfun_smcvc_speed_observer/2', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_smcvc_speed_observer/3', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_smcvc_speed_observer/1', 'w_M/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_smcvc_speed_observer/2', 'tau_L/1', []
    'CurrentVectorController/CurrentController', 'i_s_ref/1', 'mfun_smcvc_current_controller/1', []
    'CurrentVectorController/CurrentController', 'fbk/1', 'mfun_smcvc_current_controller/2', {'x', 285.0}
    'CurrentVectorController/CurrentController', 'u_c_lim_ab/1', 'Delay u_c_lim_ab/1', {'x', 95.0}
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab/1', 'mfun_smcvc_current_controller/3', []
    'CurrentVectorController/CurrentController', 'enable/1', 'Delay enable/1', {'x', 190.0}
    'CurrentVectorController/CurrentController', 'Delay enable/1', 'mfun_smcvc_current_controller/4', []
    'CurrentVectorController/CurrentController', 'mfun_smcvc_current_controller/1', 'u_s/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'i_d_ref', 'i_d', 'i_q_ref', 'i_q'};
c.outputs = { ...
    'Speed (w_M)', {'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s)', {'psi_s_ref', 'psi_s'}
    'Current (i_d_ref, i_d, i_q_ref, i_q)', {'i_d_ref', 'i_d', 'i_q_ref', 'i_q'}
    };
blocks{11} = c;

% Current-vector control (torque)
c = struct();
c.name = 'Current-vector control (torque)';
c.sfunction = [];
c.mask_type = 'Current-vector control (torque) (motulator)';
c.description = 'Torque control of an induction machine drive with current-vector control (VectorControlSystem with CurrentVectorController, without the speed controller). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'cvc_torque_params';
c.params_args = {'vector_ctrl', 'pwm'};
c.inputs = {'enable', 'tau_M_ref', 'i_s_abc', 'u_dc', 'w_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '1'}
    'tau_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'w_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [1065.0 398.0 1095.0 412.0], {'Port', '1'}
    'signals', 'Outport', [1705.0 448.0 1735.0 462.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [355.0 150.0 495.0 240.0], {'mfun_cvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [1280.0 143.0 1350.0 157.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [1280.0 308.0 1350.0 322.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [555.0 38.0 625.0 52.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From standby', 'From', [555.0 318.0 625.0 332.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [1280.0 363.0 1350.0 377.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [1280.0 418.0 1350.0 432.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [1280.0 473.0 1350.0 487.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [355.0 60.0 495.0 120.0], {'mfun_cvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'torque_reference', 'MATLAB Function', [730.0 75.0 870.0 135.0], {'mfun_cvc_torque_reference', 'ctrl_par.torque_reference.T_s', [1.0], 'ctrl_par.torque_reference'}
    'PWM', 'Subsystem', [730.0 265.0 870.0 425.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'CurrentVectorController', 'Subsystem', [1065.0 135.0 1205.0 375.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current-vector controller (CurrentVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The inputs u_c_lim_ab (the limited voltage reference of the PWM) and enable (the gate enable) are used by the direct discrete-time current controller. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'ref.u_s', 'Selector', [1280.0 255.0 1330.0 285.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5]', 'InputPortWidth', '5'}
    'modulate', 'MATLAB Function', [1440.0 180.0 1580.0 270.0], {'mfun_cvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1440.0 395.0 1580.0 515.0], {'mfun_cvc_torque_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [1.0 2.0 2.0 4.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1658.0 395.0 1663.0 515.0], {'Inputs', '[1 2 2 4]', 'ShowName', 'off'}
    'From standby.enable', 'From', [260.0 83.0 330.0 97.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'From CurrentVectorController.enable', 'From', [970.0 348.0 1040.0 362.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'Goto enable', 'Goto', [110.0 83.0 180.0 97.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 55.0 785.0 69.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/u_c_lim_ab', 'Outport', [755.0 205.0 785.0 219.0], {'Port', '3'}
    'PWM/d_abc', 'Outport', [755.0 251.0 785.0 265.0], {'Port', '4'}
    'PWM/compute_output', 'MATLAB Function', [265.0 190.0 405.0 280.0], {'mfun_cvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [2.0 3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/Goto d_abc', 'Goto', [555.0 296.0 625.0 310.0], {'GotoTag', 'd_abc', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/From d_abc', 'From', [265.0 108.0 335.0 122.0], {'GotoTag', 'd_abc', 'ShowName', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_cvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_cvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'CurrentVectorController/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/meas', 'Inport', [40.0 233.0 70.0 247.0], {'Port', '2'}
    'CurrentVectorController/u_c_ab', 'Inport', [40.0 288.0 70.0 302.0], {'Port', '3'}
    'CurrentVectorController/u_c_zoh_ab', 'Inport', [40.0 343.0 70.0 357.0], {'Port', '4'}
    'CurrentVectorController/u_c_lim_ab', 'Inport', [40.0 398.0 70.0 412.0], {'Port', '5'}
    'CurrentVectorController/enable', 'Inport', [40.0 453.0 70.0 467.0], {'Port', '6'}
    'CurrentVectorController/fbk', 'Outport', [1260.0 273.0 1290.0 287.0], {'Port', '1'}
    'CurrentVectorController/ref', 'Outport', [1260.0 138.0 1290.0 152.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver', 'Subsystem', [265.0 220.0 405.0 340.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver) with the default observer gain k_o. The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/From u_s', 'From', [450.0 78.0 520.0 92.0], {'GotoTag', 'u_s', 'ShowName', 'off'}
    'CurrentVectorController/meas.u_dc', 'Selector', [450.0 145.0 500.0 175.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'CurrentVectorController/CurrentReferenceGenerator', 'Subsystem', [595.0 40.0 735.0 160.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current reference generator with field weakening (CurrentReferenceGenerator). The inputs are the torque reference, the unlimited voltage reference ref.u_s and the DC-bus voltage meas.u_dc for the field weakening, and the feedback signals fbk (the estimates fbk.psi_s and fbk.i_s give the rotor flux psi_s - L_sgm*i_s of the inverse-Gamma model, with the inverse-Gamma parameters at the operating point, inv_gamma_pars). The outputs are the limited torque reference and the current reference in the coordinates of the feedback signals. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/CurrentController', 'Subsystem', [915.0 115.0 1055.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Current controller (CurrentController, or if discrete = 1, DiscreteCurrentController): the currents are mapped at the rotor flux estimate to the stator flux linkages relative to that at zero current, which are controlled by the 2DOF PI controller or the direct discrete-time controller. The inputs are the current reference, the feedback signals fbk (the estimates fbk.psi_s and fbk.psi_r, and the realized voltage fbk.u_s and the angular speed fbk.w_c of the coordinates for the update), and for the update of the discrete-time controller, the limited voltage reference u_c_lim_ab of the PWM in stationary coordinates, used while the gates are enabled (the input enable nonzero). The output is the voltage reference. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'CurrentVectorController/Mux ref', 'Mux', [1148.0 100.0 1153.0 190.0], {'Inputs', '[1 2 2]', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_s', 'Goto', [1145.0 233.0 1215.0 247.0], {'GotoTag', 'u_s', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/From CurrentController.u_c_lim_ab', 'From', [820.0 183.0 890.0 197.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off'}
    'CurrentVectorController/From CurrentController.enable', 'From', [820.0 213.0 890.0 227.0], {'GotoTag', 'enable', 'ShowName', 'off'}
    'CurrentVectorController/Goto u_c_lim_ab', 'Goto', [110.0 398.0 180.0 412.0], {'GotoTag', 'u_c_lim_ab', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/Goto enable', 'Goto', [110.0 453.0 180.0 467.0], {'GotoTag', 'enable', 'ShowName', 'off', 'TagVisibility', 'local'}
    'CurrentVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'CurrentVectorController/SpeedFluxObserver/out', 'Outport', [670.0 93.0 700.0 107.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_cvc_flux_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver.T_s', [22.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.FluxObserver'}
    'CurrentVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[20]', 'InputPortWidth', '22'}
    'CurrentVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 245.0 410.0 275.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '22'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [470.0 175.0 610.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given.'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 48.0 520.0 62.0], {'Port', '1'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 83.0 520.0 97.0], {'Port', '2'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/mfun_cvc_speed_observer', 'MATLAB Function', [290.0 40.0 430.0 100.0], {'mfun_cvc_speed_observer', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [113.0 40.0 148.0 70.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [213.0 70.0 248.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'CurrentVectorController/CurrentReferenceGenerator/tau_M_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentReferenceGenerator/u_s', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentReferenceGenerator/u_dc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentReferenceGenerator/fbk', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentReferenceGenerator/tau_M', 'Outport', [505.0 63.0 535.0 77.0], {'Port', '1'}
    'CurrentVectorController/CurrentReferenceGenerator/i_s', 'Outport', [505.0 123.0 535.0 137.0], {'Port', '2'}
    'CurrentVectorController/CurrentReferenceGenerator/mfun_cvc_current_reference_generator', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_cvc_current_reference_generator', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s', [1.0 2.0], 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator'}
    'CurrentVectorController/CurrentReferenceGenerator/Delay u_s', 'UnitDelay', [133.0 70.0 168.0 100.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s'}
    'CurrentVectorController/CurrentReferenceGenerator/Delay u_dc', 'UnitDelay', [223.0 100.0 258.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentReferenceGenerator.T_s'}
    'CurrentVectorController/CurrentController/i_s_ref', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/fbk', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'CurrentVectorController/CurrentController/u_c_lim_ab', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'CurrentVectorController/CurrentController/enable', 'Inport', [40.0 153.0 70.0 167.0], {'Port', '4'}
    'CurrentVectorController/CurrentController/u_s', 'Outport', [505.0 93.0 535.0 107.0], {'Port', '1'}
    'CurrentVectorController/CurrentController/mfun_cvc_current_controller', 'MATLAB Function', [320.0 40.0 460.0 160.0], {'mfun_cvc_current_controller', 'ctrl_par.CurrentVectorController.CurrentController.T_s', [2.0], 'ctrl_par.CurrentVectorController.CurrentController'}
    'CurrentVectorController/CurrentController/Delay u_c_lim_ab', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    'CurrentVectorController/CurrentController/Delay enable', 'UnitDelay', [223.0 130.0 258.0 160.0], {'SampleTime', 'ctrl_par.CurrentVectorController.CurrentController.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, -45.0
    '', 'torque_reference', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'torque_reference', 'Outport', 1.0, 90.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'CurrentVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 4.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'CurrentVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    '', 'From standby.enable', 'Outport', 1.0, 'standby', 'Inport', 1.0, 0.0
    '', 'From CurrentVectorController.enable', 'Outport', 1.0, 'CurrentVectorController', 'Inport', 6.0, 0.0
    '', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From d_abc', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 0.0
    'PWM', 'compute_output', 'Inport', 1.0, 'get_realized_voltages', 'Inport', 3.0, 90.0
    'PWM', 'Goto d_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 45.0
    'PWM', 'u_c_lim_ab', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_cvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'CurrentController', 'Inport', 1.0, 'CurrentReferenceGenerator', 'Outport', 2.0, 0.0
    'CurrentVectorController', 'Mux ref', 'Inport', 3.0, 'CurrentController', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'tau_M_ref', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 4.0, 135.0
    'CurrentVectorController', 'From u_s', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 2.0, 0.0
    'CurrentVectorController', 'meas.u_dc', 'Outport', 1.0, 'CurrentReferenceGenerator', 'Inport', 3.0, 45.0
    'CurrentVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab', 'Outport', 1.0, 'CurrentController', 'Inport', 3.0, 0.0
    'CurrentVectorController', 'From CurrentController.enable', 'Outport', 1.0, 'CurrentController', 'Inport', 4.0, 0.0
    'CurrentVectorController', 'Goto u_c_lim_ab', 'Inport', 1.0, 'u_c_lim_ab', 'Outport', 1.0, 0.0
    'CurrentVectorController', 'Goto enable', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab', 'Outport', 1.0, 'FluxObserver', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_cvc_speed_observer', 'Outport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_cvc_speed_observer', 'Inport', 1.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_cvc_speed_observer', 'Inport', 2.0, 0.0
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M', 'Inport', 1.0, 'mfun_cvc_current_reference_generator', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'i_s', 'Inport', 1.0, 'mfun_cvc_current_reference_generator', 'Outport', 2.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M_ref', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_s', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 2.0, 0.0
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_dc', 'Outport', 1.0, 'mfun_cvc_current_reference_generator', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'u_s', 'Inport', 1.0, 'mfun_cvc_current_controller', 'Outport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'i_s_ref', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 1.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 3.0, 0.0
    'CurrentVectorController/CurrentController', 'Delay enable', 'Outport', 1.0, 'mfun_cvc_current_controller', 'Inport', 4.0, 0.0
    };
c.netlist.lines = { ...
    '', 'From standby.enable/1', 'standby/1', []
    '', 'standby/1', 'torque_reference/1', []
    '', 'standby/1', 'Goto standby/1', {'x', 520.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1405.0}
    '', 'tau_M_ref/1', 'torque_reference/2', {'x', 650.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 200.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 215.0}
    '', 'w_M/1', 'get_measurement/3', {'x', 230.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 665.0}
    '', 'get_measurement/1', 'CurrentVectorController/2', []
    '', 'torque_reference/1', 'CurrentVectorController/1', {'x', 940.0}
    '', 'PWM/1', 'CurrentVectorController/3', {'x', 895.0}
    '', 'PWM/2', 'CurrentVectorController/4', {'x', 910.0}
    '', 'PWM/3', 'CurrentVectorController/5', {'x', 925.0}
    '', 'From CurrentVectorController.enable/1', 'CurrentVectorController/6', []
    '', 'PWM/4', 'd_abc/1', []
    '', 'CurrentVectorController/1', 'Goto fbk/1', {'x', 1230.0}
    '', 'CurrentVectorController/1', 'modulate/1', []
    '', 'CurrentVectorController/2', 'Goto ref/1', []
    '', 'CurrentVectorController/2', 'ref.u_s/1', {'x', 1245.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1390.0}
    '', 'modulate/1', 'PWM/3', {'x', 1620.0, 'y', 570.0, 'x', 680.0}
    '', 'modulate/2', 'PWM/4', {'x', 1605.0, 'y', 555.0, 'x', 695.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1375.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    '', 'enable/1', 'Goto enable/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 230.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 215.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 200.0}
    'PWM', 'compute_output/2', 'd_abc/1', []
    'PWM', 'compute_output/2', 'Goto d_abc/1', {'x', 430.0}
    'PWM', 'From d_abc/1', 'get_realized_voltages/3', []
    'PWM', 'compute_output/1', 'u_c_lim_ab/1', []
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_cvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_cvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_cvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_cvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_cvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'CurrentVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'CurrentVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'CurrentVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'CurrentVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentReferenceGenerator/4', {'x', 560.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'CurrentController/2', {'x', 790.0}
    'CurrentVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'CurrentVectorController', 'tau_M_ref/1', 'CurrentReferenceGenerator/1', []
    'CurrentVectorController', 'From u_s/1', 'CurrentReferenceGenerator/2', []
    'CurrentVectorController', 'meas.u_dc/1', 'CurrentReferenceGenerator/3', {'x', 545.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/2', 'CurrentController/1', []
    'CurrentVectorController', 'From CurrentController.u_c_lim_ab/1', 'CurrentController/3', []
    'CurrentVectorController', 'From CurrentController.enable/1', 'CurrentController/4', []
    'CurrentVectorController', 'CurrentReferenceGenerator/1', 'Mux ref/1', {'x', 760.0, 'y', 60.0, 'x', 1110.0}
    'CurrentVectorController', 'CurrentReferenceGenerator/2', 'Mux ref/2', {'x', 775.0, 'y', 75.0, 'x', 1095.0}
    'CurrentVectorController', 'CurrentController/1', 'Mux ref/3', []
    'CurrentVectorController', 'CurrentController/1', 'Goto u_s/1', {'x', 1080.0}
    'CurrentVectorController', 'Mux ref/1', 'ref/1', []
    'CurrentVectorController', 'u_c_lim_ab/1', 'Goto u_c_lim_ab/1', []
    'CurrentVectorController', 'enable/1', 'Goto enable/1', []
    'CurrentVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', {'x', 95.0}
    'CurrentVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', []
    'CurrentVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'CurrentVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 635.0, 'y', 315.0, 'x', 125.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'out/1', []
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.eps/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 325.0}
    'CurrentVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'CurrentVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/2', {'x', 435.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_cvc_speed_observer/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 175.0}
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_cvc_speed_observer/2', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_cvc_speed_observer/1', 'w_M/1', []
    'CurrentVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_cvc_speed_observer/2', 'tau_L/1', {'x', 455.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'tau_M_ref/1', 'mfun_cvc_current_reference_generator/1', []
    'CurrentVectorController/CurrentReferenceGenerator', 'u_s/1', 'Delay u_s/1', {'x', 95.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_s/1', 'mfun_cvc_current_reference_generator/2', []
    'CurrentVectorController/CurrentReferenceGenerator', 'u_dc/1', 'Delay u_dc/1', {'x', 190.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'Delay u_dc/1', 'mfun_cvc_current_reference_generator/3', []
    'CurrentVectorController/CurrentReferenceGenerator', 'fbk/1', 'mfun_cvc_current_reference_generator/4', {'x', 285.0}
    'CurrentVectorController/CurrentReferenceGenerator', 'mfun_cvc_current_reference_generator/1', 'tau_M/1', []
    'CurrentVectorController/CurrentReferenceGenerator', 'mfun_cvc_current_reference_generator/2', 'i_s/1', []
    'CurrentVectorController/CurrentController', 'i_s_ref/1', 'mfun_cvc_current_controller/1', []
    'CurrentVectorController/CurrentController', 'fbk/1', 'mfun_cvc_current_controller/2', {'x', 285.0}
    'CurrentVectorController/CurrentController', 'u_c_lim_ab/1', 'Delay u_c_lim_ab/1', {'x', 95.0}
    'CurrentVectorController/CurrentController', 'Delay u_c_lim_ab/1', 'mfun_cvc_current_controller/3', []
    'CurrentVectorController/CurrentController', 'enable/1', 'Delay enable/1', {'x', 190.0}
    'CurrentVectorController/CurrentController', 'Delay enable/1', 'mfun_cvc_current_controller/4', []
    'CurrentVectorController/CurrentController', 'mfun_cvc_current_controller/1', 'u_s/1', []
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M', 'tau_M_ref', 'tau_M', 'psi_s', 'psi_r', 'i_sd_ref', 'i_sd', 'i_sq_ref', 'i_sq'};
c.outputs = { ...
    'Speed (w_M)', {'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s, psi_r)', {'psi_s', 'psi_r'}
    'Current (i_sd_ref, i_sd, i_sq_ref, i_sq)', {'i_sd_ref', 'i_sd', 'i_sq_ref', 'i_sq'}
    };
blocks{12} = c;

% Flux-vector control (IM, torque)
c = struct();
c.name = 'Flux-vector control (IM, torque)';
c.sfunction = [];
c.mask_type = 'Flux-vector control (IM, torque) (motulator)';
c.description = 'Torque control of an induction machine drive with flux-vector control (VectorControlSystem with FluxVectorController, without the speed controller). Each class of motulator is a block with a mask of its arguments, nested as in motulator: the arguments of VectorControlSystem are structs of the arguments of its parts, from which the blocks inside get their parameters. The input enable is the gate enable (ControlSystem.set_enable): while it is zero, the gates are blocked, and the control system runs in standby, as in motulator.';
c.params = 'imfvc_torque_params';
c.params_args = {'vector_ctrl', 'pwm'};
c.inputs = {'enable', 'tau_M_ref', 'i_s_abc', 'u_dc', 'w_M'};
c.netlist.blocks = { ...
    'enable', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '1'}
    'tau_M_ref', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '2'}
    'i_s_abc', 'Inport', [40.0 173.0 70.0 187.0], {'Port', '3'}
    'u_dc', 'Inport', [40.0 228.0 70.0 242.0], {'Port', '4'}
    'w_M', 'Inport', [40.0 283.0 70.0 297.0], {'Port', '5'}
    'd_abc', 'Outport', [765.0 391.0 795.0 405.0], {'Port', '1'}
    'signals', 'Outport', [1405.0 428.0 1435.0 442.0], {'Port', '2'}
    'get_measurement', 'MATLAB Function', [160.0 150.0 300.0 240.0], {'mfun_imfvc_get_measurement', 'ctrl_par.get_measurement.T_s', [4.0], 'ctrl_par.get_measurement'}
    'Goto fbk', 'Goto', [980.0 123.0 1050.0 137.0], {'GotoTag', 'fbk', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto ref', 'Goto', [980.0 288.0 1050.0 302.0], {'GotoTag', 'ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'Goto standby', 'Goto', [360.0 38.0 430.0 52.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'From standby', 'From', [360.0 318.0 430.0 332.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From standby 2', 'From', [980.0 343.0 1050.0 357.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'From fbk 2', 'From', [980.0 398.0 1050.0 412.0], {'GotoTag', 'fbk', 'ShowName', 'off'}
    'From ref 2', 'From', [980.0 453.0 1050.0 467.0], {'GotoTag', 'ref', 'ShowName', 'off'}
    'standby', 'MATLAB Function', [160.0 60.0 300.0 120.0], {'mfun_imfvc_standby', 'ctrl_par.standby.T_s', [1.0], 'ctrl_par.standby'}
    'torque_reference', 'MATLAB Function', [535.0 75.0 675.0 135.0], {'mfun_imfvc_torque_reference', 'ctrl_par.torque_reference.T_s', [1.0], 'ctrl_par.torque_reference'}
    'PWM', 'Subsystem', [535.0 265.0 675.0 425.0], {'ContentPreviewEnabled', 'off', 'Description', 'Space-vector PWM with the minimum-phase-error (MPE) or the minimum-magnitude-error (MME) overmodulation (PWM), with the duty-ratio error model d_err = InverterNonlinearity(t_d, u_th, sign) and its compensation, the minimum pulses, and the single update. The blocks inside are its methods compute_output and get_realized_voltages. In standby of the control system (the input standby nonzero), the realized voltage is unknown (NaN), so the observers run on their open-circuit model, as in get_feedback of the control system.'}
    'FluxVectorController', 'Subsystem', [765.0 135.0 905.0 295.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux-vector controller (FluxVectorController). Its parts are structs of their arguments ([] = None, i.e., the default), passed to the blocks inside it. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'ref.u_s', 'Selector', [980.0 235.0 1030.0 265.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4]', 'InputPortWidth', '4'}
    'modulate', 'MATLAB Function', [1140.0 160.0 1280.0 250.0], {'mfun_imfvc_modulate', 'ctrl_par.modulate.T_s', [2.0 1.0], 'ctrl_par.modulate'}
    'Monitored signals', 'MATLAB Function', [1140.0 375.0 1280.0 495.0], {'mfun_imfvc_torque_monitored_signals', 'ctrl_par.Monitored_signals.T_s', [1.0 2.0 3.0 2.0], 'ctrl_par.Monitored_signals'}
    'Mux signals', 'Mux', [1358.0 375.0 1363.0 495.0], {'Inputs', '[1 2 3 2]', 'ShowName', 'off'}
    'PWM/meas', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '1'}
    'PWM/standby', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '2'}
    'PWM/u_c_ref_ab', 'Inport', [40.0 188.0 70.0 202.0], {'Port', '3'}
    'PWM/w', 'Inport', [40.0 243.0 70.0 257.0], {'Port', '4'}
    'PWM/u_c_ab', 'Outport', [755.0 56.0 785.0 70.0], {'Port', '1'}
    'PWM/u_c_zoh_ab', 'Outport', [755.0 113.0 785.0 127.0], {'Port', '2'}
    'PWM/d_abc', 'Outport', [755.0 153.0 785.0 167.0], {'Port', '3'}
    'PWM/compute_output', 'MATLAB Function', [265.0 115.0 405.0 205.0], {'mfun_imfvc_pwm', 'ctrl_par.PWM.compute_output.T_s', [3.0], 'ctrl_par.PWM.compute_output'}
    'PWM/get_realized_voltages', 'Subsystem', [555.0 40.0 695.0 130.0], {'ContentPreviewEnabled', 'off'}
    'PWM/From get_realized_voltages.standby', 'From', [460.0 48.0 530.0 62.0], {'GotoTag', 'standby', 'ShowName', 'off'}
    'PWM/Goto standby', 'Goto', [110.0 133.0 180.0 147.0], {'GotoTag', 'standby', 'ShowName', 'off', 'TagVisibility', 'local'}
    'PWM/get_realized_voltages/standby', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'PWM/get_realized_voltages/meas', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'PWM/get_realized_voltages/d_abc', 'Inport', [40.0 118.0 70.0 132.0], {'Port', '3'}
    'PWM/get_realized_voltages/u_c_ab', 'Outport', [410.0 55.0 440.0 69.0], {'Port', '1'}
    'PWM/get_realized_voltages/u_c_zoh_ab', 'Outport', [410.0 101.0 440.0 115.0], {'Port', '2'}
    'PWM/get_realized_voltages/mfun_imfvc_pwm_realized_voltage', 'MATLAB Function', [225.0 40.0 365.0 130.0], {'mfun_imfvc_pwm_realized_voltage', 'ctrl_par.PWM.get_realized_voltages.T_s', [2.0 2.0], 'ctrl_par.PWM.get_realized_voltages'}
    'PWM/get_realized_voltages/Delay d_abc', 'UnitDelay', [133.0 100.0 168.0 130.0], {'SampleTime', 'ctrl_par.PWM.get_realized_voltages.T_s'}
    'FluxVectorController/tau_M_ref', 'Inport', [40.0 53.0 70.0 67.0], {'Port', '1'}
    'FluxVectorController/meas', 'Inport', [40.0 123.0 70.0 137.0], {'Port', '2'}
    'FluxVectorController/u_c_ab', 'Inport', [40.0 178.0 70.0 192.0], {'Port', '3'}
    'FluxVectorController/u_c_zoh_ab', 'Inport', [40.0 233.0 70.0 247.0], {'Port', '4'}
    'FluxVectorController/fbk', 'Outport', [1115.0 163.0 1145.0 177.0], {'Port', '1'}
    'FluxVectorController/ref', 'Outport', [1115.0 88.0 1145.0 102.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver', 'Subsystem', [265.0 110.0 405.0 230.0], {'ContentPreviewEnabled', 'off', 'Description', 'Flux observer with speed estimation (SpeedFluxObserver) with the default observer gain k_o. The mask initialization resolves the defaults and computes the gains of the SpeedObserver and the FluxObserver inside it, as SpeedFluxObserver. The machine model par is a struct with the fields n_p, R_s, R_r, L_ell, and L_s of the constant Gamma-model parameters (InductionMachinePars, see gamma_pars).'}
    'FluxVectorController/meas.u_dc', 'Selector', [450.0 50.0 500.0 80.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3]', 'InputPortWidth', '4'}
    'FluxVectorController/FluxReferenceGenerator', 'MATLAB Function', [650.0 50.0 790.0 140.0], {'mfun_imfvc_flux_reference_generator', '', [2.0], 'ctrl_par.FluxVectorController.FluxReferenceGenerator'}
    'FluxVectorController/FluxTorqueController', 'MATLAB Function', [865.0 80.0 1005.0 140.0], {'mfun_imfvc_flux_torque_controller', 'ctrl_par.FluxVectorController.FluxTorqueController.T_s', [2.0], 'ctrl_par.FluxVectorController.FluxTorqueController'}
    'FluxVectorController/Mux ref', 'Mux', [1068.0 65.0 1073.0 125.0], {'Inputs', '[2 2]', 'ShowName', 'off'}
    'FluxVectorController/From FluxReferenceGenerator.tau_M_ref', 'From', [555.0 88.0 625.0 102.0], {'GotoTag', 'tau_M_ref', 'ShowName', 'off'}
    'FluxVectorController/Goto tau_M_ref', 'Goto', [110.0 53.0 180.0 67.0], {'GotoTag', 'tau_M_ref', 'ShowName', 'off', 'TagVisibility', 'local'}
    'FluxVectorController/SpeedFluxObserver/meas', 'Inport', [40.0 43.0 70.0 57.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/u_s_ab', 'Inport', [40.0 78.0 70.0 92.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/u_s_zoh_ab', 'Inport', [40.0 133.0 70.0 147.0], {'Port', '3'}
    'FluxVectorController/SpeedFluxObserver/out', 'Outport', [670.0 93.0 700.0 107.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/FluxObserver', 'MATLAB Function', [160.0 40.0 300.0 160.0], {'mfun_imfvc_flux_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver.T_s', [22.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.FluxObserver'}
    'FluxVectorController/SpeedFluxObserver/fbk.eps', 'Selector', [360.0 175.0 410.0 205.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[20]', 'InputPortWidth', '22'}
    'FluxVectorController/SpeedFluxObserver/fbk.tau_M', 'Selector', [360.0 245.0 410.0 275.0], {'NumberOfDimensions', '1', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[11]', 'InputPortWidth', '22'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Subsystem', [470.0 175.0 610.0 235.0], {'ContentPreviewEnabled', 'off', 'Description', 'Speed observer (SpeedObserver), driven by the speed error signal eps and the torque estimate tau_M, starting from the speed estimate w_M. The mechanical system model is used if J is given.'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/eps', 'Inport', [40.0 48.0 70.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_M', 'Inport', [40.0 83.0 70.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/w_M', 'Outport', [490.0 48.0 520.0 62.0], {'Port', '1'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/tau_L', 'Outport', [490.0 83.0 520.0 97.0], {'Port', '2'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/mfun_imfvc_speed_observer', 'MATLAB Function', [290.0 40.0 430.0 100.0], {'mfun_imfvc_speed_observer', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s', [1.0 1.0], 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay eps', 'UnitDelay', [113.0 40.0 148.0 70.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver/Delay tau_M', 'UnitDelay', [213.0 70.0 248.0 100.0], {'SampleTime', 'ctrl_par.FluxVectorController.SpeedFluxObserver.SpeedObserver.T_s'}
    };
c.netlist.aligns = { ...
    '', 'standby', 'Inport', 1.0, 'enable', 'Outport', 1.0, 0.0
    '', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, -45.0
    '', 'torque_reference', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    '', 'get_measurement', 'Outport', 1.0, 'torque_reference', 'Outport', 1.0, 90.0
    '', 'PWM', 'Inport', 1.0, 'get_measurement', 'Outport', 1.0, 90.0
    '', 'FluxVectorController', 'Inport', 2.0, 'get_measurement', 'Outport', 1.0, 0.0
    '', 'd_abc', 'Inport', 1.0, 'PWM', 'Outport', 3.0, 0.0
    '', 'Goto fbk', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, -45.0
    '', 'modulate', 'Inport', 1.0, 'FluxVectorController', 'Outport', 1.0, 0.0
    '', 'From standby', 'Outport', 1.0, 'PWM', 'Inport', 2.0, 0.0
    '', 'ref.u_s', 'Outport', 1.0, 'modulate', 'Inport', 2.0, 45.0
    '', 'Goto ref', 'Inport', 1.0, 'ref.u_s', 'Inport', 1.0, 45.0
    '', 'Monitored signals', 'Inport', 1.0, 'From fbk 2', 'Outport', 1.0, 0.0
    '', 'Mux signals', 'Inport', 1.0, 'Monitored signals', 'Outport', 1.0, 0.0
    '', 'signals', 'Inport', 1.0, 'Mux signals', 'Outport', 1.0, 0.0
    'PWM', 'get_realized_voltages', 'Inport', 3.0, 'compute_output', 'Outport', 1.0, -45.0
    'PWM', 'u_c_ab', 'Inport', 1.0, 'get_realized_voltages', 'Outport', 1.0, 0.0
    'PWM', 'd_abc', 'Inport', 1.0, 'compute_output', 'Outport', 1.0, 0.0
    'PWM', 'meas', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 2.0, 0.0
    'PWM', 'From get_realized_voltages.standby', 'Outport', 1.0, 'get_realized_voltages', 'Inport', 1.0, 0.0
    'PWM', 'Goto standby', 'Inport', 1.0, 'standby', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_ab', 'Inport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Outport', 1.0, 0.0
    'PWM/get_realized_voltages', 'u_c_zoh_ab', 'Inport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Outport', 2.0, 0.0
    'PWM/get_realized_voltages', 'standby', 'Outport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Inport', 1.0, 0.0
    'PWM/get_realized_voltages', 'Delay d_abc', 'Outport', 1.0, 'mfun_imfvc_pwm_realized_voltage', 'Inport', 3.0, 0.0
    'FluxVectorController', 'FluxTorqueController', 'Inport', 1.0, 'FluxReferenceGenerator', 'Outport', 1.0, 0.0
    'FluxVectorController', 'Mux ref', 'Inport', 2.0, 'FluxTorqueController', 'Outport', 1.0, 0.0
    'FluxVectorController', 'ref', 'Inport', 1.0, 'Mux ref', 'Outport', 1.0, 0.0
    'FluxVectorController', 'SpeedFluxObserver', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 3.0, 45.0
    'FluxVectorController', 'meas.u_dc', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 1.0, 0.0
    'FluxVectorController', 'fbk', 'Inport', 1.0, 'SpeedFluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController', 'meas', 'Outport', 1.0, 'SpeedFluxObserver', 'Inport', 1.0, 0.0
    'FluxVectorController', 'From FluxReferenceGenerator.tau_M_ref', 'Outport', 1.0, 'FluxReferenceGenerator', 'Inport', 2.0, 0.0
    'FluxVectorController', 'Goto tau_M_ref', 'Inport', 1.0, 'tau_M_ref', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps', 'Outport', 1.0, 'FluxObserver', 'Inport', 4.0, 45.0
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver', 'Inport', 1.0, 'fbk.eps', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'out', 'Inport', 1.0, 'FluxObserver', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab', 'Outport', 1.0, 'FluxObserver', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'w_M', 'Inport', 1.0, 'mfun_imfvc_speed_observer', 'Outport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps', 'Outport', 1.0, 'mfun_imfvc_speed_observer', 'Inport', 1.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M', 'Outport', 1.0, 'mfun_imfvc_speed_observer', 'Inport', 2.0, 0.0
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps', 'Outport', 1.0, 'Delay eps', 'Inport', 1.0, 0.0
    };
c.netlist.lines = { ...
    '', 'enable/1', 'standby/1', []
    '', 'standby/1', 'torque_reference/1', []
    '', 'standby/1', 'Goto standby/1', {'x', 325.0}
    '', 'From standby/1', 'PWM/2', []
    '', 'From standby 2/1', 'modulate/3', {'x', 1105.0}
    '', 'tau_M_ref/1', 'torque_reference/2', {'x', 455.0}
    '', 'i_s_abc/1', 'get_measurement/1', {'x', 95.0}
    '', 'u_dc/1', 'get_measurement/2', {'x', 110.0}
    '', 'w_M/1', 'get_measurement/3', {'x', 125.0}
    '', 'get_measurement/1', 'PWM/1', {'x', 470.0}
    '', 'get_measurement/1', 'FluxVectorController/2', []
    '', 'torque_reference/1', 'FluxVectorController/1', {'x', 700.0}
    '', 'PWM/1', 'FluxVectorController/3', {'x', 715.0}
    '', 'PWM/2', 'FluxVectorController/4', {'x', 730.0}
    '', 'PWM/3', 'd_abc/1', []
    '', 'FluxVectorController/1', 'Goto fbk/1', {'x', 930.0}
    '', 'FluxVectorController/1', 'modulate/1', []
    '', 'FluxVectorController/2', 'Goto ref/1', {'x', 945.0}
    '', 'FluxVectorController/2', 'ref.u_s/1', {'x', 945.0}
    '', 'ref.u_s/1', 'modulate/2', {'x', 1090.0}
    '', 'modulate/1', 'PWM/3', {'x', 1320.0, 'y', 550.0, 'x', 485.0}
    '', 'modulate/2', 'PWM/4', {'x', 1305.0, 'y', 535.0, 'x', 500.0}
    '', 'From fbk 2/1', 'Monitored signals/1', []
    '', 'From ref 2/1', 'Monitored signals/2', {'x', 1075.0}
    '', 'Monitored signals/1', 'Mux signals/1', []
    '', 'Monitored signals/2', 'Mux signals/2', []
    '', 'Monitored signals/3', 'Mux signals/3', []
    '', 'Monitored signals/4', 'Mux signals/4', []
    '', 'Mux signals/1', 'signals/1', []
    'PWM', 'From get_realized_voltages.standby/1', 'get_realized_voltages/1', []
    'PWM', 'meas/1', 'compute_output/1', {'x', 215.0}
    'PWM', 'meas/1', 'get_realized_voltages/2', []
    'PWM', 'u_c_ref_ab/1', 'compute_output/2', {'x', 200.0}
    'PWM', 'w/1', 'compute_output/3', {'x', 230.0}
    'PWM', 'compute_output/1', 'd_abc/1', []
    'PWM', 'compute_output/1', 'get_realized_voltages/3', {'x', 430.0}
    'PWM', 'get_realized_voltages/1', 'u_c_ab/1', []
    'PWM', 'get_realized_voltages/2', 'u_c_zoh_ab/1', {'x', 720.0}
    'PWM', 'standby/1', 'Goto standby/1', []
    'PWM/get_realized_voltages', 'standby/1', 'mfun_imfvc_pwm_realized_voltage/1', []
    'PWM/get_realized_voltages', 'meas/1', 'mfun_imfvc_pwm_realized_voltage/2', {'x', 190.0}
    'PWM/get_realized_voltages', 'd_abc/1', 'Delay d_abc/1', {'x', 95.0}
    'PWM/get_realized_voltages', 'Delay d_abc/1', 'mfun_imfvc_pwm_realized_voltage/3', []
    'PWM/get_realized_voltages', 'mfun_imfvc_pwm_realized_voltage/1', 'u_c_ab/1', []
    'PWM/get_realized_voltages', 'mfun_imfvc_pwm_realized_voltage/2', 'u_c_zoh_ab/1', []
    'FluxVectorController', 'meas/1', 'SpeedFluxObserver/1', []
    'FluxVectorController', 'u_c_ab/1', 'SpeedFluxObserver/2', {'x', 200.0}
    'FluxVectorController', 'u_c_zoh_ab/1', 'SpeedFluxObserver/3', {'x', 215.0}
    'FluxVectorController', 'meas/1', 'meas.u_dc/1', {'x', 230.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxReferenceGenerator/3', {'x', 525.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'FluxTorqueController/2', {'x', 815.0}
    'FluxVectorController', 'SpeedFluxObserver/1', 'fbk/1', []
    'FluxVectorController', 'From FluxReferenceGenerator.tau_M_ref/1', 'FluxReferenceGenerator/2', []
    'FluxVectorController', 'meas.u_dc/1', 'FluxReferenceGenerator/1', []
    'FluxVectorController', 'FluxReferenceGenerator/1', 'FluxTorqueController/1', []
    'FluxVectorController', 'FluxReferenceGenerator/1', 'Mux ref/1', {'x', 830.0, 'y', 40.0, 'x', 1030.0}
    'FluxVectorController', 'FluxTorqueController/1', 'Mux ref/2', []
    'FluxVectorController', 'Mux ref/1', 'ref/1', []
    'FluxVectorController', 'tau_M_ref/1', 'Goto tau_M_ref/1', []
    'FluxVectorController/SpeedFluxObserver', 'meas/1', 'FluxObserver/1', {'x', 95.0}
    'FluxVectorController/SpeedFluxObserver', 'u_s_ab/1', 'FluxObserver/2', []
    'FluxVectorController/SpeedFluxObserver', 'u_s_zoh_ab/1', 'FluxObserver/3', {'x', 110.0}
    'FluxVectorController/SpeedFluxObserver', 'SpeedObserver/1', 'FluxObserver/4', {'x', 635.0, 'y', 315.0, 'x', 125.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'out/1', []
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.eps/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'FluxObserver/1', 'fbk.tau_M/1', {'x', 325.0}
    'FluxVectorController/SpeedFluxObserver', 'fbk.eps/1', 'SpeedObserver/1', []
    'FluxVectorController/SpeedFluxObserver', 'fbk.tau_M/1', 'SpeedObserver/2', {'x', 435.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'eps/1', 'Delay eps/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay eps/1', 'mfun_imfvc_speed_observer/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'tau_M/1', 'Delay tau_M/1', {'x', 175.0}
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'Delay tau_M/1', 'mfun_imfvc_speed_observer/2', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_imfvc_speed_observer/1', 'w_M/1', []
    'FluxVectorController/SpeedFluxObserver/SpeedObserver', 'mfun_imfvc_speed_observer/2', 'tau_L/1', {'x', 455.0}
    };
c.netlist.masks = [];
c.sfunctions = [];
c.input_widths = [1.0 1.0 3.0 1.0 1.0];
c.signals = {'w_M', 'tau_M_ref', 'tau_M', 'psi_s_ref', 'psi_s', 'psi_r', 'i_sd', 'i_sq'};
c.outputs = { ...
    'Speed (w_M)', {'w_M'}
    'Torque (tau_M_ref, tau_M)', {'tau_M_ref', 'tau_M'}
    'Flux linkage (psi_s_ref, psi_s, psi_r)', {'psi_s_ref', 'psi_s', 'psi_r'}
    'Current (i_sd, i_sq)', {'i_sd', 'i_sq'}
    };
blocks{13} = c;
end
