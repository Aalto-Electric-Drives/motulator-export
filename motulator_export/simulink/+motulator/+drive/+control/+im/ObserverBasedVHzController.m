classdef ObserverBasedVHzController < motulator.internal.Object
    %OBSERVERBASEDVHZCONTROLLER Observer-based V/Hz controller of an induction
    %   machine.
    %   VHZ_CTRL = OBSERVERBASEDVHZCONTROLLER(PAR, REFERENCE_GEN, ...) as in
    %   motulator, with the machine model PAR (InductionMachinePars or
    %   InductionMachineInvGammaPars, with constant parameters) and the reference
    %   generator REFERENCE_GEN (FluxReferenceGenerator). The observer has its default
    %   gain.

    properties
        par                   % Gamma-model parameters (InductionMachinePars)
        reference_gen         % Reference generator (FluxReferenceGenerator)
        alpha_tau = 2*pi*20   % Torque-control bandwidth (rad/s)
        alpha_psi = 2*pi*100  % Flux-control bandwidth (rad/s)
        alpha_f = 2*pi*1      % Bandwidth of the low-pass filter of the torque (rad/s)
        T_s = 250e-6          % Sampling period (s)
    end

    methods
        function obj = ObserverBasedVHzController(varargin)
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'alpha_tau', ...
                'alpha_psi', 'alpha_f', 'T_s'}, {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.InductionMachinePars', ...
                'motulator.drive.model.InductionMachineInvGammaPars'});
            obj.par = obj.par.gamma_pars();
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.im.FluxReferenceGenerator');
        end
    end
end
