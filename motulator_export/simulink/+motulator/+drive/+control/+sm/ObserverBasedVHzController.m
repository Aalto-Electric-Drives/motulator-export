classdef ObserverBasedVHzController < motulator.internal.Object
    %OBSERVERBASEDVHZCONTROLLER Observer-based V/Hz controller of a synchronous
    %   machine.
    %   VHZ_CTRL = OBSERVERBASEDVHZCONTROLLER(PAR, REFERENCE_GEN, ...) as in
    %   motulator, with the machine model PAR (SynchronousMachinePars, or
    %   SaturatedSynchronousMachinePars with a GradNet flux map) and the reference
    %   generator REFERENCE_GEN (ReferenceGenerator). The observer gain K_O is
    %   [k0 k1], k_o(w_m) = k0 + k1*abs(w_m).

    properties
        par                   % Machine model parameters
        reference_gen         % Reference generator (ReferenceGenerator)
        alpha_tau = 2*pi*20   % Torque-control bandwidth (rad/s)
        alpha_psi = 2*pi*100  % Flux-control bandwidth (rad/s)
        alpha_f = 2*pi*1      % Bandwidth of the low-pass filter of the torque (rad/s)
        alpha_o = 2*pi*200    % Angle estimation pole (rad/s)
        k_o = []              % Observer gain [k0 k1], [] = default
        T_s = 250e-6          % Sampling period (s)
    end

    methods
        function obj = ObserverBasedVHzController(varargin)
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'alpha_tau', ...
                'alpha_psi', 'alpha_f', 'alpha_o', 'k_o', 'T_s'}, ...
                {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.SynchronousMachinePars', ...
                'motulator.drive.model.SaturatedSynchronousMachinePars'});
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.sm.ReferenceGenerator');
        end
    end
end
