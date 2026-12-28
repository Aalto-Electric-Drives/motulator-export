classdef FluxTorqueController < motulator.internal.Object
    %FLUXTORQUECONTROLLER Flux and torque controller of an induction machine.
    %   FLUX_TORQUE_CTRL = FLUXTORQUECONTROLLER(PAR, ...) as in motulator, with the
    %   machine model PAR.

    properties
        par                   % Gamma-model parameters (InductionMachinePars)
        alpha_tau = 2*pi*100  % Torque-control bandwidth (rad/s)
        alpha_psi = []        % Flux-control bandwidth (rad/s), [] = alpha_tau
        alpha_i = []          % Integral-action bandwidth (rad/s), [] = alpha_tau
    end

    methods
        function obj = FluxTorqueController(varargin)
            obj.set_args(varargin, {'par', 'alpha_tau', 'alpha_psi', 'alpha_i'}, ...
                {'par'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
