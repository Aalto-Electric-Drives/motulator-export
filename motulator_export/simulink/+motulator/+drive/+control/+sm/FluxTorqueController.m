classdef FluxTorqueController < motulator.internal.Object
    %FLUXTORQUECONTROLLER Flux and torque controller of a synchronous machine.
    %   FLUX_TORQUE_CTRL = FLUXTORQUECONTROLLER(PAR, ...) as in motulator, with the
    %   machine model PAR.

    properties
        par                   % Machine model parameters
        alpha_tau = 2*pi*100  % Torque-control bandwidth (rad/s)
        alpha_psi = []        % Flux-control bandwidth (rad/s), [] = alpha_tau
        alpha_i = []          % Integral-action bandwidth (rad/s), [] = alpha_tau
    end

    methods
        function obj = FluxTorqueController(varargin)
            obj.set_args(varargin, {'par', 'alpha_tau', 'alpha_psi', 'alpha_i'}, ...
                {'par'});
        end
    end
end
