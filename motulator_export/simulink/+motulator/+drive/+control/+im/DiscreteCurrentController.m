classdef DiscreteCurrentController < motulator.internal.Object
    %DISCRETECURRENTCONTROLLER Discrete-time current controller of an induction
    %   machine.
    %   CURRENT_CTRL = DISCRETECURRENTCONTROLLER(PAR, ...) as in motulator, with the
    %   machine model PAR.

    properties
        par                 % Gamma-model parameters (InductionMachinePars)
        alpha_c = 2*pi*200  % Current-control bandwidth (rad/s)
        T_s = 125e-6        % Sampling period (s)
    end

    methods
        function obj = DiscreteCurrentController(varargin)
            obj.set_args(varargin, {'par', 'alpha_c', 'T_s'}, {'par'});
            obj.par = obj.par.gamma_pars();
        end

        function s = params(obj)
            %PARAMS Arguments as a struct, with DISCRETE = 1 for this class.
            s = params@motulator.internal.Object(obj);
            s.alpha_i = [];
            s.discrete = 1;
        end
    end
end
