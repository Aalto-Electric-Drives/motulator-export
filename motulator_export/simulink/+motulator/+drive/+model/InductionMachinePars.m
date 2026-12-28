classdef InductionMachinePars < motulator.internal.Object
    %INDUCTIONMACHINEPARS Gamma-model parameters of an induction machine.
    %   PAR = INDUCTIONMACHINEPARS(n_p=..., R_s=..., R_r=..., L_ell=..., L_s=...) as
    %   in motulator, with constant parameters. The core losses are not modeled.

    properties
        n_p    % Number of pole pairs
        R_s    % Stator resistance (Ohm)
        R_r    % Rotor resistance (Ohm)
        L_ell  % Leakage inductance (H)
        L_s    % Stator inductance (H)
    end

    methods
        function obj = InductionMachinePars(varargin)
            args = {'n_p', 'R_s', 'R_r', 'L_ell', 'L_s'};
            obj.set_args(varargin, args, args);
        end

        function par = gamma_pars(obj)
            %GAMMA_PARS Gamma-model parameters, i.e., these parameters.
            par = obj;
        end
    end
end
