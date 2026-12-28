classdef InductionMachineInvGammaPars < motulator.internal.Object
    %INDUCTIONMACHINEINVGAMMAPARS Inverse-Gamma-model parameters of an induction
    %   machine.
    %   PAR = INDUCTIONMACHINEINVGAMMAPARS(n_p=..., R_s=..., R_R=..., L_sgm=...,
    %   L_M=...) as in motulator, with constant parameters. The core losses are not
    %   modeled.

    properties
        n_p    % Number of pole pairs
        R_s    % Stator resistance (Ohm)
        R_R    % Rotor resistance (Ohm)
        L_sgm  % Leakage inductance (H)
        L_M    % Magnetizing inductance (H)
    end

    methods
        function obj = InductionMachineInvGammaPars(varargin)
            args = {'n_p', 'R_s', 'R_R', 'L_sgm', 'L_M'};
            obj.set_args(varargin, args, args);
        end

        function par = gamma_pars(obj)
            %GAMMA_PARS Gamma-model parameters, which give the same machine model.
            L_s = obj.L_sgm + obj.L_M;
            gamma = obj.L_M/L_s;
            par = motulator.drive.model.InductionMachinePars(n_p=obj.n_p, ...
                R_s=obj.R_s, R_r=obj.R_R/gamma^2, L_ell=obj.L_sgm/gamma, L_s=L_s);
        end
    end
end
