classdef InductionMachine < motulator.internal.Object
    %INDUCTIONMACHINE Induction machine model.
    %   MACHINE = INDUCTIONMACHINE(PAR) as in motulator, with constant parameters
    %   (InductionMachineInvGammaPars or InductionMachinePars). The block models the
    %   machine with the inverse-Gamma parameters, converted from the Gamma
    %   parameters if needed, in stator coordinates with the stator and rotor flux
    %   linkages as the states.

    properties
        par  % Machine model parameters
    end

    methods
        function obj = InductionMachine(varargin)
            obj.set_args(varargin, {'par'}, {'par'});
        end

        function name = block(~)
            %BLOCK Block of the library.
            name = 'InductionMachine';
        end

        function s = params(obj)
            %PARAMS Arguments as a struct, with the inverse-Gamma parameters.
            par = obj.par;
            if isa(par, 'motulator.drive.model.InductionMachinePars')
                gamma = par.L_s/(par.L_s + par.L_ell);  % Magnetic coupling factor
                par = motulator.drive.model.InductionMachineInvGammaPars( ...
                    n_p=par.n_p, R_s=par.R_s, R_R=gamma^2*par.R_r, ...
                    L_sgm=gamma*par.L_ell, L_M=gamma*par.L_s);
            end
            s = struct('par', struct('n_p', par.n_p, 'R_s', par.R_s, ...
                'R_R', par.R_R, 'L_sgm', par.L_sgm, 'L_M', par.L_M, 'G_c', par.G_c));
        end
    end
end
