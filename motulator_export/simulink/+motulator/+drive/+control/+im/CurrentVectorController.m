classdef CurrentVectorController < motulator.internal.Object
    %CURRENTVECTORCONTROLLER Current-vector controller of an induction machine.
    %   VECTOR_CTRL = CURRENTVECTORCONTROLLER(PAR, CFG) as in motulator, with the
    %   machine model PAR (InductionMachinePars or InductionMachineInvGammaPars, with
    %   constant parameters), whose Gamma-model parameters PAR.GAMMA_PARS() the
    %   controller uses, and the configuration CFG (CurrentVectorControllerCfg).
    %   VECTOR_CTRL.OBSERVER.W_M sets the initial speed estimate of the observer
    %   (rad/s), as in motulator.

    properties
        par  % Gamma-model parameters (InductionMachinePars)
        cfg  % Configuration (CurrentVectorControllerCfg)
        observer = struct('w_M', 0)  % Initial state of the observer
    end

    methods
        function obj = CurrentVectorController(varargin)
            obj.set_args(varargin, {'par', 'cfg'}, {'par', 'cfg'});
            motulator.internal.check_class(obj.par, ...
                {'motulator.drive.model.InductionMachinePars', ...
                'motulator.drive.model.InductionMachineInvGammaPars'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
