classdef ObserverBasedVHzController < motulator.internal.Object
    %OBSERVERBASEDVHZCONTROLLER Observer-based V/Hz controller of an induction
    %   machine.
    %   VHZ_CTRL = OBSERVERBASEDVHZCONTROLLER(PAR, CFG) as in motulator, with the
    %   machine model PAR (InductionMachinePars or InductionMachineInvGammaPars, with
    %   constant parameters), whose Gamma-model parameters PAR.GAMMA_PARS() the
    %   controller uses, and the configuration CFG (ObserverBasedVHzControllerCfg).

    properties
        par  % Gamma-model parameters (InductionMachinePars)
        cfg  % Configuration (ObserverBasedVHzControllerCfg)
    end

    methods
        function obj = ObserverBasedVHzController(varargin)
            obj.set_args(varargin, {'par', 'cfg'}, {'par', 'cfg'});
            motulator.internal.check_class(obj.par, ...
                {'motulator.drive.model.InductionMachinePars', ...
                'motulator.drive.model.InductionMachineInvGammaPars'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
