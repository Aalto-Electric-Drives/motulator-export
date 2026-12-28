classdef CurrentVectorController < motulator.internal.Object
    %CURRENTVECTORCONTROLLER Current-vector controller of an induction machine.
    %   VECTOR_CTRL = CURRENTVECTORCONTROLLER(PAR, REFERENCE_GEN, CURRENT_CTRL,
    %   OBSERVER, T_S) as in motulator, with the machine model PAR
    %   (InductionMachinePars or InductionMachineInvGammaPars, with constant
    %   parameters), the reference generator REFERENCE_GEN
    %   (CurrentReferenceGenerator), the control law CURRENT_CTRL (CurrentController
    %   or DiscreteCurrentController, by default CurrentController(PAR)), and the
    %   observer OBSERVER (by default SpeedFluxObserver(PAR, T_s=T_S)).

    properties
        par                % Gamma-model parameters (InductionMachinePars)
        reference_gen      % Reference generator (CurrentReferenceGenerator)
        current_ctrl = []  % Control law (CurrentController, DiscreteCurrentController)
        observer = []      % Observer (SpeedFluxObserver)
        T_s = 125e-6       % Sampling period (s)
    end

    methods
        function obj = CurrentVectorController(varargin)
            import motulator.drive.control.im.*
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'current_ctrl', ...
                'observer', 'T_s'}, {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.InductionMachinePars', ...
                'motulator.drive.model.InductionMachineInvGammaPars'});
            obj.par = obj.par.gamma_pars();
            if isempty(obj.current_ctrl)
                obj.current_ctrl = CurrentController(obj.par);
            end
            if isempty(obj.observer)
                obj.observer = SpeedFluxObserver(obj.par, T_s=obj.T_s);
            end
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.im.CurrentReferenceGenerator');
            check_part(obj, 'current_ctrl', ...
                {'motulator.drive.control.im.CurrentController', ...
                'motulator.drive.control.im.DiscreteCurrentController'});
            check_part(obj, 'observer', ...
                'motulator.drive.control.im.SpeedFluxObserver');
        end
    end
end
