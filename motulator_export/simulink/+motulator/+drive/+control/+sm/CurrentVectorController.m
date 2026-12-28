classdef CurrentVectorController < motulator.internal.Object
    %CURRENTVECTORCONTROLLER Current-vector controller of a synchronous machine.
    %   VECTOR_CTRL = CURRENTVECTORCONTROLLER(PAR, REFERENCE_GEN, CURRENT_CTRL,
    %   OBSERVER, T_S) as in motulator, with the machine model PAR
    %   (SynchronousMachinePars, or SaturatedSynchronousMachinePars with a GradNet
    %   flux map), the reference generator REFERENCE_GEN (ReferenceGenerator), the
    %   control law CURRENT_CTRL (CurrentController or DiscreteCurrentController, by
    %   default CurrentController(PAR)), and the observer OBSERVER (by default
    %   SpeedFluxObserver(PAR, T_s=T_S)).

    properties
        par                % Machine model parameters
        reference_gen      % Reference generator (ReferenceGenerator)
        current_ctrl = []  % Control law (CurrentController, DiscreteCurrentController)
        observer = []      % Observer (SpeedFluxObserver)
        T_s = 125e-6       % Sampling period (s)
    end

    methods
        function obj = CurrentVectorController(varargin)
            import motulator.drive.control.sm.*
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'current_ctrl', ...
                'observer', 'T_s'}, {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.SynchronousMachinePars', ...
                'motulator.drive.model.SaturatedSynchronousMachinePars'});
            if isempty(obj.current_ctrl)
                obj.current_ctrl = CurrentController(obj.par);
            end
            if isempty(obj.observer)
                obj.observer = SpeedFluxObserver(obj.par, T_s=obj.T_s);
            end
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.sm.ReferenceGenerator');
            check_part(obj, 'current_ctrl', ...
                {'motulator.drive.control.sm.CurrentController', ...
                'motulator.drive.control.sm.DiscreteCurrentController'});
            check_part(obj, 'observer', ...
                'motulator.drive.control.sm.SpeedFluxObserver');
        end
    end
end
