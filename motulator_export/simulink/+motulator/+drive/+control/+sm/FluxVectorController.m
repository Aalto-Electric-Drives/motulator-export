classdef FluxVectorController < motulator.internal.Object
    %FLUXVECTORCONTROLLER Flux-vector controller of a synchronous machine.
    %   VECTOR_CTRL = FLUXVECTORCONTROLLER(PAR, REFERENCE_GEN, FLUX_TORQUE_CTRL,
    %   OBSERVER, T_S) as in motulator, with the machine model PAR
    %   (SynchronousMachinePars, or SaturatedSynchronousMachinePars with a GradNet
    %   flux map), the reference generator REFERENCE_GEN (ReferenceGenerator), the
    %   control law FLUX_TORQUE_CTRL (by default FluxTorqueController(PAR)), and the
    %   observer OBSERVER (by default SpeedFluxObserver(PAR, T_s=T_S)).

    properties
        par                    % Machine model parameters
        reference_gen          % Reference generator (ReferenceGenerator)
        flux_torque_ctrl = []  % Control law (FluxTorqueController)
        observer = []          % Observer (SpeedFluxObserver)
        T_s = 125e-6           % Sampling period (s)
    end

    methods
        function obj = FluxVectorController(varargin)
            import motulator.drive.control.sm.*
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'flux_torque_ctrl', ...
                'observer', 'T_s'}, {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.SynchronousMachinePars', ...
                'motulator.drive.model.SaturatedSynchronousMachinePars'});
            if isempty(obj.flux_torque_ctrl)
                obj.flux_torque_ctrl = FluxTorqueController(obj.par);
            end
            if isempty(obj.observer)
                obj.observer = SpeedFluxObserver(obj.par, T_s=obj.T_s);
            end
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.sm.ReferenceGenerator');
            check_part(obj, 'flux_torque_ctrl', ...
                'motulator.drive.control.sm.FluxTorqueController');
            check_part(obj, 'observer', ...
                'motulator.drive.control.sm.SpeedFluxObserver');
        end
    end
end
