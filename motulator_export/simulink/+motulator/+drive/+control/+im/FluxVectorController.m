classdef FluxVectorController < motulator.internal.Object
    %FLUXVECTORCONTROLLER Flux-vector controller of an induction machine.
    %   VECTOR_CTRL = FLUXVECTORCONTROLLER(PAR, REFERENCE_GEN, FLUX_TORQUE_CTRL,
    %   OBSERVER, T_S) as in motulator, with the machine model PAR
    %   (InductionMachinePars or InductionMachineInvGammaPars, with constant
    %   parameters), the reference generator REFERENCE_GEN (FluxReferenceGenerator),
    %   the control law FLUX_TORQUE_CTRL (by default FluxTorqueController(PAR)), and
    %   the observer OBSERVER (by default SpeedFluxObserver(PAR, T_s=T_S)).

    properties
        par                    % Gamma-model parameters (InductionMachinePars)
        reference_gen          % Reference generator (FluxReferenceGenerator)
        flux_torque_ctrl = []  % Control law (FluxTorqueController)
        observer = []          % Observer (SpeedFluxObserver)
        T_s = 125e-6           % Sampling period (s)
    end

    methods
        function obj = FluxVectorController(varargin)
            import motulator.drive.control.im.*
            import motulator.internal.*
            obj.set_args(varargin, {'par', 'reference_gen', 'flux_torque_ctrl', ...
                'observer', 'T_s'}, {'par', 'reference_gen'});
            check_class(obj.par, {'motulator.drive.model.InductionMachinePars', ...
                'motulator.drive.model.InductionMachineInvGammaPars'});
            obj.par = obj.par.gamma_pars();
            if isempty(obj.flux_torque_ctrl)
                obj.flux_torque_ctrl = FluxTorqueController(obj.par);
            end
            if isempty(obj.observer)
                obj.observer = SpeedFluxObserver(obj.par, T_s=obj.T_s);
            end
            check_part(obj, 'reference_gen', ...
                'motulator.drive.control.im.FluxReferenceGenerator');
            check_part(obj, 'flux_torque_ctrl', ...
                'motulator.drive.control.im.FluxTorqueController');
            check_part(obj, 'observer', ...
                'motulator.drive.control.im.SpeedFluxObserver');
        end
    end
end
