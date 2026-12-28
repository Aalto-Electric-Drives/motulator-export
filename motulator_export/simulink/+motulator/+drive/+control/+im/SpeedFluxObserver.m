classdef SpeedFluxObserver < motulator.internal.Object
    %SPEEDFLUXOBSERVER Flux observer with speed estimation of an induction machine.
    %   OBSERVER = SPEEDFLUXOBSERVER(PAR, ...) as in motulator, with the machine
    %   model PAR and the default observer gain. OBSERVER.W_M sets the initial speed
    %   estimate (rad/s).

    properties
        par                % Gamma-model parameters (InductionMachinePars)
        sensorless = true  % Sensorless mode (or sensored)
        alpha_o = []       % Speed estimation poles (rad/s), [] = default
        J = []             % Inertia (kgm^2) of the speed observer, [] = none
        T_s = 125e-6       % Sampling period (s)
        w_M = 0            % Speed estimate (rad/s), the initial value
    end

    methods
        function obj = SpeedFluxObserver(varargin)
            obj.set_args(varargin, {'par', 'sensorless', 'alpha_o', 'J', 'T_s'}, ...
                {'par'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
