classdef SpeedFluxObserver < motulator.internal.Object
    %SPEEDFLUXOBSERVER Flux observer with speed estimation of a synchronous machine.
    %   OBSERVER = SPEEDFLUXOBSERVER(PAR, ...) as in motulator, with the machine
    %   model PAR. The observer gain K_O is [k0 k1], k_o(w_m) = k0 + k1*abs(w_m).
    %   OBSERVER.W_M sets the initial speed estimate (rad/s).

    properties
        par                % Machine model parameters
        sensorless = true  % Sensorless mode (or sensored)
        alpha_o = []       % Speed estimation poles (rad/s), [] = default
        k_o = []           % Observer gain [k0 k1], [] = default
        c_q = 1            % q-axis flux factor of the position error signal
        J = []             % Inertia (kgm^2) of the speed observer, [] = none
        T_s = 125e-6       % Sampling period (s)
        w_M = 0            % Speed estimate (rad/s), the initial value
    end

    methods
        function obj = SpeedFluxObserver(varargin)
            obj.set_args(varargin, {'par', 'sensorless', 'alpha_o', 'k_o', 'c_q', ...
                'J', 'T_s'}, {'par'});
        end
    end
end
