classdef ObserverBasedGridFormingController < motulator.internal.Object
    %OBSERVERBASEDGRIDFORMINGCONTROLLER Disturbance-observer-based grid-forming
    %   controller with the transparent current limitation.
    %   INNER_CTRL = OBSERVERBASEDGRIDFORMINGCONTROLLER(I_MAX, L, ...) as in
    %   motulator.

    properties
        i_max                  % Maximum current (A, peak)
        L                      % Inductance estimate (H)
        R = 0                  % Resistance estimate (Ohm)
        u_nom = sqrt(2/3)*400  % Nominal grid voltage (V, peak, line-neutral)
        w_nom = 2*pi*50        % Nominal grid angular frequency (rad/s)
        R_a = []               % Active resistance (Ohm), [] = default
        k_v = []               % Voltage gain, [] = default
        alpha_o = 2*pi*50      % Observer bandwidth (rad/s)
        alpha_c = 2*pi*400     % Current-control bandwidth (rad/s)
        T_s = 125e-6           % Sampling period (s)
    end

    methods
        function obj = ObserverBasedGridFormingController(varargin)
            obj.set_args(varargin, {'i_max', 'L', 'R', 'u_nom', 'w_nom', 'R_a', ...
                'k_v', 'alpha_o', 'alpha_c', 'T_s'}, {'i_max', 'L'});
        end
    end
end
