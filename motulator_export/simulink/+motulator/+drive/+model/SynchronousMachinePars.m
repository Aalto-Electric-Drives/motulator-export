classdef SynchronousMachinePars < motulator.internal.Object
    %SYNCHRONOUSMACHINEPARS Parameters of a synchronous machine with constant
    %   inductances.
    %   PAR = SYNCHRONOUSMACHINEPARS(n_p=..., R_s=..., L_d=..., L_q=..., psi_f=...)
    %   as in motulator. The core losses are not modeled.

    properties
        n_p    % Number of pole pairs
        R_s    % Stator resistance (Ohm)
        L_d    % d-axis inductance (H)
        L_q    % q-axis inductance (H)
        psi_f  % PM-flux linkage (Vs)
    end

    methods
        function obj = SynchronousMachinePars(varargin)
            args = {'n_p', 'R_s', 'L_d', 'L_q', 'psi_f'};
            obj.set_args(varargin, args, args);
        end
    end
end
