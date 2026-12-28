classdef ReferenceGenerator < motulator.internal.Object
    %REFERENCEGENERATOR Reference generator of a synchronous machine.
    %   REFERENCE_GEN = REFERENCEGENERATOR(PAR, I_S_MAX, ...) as in motulator, with
    %   the machine model PAR.

    properties
        par                   % Machine model parameters
        i_s_max               % Maximum stator current (A)
        psi_s_min = []        % Minimum stator flux (Vs), [] = psi_f
        psi_s_max = inf       % Maximum stator flux (Vs)
        k_u = 0.9             % Voltage utilization factor
        k_mtpv = 0.9          % MTPV margin
        alpha_ref = 2*pi*100  % Bandwidth of the current-reference tracking (rad/s)
    end

    methods
        function obj = ReferenceGenerator(varargin)
            obj.set_args(varargin, {'par', 'i_s_max', 'psi_s_min', 'psi_s_max', ...
                'k_u', 'k_mtpv', 'alpha_ref'}, {'par', 'i_s_max'});
        end
    end
end
