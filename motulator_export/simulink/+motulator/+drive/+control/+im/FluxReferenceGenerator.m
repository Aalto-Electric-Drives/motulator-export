classdef FluxReferenceGenerator < motulator.internal.Object
    %FLUXREFERENCEGENERATOR Reference generator of the flux and the torque of an
    %   induction machine.
    %   REFERENCE_GEN = FLUXREFERENCEGENERATOR(PAR, PSI_S_NOM, I_S_MAX, ...) as in
    %   motulator, with the machine model PAR.

    properties
        par              % Gamma-model parameters (InductionMachinePars)
        psi_s_nom        % Nominal stator flux linkage (Vs)
        i_s_max          % Maximum stator current (A)
        tau_M_max = inf  % Maximum torque reference (Nm)
        k_u = 0.9        % Voltage utilization factor
        k_b = 0.9        % Breakdown torque margin
    end

    methods
        function obj = FluxReferenceGenerator(varargin)
            obj.set_args(varargin, {'par', 'psi_s_nom', 'i_s_max', 'tau_M_max', ...
                'k_u', 'k_b'}, {'par', 'psi_s_nom', 'i_s_max'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
