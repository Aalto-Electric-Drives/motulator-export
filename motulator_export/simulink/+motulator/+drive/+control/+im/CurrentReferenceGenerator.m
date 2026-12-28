classdef CurrentReferenceGenerator < motulator.internal.Object
    %CURRENTREFERENCEGENERATOR Current reference generator of an induction machine.
    %   REFERENCE_GEN = CURRENTREFERENCEGENERATOR(PAR, PSI_S_NOM, I_S_MAX, ...) as in
    %   motulator, with the machine model PAR.

    properties
        par                % Gamma-model parameters (InductionMachinePars)
        psi_s_nom          % Nominal stator flux linkage (Vs)
        i_s_max            % Maximum stator current (A)
        w_s_nom = 2*pi*50  % Nominal stator angular frequency (rad/s)
        k_u = 0.95         % Voltage utilization factor
        k_fw = []          % Field-weakening gain (1/H), [] = default
    end

    methods
        function obj = CurrentReferenceGenerator(varargin)
            obj.set_args(varargin, {'par', 'psi_s_nom', 'i_s_max', 'w_s_nom', ...
                'k_u', 'k_fw'}, {'par', 'psi_s_nom', 'i_s_max'});
            obj.par = obj.par.gamma_pars();
        end
    end
end
