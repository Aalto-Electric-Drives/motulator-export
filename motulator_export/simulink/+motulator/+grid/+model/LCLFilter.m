classdef LCLFilter < motulator.internal.Object
    %LCLFILTER LCL filter.
    %   AC_FILTER = LCLFILTER(L_fc=..., L_fg=..., C_f=..., u_f0_ab=...) as in
    %   motulator, without the resistances and the grid impedance, with the initial
    %   capacitor voltage u_f0_ab (V, a complex space vector).

    properties
        L_fc         % Converter-side inductance (H)
        L_fg         % Grid-side inductance (H)
        C_f          % Filter capacitance (F)
        u_f0_ab = 0  % Initial capacitor voltage (V)
    end

    methods
        function obj = LCLFilter(varargin)
            args = {'L_fc', 'L_fg', 'C_f'};
            obj.set_args(varargin, [args, {'u_f0_ab'}], args);
        end
    end
end
