classdef ThreePhaseSource < motulator.internal.Object
    %THREEPHASESOURCE Balanced three-phase voltage source of the grid.
    %   AC_SOURCE = THREEPHASESOURCE(w_g=..., e_g=...) as in motulator, with constant
    %   magnitude and frequency and a zero initial phase angle.

    properties
        w_g = 2*pi*50        % Angular frequency (rad/s)
        e_g = sqrt(2/3)*400  % Magnitude (V, peak, line-neutral)
    end

    methods
        function obj = ThreePhaseSource(varargin)
            obj.set_args(varargin, {'w_g', 'e_g'}, {});
        end
    end
end
