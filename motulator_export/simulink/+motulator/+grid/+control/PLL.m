classdef PLL < motulator.internal.Object
    %PLL Phase-locked loop.
    %   OBSERVER = PLL(U_NOM, W_NOM, ALPHA_PLL) as in motulator.

    properties
        u_nom = sqrt(2/3)*400  % Nominal grid voltage (V, peak, line-neutral)
        w_nom = 2*pi*50        % Nominal grid angular frequency (rad/s)
        alpha_pll = 2*pi*20    % Frequency-tracking bandwidth (rad/s)
    end

    methods
        function obj = PLL(varargin)
            obj.set_args(varargin, {'u_nom', 'w_nom', 'alpha_pll'}, {});
        end
    end
end
