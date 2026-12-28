classdef CurrentController < motulator.internal.Object
    %CURRENTCONTROLLER Current controller of a grid converter.
    %   CURRENT_CTRL = CURRENTCONTROLLER(L, ...) as in motulator.

    properties
        L                   % Inductance estimate (H)
        alpha_c = 2*pi*400  % Current-control bandwidth (rad/s)
        alpha_i = []        % Integral-action bandwidth (rad/s), [] = alpha_c
    end

    methods
        function obj = CurrentController(varargin)
            obj.set_args(varargin, {'L', 'alpha_c', 'alpha_i'}, {'L'});
        end
    end
end
