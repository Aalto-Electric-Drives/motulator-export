classdef CurrentController < motulator.internal.Object
    %CURRENTCONTROLLER Current controller of a synchronous machine.
    %   CURRENT_CTRL = CURRENTCONTROLLER(PAR, ...) as in motulator, with the machine
    %   model PAR.

    properties
        par                 % Machine model parameters
        alpha_c = 2*pi*200  % Current-control bandwidth (rad/s)
        alpha_i = []        % Integral-action bandwidth (rad/s), [] = alpha_c
    end

    methods
        function obj = CurrentController(varargin)
            obj.set_args(varargin, {'par', 'alpha_c', 'alpha_i'}, {'par'});
        end

        function s = params(obj)
            %PARAMS Arguments as a struct, with DISCRETE = 0 for this class.
            s = params@motulator.internal.Object(obj);
            s.discrete = 0;
        end
    end
end
