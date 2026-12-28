classdef CurrentReferenceGenerator < motulator.internal.Object
    %CURRENTREFERENCEGENERATOR Current reference generator of grid-following control.
    %   REFERENCE_GEN = CURRENTREFERENCEGENERATOR(I_MAX) as in motulator.

    properties
        i_max  % Maximum current (A, peak)
    end

    methods
        function obj = CurrentReferenceGenerator(varargin)
            obj.set_args(varargin, {'i_max'}, {'i_max'});
        end
    end
end
