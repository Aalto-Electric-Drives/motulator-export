classdef CurrentVectorController < motulator.internal.Object
    %CURRENTVECTORCONTROLLER Grid-following current-vector controller.
    %   INNER_CTRL = CURRENTVECTORCONTROLLER(REFERENCE_GEN, CURRENT_CTRL, OBSERVER,
    %   T_S) as in motulator, with the reference generator REFERENCE_GEN
    %   (CurrentReferenceGenerator), the control law CURRENT_CTRL
    %   (CurrentController), and the observer OBSERVER (by default PLL()).

    properties
        reference_gen  % Reference generator (CurrentReferenceGenerator)
        current_ctrl   % Control law (CurrentController)
        observer = []  % Observer (PLL)
        T_s = 125e-6   % Sampling period (s)
    end

    methods
        function obj = CurrentVectorController(varargin)
            import motulator.internal.*
            obj.set_args(varargin, {'reference_gen', 'current_ctrl', 'observer', ...
                'T_s'}, {'reference_gen', 'current_ctrl'});
            if isempty(obj.observer)
                obj.observer = motulator.grid.control.PLL();
            end
            check_part(obj, 'reference_gen', ...
                'motulator.grid.control.CurrentReferenceGenerator');
            check_part(obj, 'current_ctrl', 'motulator.grid.control.CurrentController');
            check_part(obj, 'observer', 'motulator.grid.control.PLL');
        end
    end
end
