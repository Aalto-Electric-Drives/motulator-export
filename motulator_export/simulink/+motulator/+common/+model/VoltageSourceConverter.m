classdef VoltageSourceConverter < motulator.internal.Object
    %VOLTAGESOURCECONVERTER Ideal two-level converter with a stiff DC bus.
    %   CONVERTER = VOLTAGESOURCECONVERTER(u_dc=...) as in motulator. The converter
    %   is modeled with the carrier comparison (modulator=CarrierComparison() of
    %   motulator) and the computational delay of one sampling period, without the
    %   dead time and the threshold voltage.

    properties
        u_dc  % DC-bus voltage (V)
    end

    methods
        function obj = VoltageSourceConverter(varargin)
            obj.set_args(varargin, {'u_dc'}, {'u_dc'});
        end
    end
end
