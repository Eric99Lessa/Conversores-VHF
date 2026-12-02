function [source, load] = bus_sides(converter)
%BUS_SIDES Which DC bus (LV or HV) is the source and which is the load side.
%   [source, load] = BUS_SIDES(converter) with converter "Boost" or "Buck",
%   or a parameter struct p with p.converter (converter_params):
%     "Boost"   source = "LV", load = "HV"
%     "Buck"    source = "HV", load = "LV"   (bidirectional mode too: buck
%                                             model, source on HV)
%   The bus voltages are named by side, V_LV and V_HV: the source side is a
%   constant input of the averaged/GSSAM model, the load side is the
%   capacitor voltage (a state). The inductors are always on the LV side.

    if isstruct(converter)
        converter = converter.converter;
    end
    switch string(converter)
        case "Boost"
            source = "LV";  load = "HV";
        case "Buck"
            source = "HV";  load = "LV";
        otherwise
            error("bus_sides:converter", "Converter not defined: %s", converter);
    end
end
