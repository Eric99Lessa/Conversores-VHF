function s = source_circuits()
%SOURCE_CIRCUITS The side circuits that are sources (converter_params LV=, HV=); the others are loads.
%   The side with one of these is the source side (bus_sides), which sets the power flow.
    s = ["DC", "Generator", "Variac"];
end
