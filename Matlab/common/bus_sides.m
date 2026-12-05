function [source, load, source_circuit, load_circuit] = bus_sides(x)
%BUS_SIDES Which DC bus (LV or HV) is the source and which is the load side.
%   [source, load, source_circuit, load_circuit] = BUS_SIDES(p), p from converter_params: from
%   the circuits connected to each side, p.lv_circuit and p.hv_circuit. The side with a source
%   circuit (source_circuits: "DC", "Generator", "Variac") is the source side, the other one ("Resistor", "ZIP")
%   the load side; source_circuit / load_circuit are those circuits.
%   [source, load] = BUS_SIDES(flow) with the power flow "Boost" (LV -> HV) or "Buck" (HV -> LV),
%   the orientation of the averaged / GSSAM models (converter_mode(p).flow):
%     "Boost"   source = "LV", load = "HV"
%     "Buck"    source = "HV", load = "LV"
%   The bus voltages are named by side, V_LV and V_HV: the source side is a constant input of the
%   averaged / GSSAM model, the load side is the capacitor voltage (a state). The inductors are
%   always on the LV side.

    if isstruct(x)
        if ismember(x.lv_circuit, source_circuits())
            source = "LV";  load = "HV";
        else
            source = "HV";  load = "LV";
        end
        source_circuit = x.(lower(source) + "_circuit");
        load_circuit = x.(lower(load) + "_circuit");
        return
    end
    switch string(x)
        case "Boost"
            source = "LV";  load = "HV";
        case "Buck"
            source = "HV";  load = "LV";
        otherwise
            error("bus_sides:flow", "Power flow not defined: %s", x);
    end
end
