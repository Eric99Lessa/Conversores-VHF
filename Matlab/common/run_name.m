function name = run_name(p)
%RUN_NAME Name of a converter configuration for result files and folders.
%   name = RUN_NAME(p) (p from converter_params): the converter and the circuit on each side,
%   e.g. "boost_LV-dc_HV-resistor", "bidirectional_LV-resistor_HV-dc", "boost_LV-variac_HV-zip".
    name = lower(p.converter) + "_LV-" + lower(p.lv_circuit) + "_HV-" + lower(p.hv_circuit);
end
