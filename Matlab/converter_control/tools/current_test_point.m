function p = current_test_point(conv, V_LV, V_HV, IL_ref, f_ctrl, options)
%CURRENT_TEST_POINT Parameters of one converter at the current-control test operating point.
%   p = CURRENT_TEST_POINT(conv, V_LV, V_HV, IL_ref, f_ctrl): converter_params of conv ("Boost",
%   "Buck" or "Bidirectional"; component values from the data dictionaries), control rate
%   f_ctrl, the source voltage (V_LV or V_HV, the source side) and the load resistor that gives
%   about the other voltage at IL_ref per phase (lossless).
%   CURRENT_TEST_POINT(..., LV=, HV=): the side circuits (converter_params; e.g. the Bidirectional
%   with the source on HV: LV="Resistor", HV="DC").
%   Used by current_control_test and compare_filters.
    arguments
        conv (1,1) string
        V_LV (1,1) double
        V_HV (1,1) double
        IL_ref (1,1) double
        f_ctrl (1,1) double
        options.LV (1,1) string = ""
        options.HV (1,1) string = ""
    end
    p0 = converter_params(conv, LV=options.LV, HV=options.HV);
    V_src = V_HV;
    if bus_sides(p0) == "LV"
        V_src = V_LV;
    end
    p = converter_params(conv, LV=options.LV, HV=options.HV, V_src=V_src);   % generator / variac follow it
    assert(abs(p.f_sw/f_ctrl - round(p.f_sw/f_ctrl)) < 1e-9, "f_ctrl must divide f_sw.");
    p.f_ctrl = f_ctrl;
    p.T_ctrl = 1/f_ctrl;
    I_total = p.n_phases*IL_ref;
    if bus_sides(p) == "LV"
        p.R_load = V_HV^2/(V_LV*I_total);      % HV ~ V_HV at IL_ref (lossless)
    else
        p.R_load = V_LV/I_total;               % LV ~ V_LV at IL_ref
    end
end
