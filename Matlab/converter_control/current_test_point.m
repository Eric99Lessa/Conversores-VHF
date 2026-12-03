function p = current_test_point(conv, V_LV, V_HV, IL_ref, f_ctrl)
%CURRENT_TEST_POINT Parameters of one converter at the current-control test operating point.
%   p = CURRENT_TEST_POINT(conv, V_LV, V_HV, IL_ref, f_ctrl): converter_params of conv ("Boost",
%   "Buck", "BoostBidirectional", "BuckBidirectional", see converter_mode; component values
%   from the data dictionaries), control rate f_ctrl, source voltage V_LV (boost orientation)
%   or V_HV (buck orientation) and the load resistor
%   that gives about V_HV (boost) or V_LV (buck) at IL_ref per phase (lossless).
%   Used by compare_current_control and simulate_controller_casadi.
    mode = converter_mode(conv);
    p = converter_params(mode.converter, Bidirectional=(mode.gating == "Complementary"));
    assert(abs(p.f_sw/f_ctrl - round(p.f_sw/f_ctrl)) < 1e-9, "f_ctrl must divide f_sw.");
    p.f_ctrl = f_ctrl;
    p.T_ctrl = 1/f_ctrl;
    I_total = p.n_phases*IL_ref;
    if p.converter == "Boost"
        p.V_LV = V_LV;                         % source
        p.R_load = V_HV^2/(V_LV*I_total);      % HV ~ V_HV at IL_ref (lossless)
    else
        p.V_HV = V_HV;                         % source
        p.R_load = V_LV/I_total;               % LV ~ V_LV at IL_ref
    end
end
