function leg = gssam_leg(p)
%GSSAM_LEG How the GSSAM's half-bridge leg is connected and driven.
%   leg = GSSAM_LEG(p) (p from converter_params) returns the numeric fields that
%   gssam_matrices and the GSSAM blocks of interleaved_3ph_converter use instead of the
%   converter case:
%     src_lv  1: the source (a measured voltage, an input of the model) is on LV and the
%             load-side capacitor HV is the state; 0: source on HV, state V_LV
%     i_dir   +1: the phase current flows from LV to the switch node (power LV -> HV),
%             -1: the reverse. In CCM the current keeps this sign, so it decides which
%             diode conducts when its IGBT is off: the high diode for +1, the low one
%             for -1. The GSSAM's current states are i_dir*IL (positive in CCM). For now
%             the power flows from the source to the load: i_dir = +1 with the source on LV
%     u_low   1: the GSSAM switching function u (the MCPWM output A, whose pulse starts
%             the period) is the low IGBT; 0: the high IGBT. With p.switch_mode 0 (NO) u is
%             the main switch (low for i_dir = +1, high for -1), with 1 (NC) the other one
%   The leg is the same in every case: single-switch boost (u_low 1, i_dir +1), single-switch
%   buck (0, -1) and complementary gates (u_low 1, either direction).

    source_side = bus_sides(p);
    leg.src_lv = double(source_side == "LV");
    leg.i_dir = 2*leg.src_lv - 1;
    leg.u_low = double(xor(leg.i_dir > 0, p.switch_mode == 1));
end
