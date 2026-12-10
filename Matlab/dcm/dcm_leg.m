function leg = dcm_leg(p)
%DCM_LEG Conduction states of one half-bridge leg, for the DCM study models.
%   leg = DCM_LEG(p) (p from converter_params) returns the coefficients of one phase in each of
%   its conduction states, over the physical phase current i = IL (from LV to the switch node,
%   as res.IL of simulate_converter), the load-side bus voltage V_load, the source voltage V_src
%   and the diode drop VD:
%       L di/dt   = leg.VL(s, :) * [i; V_load; V_src; VD]
%       C dV_load/dt gets leg.IC(s) * i from the phase (plus -V_load/R_load, once)
%   s = leg.LOW_POS, LOW_NEG, HIGH_POS, HIGH_NEG, IDLE:
%     LOW_*   switch node on the low device: the low IGBT (i > 0) or the low diode (i < 0)
%     HIGH_*  switch node on the high device: the high diode (i > 0) or the high IGBT (i < 0)
%     IDLE    both devices off and i = 0 (discontinuous conduction): di/dt = 0
%   Node voltage, from the diode drop and the on-resistances of converter_params:
%     low IGBT  R_closed*i          low diode  -VD + R_open*i
%     high IGBT V_HV + R_closed*i   high diode V_HV + VD + R_open*i
%   and L di/dt = V_LV - R_L*i - v_node. Load on HV (source on LV): the leg feeds the HV bus with
%   i while the node is on HV. Load on LV (source on HV): the LV bus gives i to every phase.
%   Also: leg.src_lv (1: source on LV), leg.gating ("Low" | "High" | "Complementary").

    leg.LOW_POS = 1; leg.LOW_NEG = 2; leg.HIGH_POS = 3; leg.HIGH_NEG = 4; leg.IDLE = 5;
    leg.src_lv = double(bus_sides(p) == "LV");
    leg.gating = struct('Boost', "Low", 'Buck', "High", 'Bidirectional', "Complementary").(p.converter);

    % v_node = a*i + b*V_HV + c*VD  per state
    a = [p.R_closed, p.R_open, p.R_open, p.R_closed, 0];
    b = [0, 0, 1, 1, 0];
    c = [0, -1, 1, 0, 0];
    VL = zeros(5, 4);                       % [i, V_load, V_src, VD]
    IC = zeros(5, 1);
    for s = 1:4
        cLV = 1;  cHV = -b(s);              % L di/dt = V_LV - (R_L + a) i - b V_HV - c VD
        VL(s, 1) = -(p.R_L + a(s));
        VL(s, 4) = -c(s);
        if leg.src_lv
            VL(s, 2:3) = [cHV, cLV];        % V_load = V_HV, V_src = V_LV
            IC(s) = b(s);                   % into HV while the node is on HV
        else
            VL(s, 2:3) = [cLV, cHV];        % V_load = V_LV, V_src = V_HV
            IC(s) = -1;                     % out of LV
        end
    end
    leg.VL = VL;                            % IDLE row stays zero
    leg.IC = IC;
    leg.C = load_capacitance(p);
end
