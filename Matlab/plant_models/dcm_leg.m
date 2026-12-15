function leg = dcm_leg(p)
%DCM_LEG Numeric description of the converter for the DCM plants (PWL, GSSAM_DCM).
%   leg = DCM_LEG(p) (p from converter_params) returns, numeric only (a Simulink parameter: the
%   field dcm of gssam_p, and pwl_p), the circuit values and the coefficients of one phase in each
%   of its conduction states, over the physical phase current i = IL (from LV to the switch node),
%   the load-side bus voltage V_load, the source voltage V_src and the diode drop VD:
%       L di/dt   = leg.VL(s, :) * [i; V_load; V_src; VD]
%       C dv_C/dt gets leg.IC(s) * i from the phase (plus -V_load/R_load, once); the bus voltage
%       V_load = v_C + leg.ESR * i_C (dcm_bus), v_C the capacitor's own voltage (the state)
%   s = leg.LOW_POS, LOW_NEG, HIGH_POS, HIGH_NEG, IDLE:
%     LOW_*   switch node on the low device: the low IGBT (i > 0) or the low diode (i < 0)
%     HIGH_*  switch node on the high device: the high diode (i > 0) or the high IGBT (i < 0)
%     IDLE    both devices off and i = 0 (discontinuous conduction): di/dt = 0
%   Node voltage, from the diode drop and the on-resistances of converter_params:
%     low IGBT  R_closed*i          low diode  -VD + R_open*i
%     high IGBT V_HV + R_closed*i   high diode V_HV + VD + R_open*i
%   and L di/dt = V_LV - R_L*i - v_node. Load on HV (source on LV): the leg feeds the HV bus with
%   i while the node is on HV. Load on LV (source on HV): the LV bus gives i to every phase.
%   Also: leg.src_lv (1: source on LV), leg.i_dir (+1 / -1, gssam_leg), leg.on_hv (1 in the HIGH
%   states), leg.gating (leg.LOW 1 | leg.HIGH 2 | leg.COMP 3: "Low" | "High" | "Complementary"),
%   leg.u_low (the switched duty is D_bot, else D_top; gssam_leg), and p's T, L, C (load side),
%   R_load, V_src, VD, n_phases, the IGBT timing (igbt_timing: t_dead, t_ext, t_gate_delay; t_comp); current_load, I_load0 (0 here: the PWL's
%   current load, set by simulate_converter for ZIP and LoadCurrent).

    leg.LOW_POS = 1; leg.LOW_NEG = 2; leg.HIGH_POS = 3; leg.HIGH_NEG = 4; leg.IDLE = 5;
    leg.LOW = 1; leg.HIGH = 2; leg.COMP = 3;
    g = gssam_leg(p);
    leg.src_lv = g.src_lv;
    leg.i_dir = g.i_dir;
    leg.u_low = g.u_low;
    leg.gating = struct('Boost', 1, 'Buck', 2, 'Bidirectional', 3).(p.converter);

    % v_node = a*i + b*V_HV + c*VD  per state
    a = [p.R_closed, p.R_open, p.R_open, p.R_closed, 0];
    b = [0, 0, 1, 1, 0];
    vi = p.VI/p.VD;                         % IGBT threshold VI = vi*VD (converter_params): + on the low IGBT
    c = [vi, -1, 1, -vi, 0];                %   (v_node = VI + R i), - on the high IGBT (V_HV - VI + R i)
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
    leg.on_hv = b(:);
    leg.C = load_capacitance(p);
    leg.ESR = p.ESR;                        % in series with C: V_load = v_C + ESR*i_C (dcm_bus)
    leg.T = p.T;
    leg.L = p.L;
    leg.R_load = p.R_load;
    leg.current_load = 0;                   % 1: the load is the input I_load, R_load Inf (simulate_converter)
    leg.I_load0 = 0;                        % I_load at t = 0 (current load)
    leg.V_src = source_voltage(p);
    leg.VD = p.VD;
    % IGBT switching delays (igbt_timing): the period starts leg.t_gate_delay after the PWM edge; the
    % complementary gates' effective dead time leg.t_dead (p.t_dead shortened by the delay difference),
    % the single switch's pulse leg.t_ext longer. leg.t_comp: the Controller's dead-time compensation (the effective
    % dead time tm.t_dead, as simulate_converter's t_dead_comp)
    tm = igbt_timing(p);
    leg.t_dead = tm.t_dead;
    leg.t_ext = tm.t_ext;
    leg.t_comp = tm.t_comp;
    leg.t_gate_delay = tm.start;
    leg.n_phases = p.n_phases;
end
