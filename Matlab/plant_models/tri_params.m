function tp = tri_params(p, t_delay)
%TRI_PARAMS Numeric parameters of the triangle model (tri_step; a Simulink parameter, tri_p).
%   tp = TRI_PARAMS(p, t_delay) (p from converter_params; t_delay the pulse delay of the GSSAM
%   plants: gate driver, plus p.t_dead_shift for the Bidirectional with the source on LV when the dead
%   time is not modelled; simulate_converter's Triangle plant models it, tp.t_dead, and adds no shift).
%   Leg coefficients from the DCM plants' leg (tri_leg, dcm_leg) over z = i_dir*IL (the power-flow
%   direction), the circuit values, and defaults that simulate_converter overrides: R_load (Inf
%   with a current load), current_load, I_load0, V_src (the source bus at t = 0), x0 (tri_steady_state),
%   T_sensor, jump (1: the jump map at the duty latches), t_dead (0: no dead time; tri_dead_time), d_ext (0;
%   the switched IGBT's pulse extension / T, igbt_timing).

    lg = gssam_leg(p);
    leg = tri_leg(p);
    tp.n_phases = p.n_phases;
    tp.T = p.T;  tp.L = p.L;  tp.C = load_capacitance(p);  tp.ESR = p.ESR;
    tp.pL = leg.pL;  tp.qL = leg.qL;  tp.pC = leg.pC;  tp.qC = leg.qC;
    tp.pLr = leg.pLr;  tp.qLr = leg.qLr;           % the same with the current against the power flow (mode 3, #68)
    tp.t0 = (0:p.n_phases - 1).'*p.T/p.n_phases + t_delay;   % pulse start of each phase in its period
    tp.h = p.T/p.n_phases;                         % one phase latches its duty every h
    tp.src_lv = lg.src_lv;  tp.i_dir = lg.i_dir;  tp.u_low = lg.u_low;
    tp.dcm = double(converter_mode(p).gating ~= "Complementary");   % the current can stop at zero
    tp.R_load = p.R_load;
    tp.current_load = 0;  tp.I_load0 = 0;
    tp.V_src = source_voltage(p);
    tp.VD = p.VD;
    tp.vi_ratio = p.VI/p.VD;                       % IGBT threshold on the VD input (dcm_leg's rows have it too)
    tp.T_sensor = p.T_sensor;
    tp.jump = 1;
    tp.t_dead = 0;
    tp.d_ext = 0;                                  % pulse extension / T of the switched IGBT (igbt_timing, single switch)
    tp.x0 = zeros(p.n_phases + 1, 1);
end

function leg = tri_leg(p)
%TRI_LEG Switched-leg coefficients of the triangle model, from the DCM plants' leg (dcm_leg).
%   leg = TRI_LEG(p) (p from converter_params) returns, for the states [z_1..z_n, V_load]
%   (z = i_dir*IL, the power-flow direction) and inputs [V_src, VD, I_load], the leg equations
%       L dz/dt = (pL + u qL) * [z, V_load, V_src, VD]
%       C dV_load/dt = sum (pC + u qC) z - I_load - V_load/R_load
%   u = 1 while the switched device (low IGBT if leg.u_low, else high) conducts, u = 0 while the
%   other device does, with the current in its power-flow direction (z > 0): the two conduction
%   states of dcm_leg that a CCM period goes through. One leg for PWL, GSSAM_DCM and the Triangle.
%   leg.pLr, leg.qLr: the same with the current against the power flow (z < 0, complementary gating).
%   The same numbers as the order-0 GSSAM's leg (gssam_matrices at d = 0 and 1; checked 2026-12-14).

    dl = dcm_leg(p);
    s = dl.i_dir;
    if dl.u_low
        on = dl.LOW_POS*(s > 0) + dl.LOW_NEG*(s < 0);
        off = dl.HIGH_POS*(s > 0) + dl.HIGH_NEG*(s < 0);
    else
        on = dl.HIGH_POS*(s > 0) + dl.HIGH_NEG*(s < 0);
        off = dl.LOW_POS*(s > 0) + dl.LOW_NEG*(s < 0);
    end
    to_z = diag([s, 1, 1, 1]);                     % L di/dt = VL [i; ...], i = s z: L dz/dt = s VL [s z; ...]
    leg.pL = s*dl.VL(off, :)*to_z;
    leg.qL = s*dl.VL(on, :)*to_z - leg.pL;
    leg.pC = s*dl.IC(off);                         % C dV_load/dt gets IC i = IC s z from the phase
    leg.qC = s*dl.IC(on) - leg.pC;
    % complementary gating, current against the power flow (z < 0): the other device of each switch
    % position conducts (low IGBT <-> low diode, high diode <-> high IGBT), so the drops change sign (#68)
    if dl.u_low
        on_r = dl.LOW_POS*(s < 0) + dl.LOW_NEG*(s > 0);
        off_r = dl.HIGH_POS*(s < 0) + dl.HIGH_NEG*(s > 0);
    else
        on_r = dl.HIGH_POS*(s < 0) + dl.HIGH_NEG*(s > 0);
        off_r = dl.LOW_POS*(s < 0) + dl.LOW_NEG*(s > 0);
    end
    leg.pLr = s*dl.VL(off_r, :)*to_z;
    leg.qLr = s*dl.VL(on_r, :)*to_z - leg.pLr;
end
