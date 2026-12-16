function [d, sh] = tri_dead_time(tp, d, z_start, x, u, mode)
%TRI_DEAD_TIME Effective duty and pulse shift of one phase for its next period (complementary gates).
%   [d, sh] = TRI_DEAD_TIME(tp, d, z_start, x, u): d the low IGBT's commanded duty (D_bot, with the
%   Controller's compensation in it), z_start = i_dir*IL at the pulse start (the rebuilt current at
%   the latch), x = [z0; V_load] (the phase's mean state and the load-side voltage), u = [V_src; VD; I_load].
%   As the switching plants' gates (dcm_gates), from the pulse anchor: none [0, t_dead), low [t_dead, D T),
%   none [D T, D T + t_dead), high [D T + t_dead, T). The period is walked with the bus voltages held,
%   L di/dt = v - R i in each segment (R = -pL(1), exponential pieces: near zero current the crossing times
%   are sensitive to the drop), each segment's source voltage v set by the gate and the current's sign
%   (IL: LV -> switch node):
%     low gate:  IL > 0 low IGBT V_LV - VI,     IL < 0 low diode V_LV + VD
%     high gate: IL > 0 high diode V_LV - V_HV - VD, IL < 0 high IGBT V_LV - V_HV + VI  (VI = tp.vi_ratio*VD)
%     no gate:   IL > 0 high diode,              IL < 0 low diode, IL = 0 idle (both diodes block: 0)
%   A current reaching zero continues through the other device with a gate, and idles without one (until
%   the next gate). The period's mean inductor voltage <v_L> maps onto the averaged leg's own linear
%   v_L(u) = a + b u (tp.pL, tp.qL at zero current; its R z0 term stays in the rows): d_eff = (<v> - a)/b,
%   the duty that keeps the volt-seconds of the averaged rows (mode 3: tp.pLr, tp.qLr, the rows of a current against the
%   power flow; with the power-flow rows the drops' sign error went into d_eff and from there into the bus charge, #68). sh: the time the first dead interval spends before the low-like
%   state, weighted by (1 - u) of its segments (0 when it starts on the low diode).
%   Limits: one sign far from zero at both edges: d -/+ t_dead/T (and the diode drops) for IL > 0 / < 0, a
%   triangle crossing zero far from the edges: d. Near zero the idle makes it continuous and self-limiting
%   (the current after an idle edge is 0 whatever it was before). Left out: the node's swing through the
%   devices' capacitances, the idle's flat segment in the period shape (a straight triangle with d_eff) and
%   its missing charge on the switched bus. tp.t_dead = 0 (Low / High gating, or a plant run without dead
%   time): d and sh = 0 unchanged.

    sh = 0;
    if tp.t_dead <= 0
        return
    end
    T = tp.T;  L = tp.L;  td = tp.t_dead;
    D = min(max(d, td/T), 1 - td/T);               % edges in order, as dcm_gates
    V_lv = x(2);  V_hv = u(1);
    if tp.src_lv
        V_lv = u(1);  V_hv = x(2);
    end
    VD = u(2);
    w0 = [0; x(2); u(1); u(2)];
    pL = tp.pL;  qL = tp.qL;
    if mode == 3                                   % the phase's rows (tri_mode): current against the power flow
        pL = tp.pLr;  qL = tp.qLr;
    end
    a = tp.i_dir*(pL*w0);                          % averaged leg: v_L(u) = a + b u (IL terms)
    b = tp.i_dir*(qL*w0);
    VI = tp.vi_ratio*VD;                           % IGBT threshold
    v = [V_lv - VI, V_lv + VD, V_lv - V_hv - VD, V_lv - V_hv + VI];   % low IGBT, low diode, high diode, high IGBT
    R = max(-pL(1), 0);                            % the phase's series resistance (R_L + device)

    t_iv = [td, D*T - td, td, (1 - D)*T - td];     % none, low, none, high
    g_iv = [0, 1, 0, 2];
    i = tp.i_dir*z_start;
    vs = 0;
    for j = 1:4
        t_left = t_iv(j);
        for m = 1:4                                % at most one crossing and an idle per interval
            if t_left <= 0
                break
            end
            vj = segment_voltage(g_iv(j), i, v);
            if vj == 0                             % idle to the end of the dead interval
                if j == 1, sh = sh + t_left*(1 - min(max(-a/b, 0), 1)); end
                break
            end
            dt = t_left;
            tz = zero_time(i, vj, R, L);
            cross = tz < t_left;
            if cross
                dt = tz;
            end
            vs = vs + vj*dt;
            if j == 1 && vj ~= v(2)                % before the low-like state
                sh = sh + dt*(1 - min(max((vj - a)/b, 0), 1));
            end
            i = current_after(i, vj, R, L, dt);
            if cross
                i = 0;
            end
            t_left = t_left - dt;
        end
    end
    if segment_voltage(0, tp.i_dir*z_start, v) == v(2)
        sh = 0;                                    % the low-like state starts at the anchor
    end
    if b ~= 0
        d = (vs/T - a)/b;
    end
end

function vj = segment_voltage(g, i, v)
% inductor voltage of a segment: gate g (0 none, 1 low, 2 high) and the current's sign
    if g == 1
        vj = v(2);
        if i > 0 || (i == 0 && v(1) > 0), vj = v(1); end
    elseif g == 2
        vj = v(4);
        if i > 0 || (i == 0 && v(4) > 0), vj = v(3); end
    else
        vj = 0;
        if i > 0, vj = v(3); elseif i < 0, vj = v(2); end
    end
end

function tz = zero_time(i, vj, R, L)
% time for the current i to reach zero under the inductor source voltage vj with the drop R i (Inf if it does not)
    tz = Inf;
    if i == 0 || sign(vj) == sign(i)
        return
    end
    if R > 0
        tz = L/R*log(1 - i*R/vj);
    else
        tz = -i*L/vj;
    end
end

function i = current_after(i, vj, R, L, dt)
% L di/dt = vj - R i over dt
    if R > 0
        i = vj/R + (i - vj/R)*exp(-R*dt/L);
    else
        i = i + vj*dt/L;
    end
end
