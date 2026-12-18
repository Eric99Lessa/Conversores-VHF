function [s, Y] = pwl_step(s, t, D_bot, D_top, pwl_p)
%PWL_STEP The PWL plant (block Plant / PWL / PWL converter) over one step h = T/3 from the sample t.
%   [s, Y] = PWL_STEP(s, t, D_bot, D_top, pwl_p) moves the state s (pwl_state) exactly to the
%   samples t, t + T_sensor, ..., t + (ns - 1)T_sensor (ns = pwl_p.ns samples per step) and returns
%   the meas bus of half_bridge_3ph there, [IL; V_LV; V_HV; I_LV; I_HV] (columns). Every step one
%   phase starts its period, at t + t_gate_delay: a phase whose pulse starts in (s.t, t1] latches
%   the gate duty of this sample (the MCPWM: the duty written at the last control update, a
%   multiple of h). The switched duty is D_bot (pwl_p.u_low) or D_top (buck), the Controller's gate
%   duty with its dead-time compensation. pwl_p = dcm_leg(p) plus x0, T_sensor, ns.
%   t <= 0 starts a new run (pwl_state with this duty). Code-generation compatible: the block runs
%   it compiled.
%
%   Between events every phase is in one conduction state of dcm_leg (low / high device, either
%   current sign, or idle at zero current) and the solution is a matrix exponential. Events: the
%   gate edges (dcm_gates) and the zero crossings of a phase current (Newton inside a bisection
%   bracket on the exact solution). At a crossing with no gate the current stays at zero (DCM);
%   with a gate it continues through the other device of that leg. Dead time: the diode of the
%   current's sign conducts, and a current that reaches zero inside it stays there until the next
%   turn-on or until the high diode is forward-biased (V_LV > V_HV + VD, checked at each event and
%   sample: the onset is late by at most T_sensor). Bus voltages: the source one is s.V_src (pwl_state: leg.V_src; the block sets it from
%   its input every call), the load one v_C (the state) + ESR*i_C (dcm_bus; s.V_bus at the last sample) (resistor
%   leg.R_load, plus the current s.I_load: pwl_state: leg.I_load0; the block sets it every call with
%   leg.current_load). Validated against Simscape in the DCM study (Matlab/dcm/docs).

    leg = pwl_p;
    n = leg.n_phases;
    d = D_top(:);
    if leg.u_low
        d = D_bot(:);
    end
    if t <= 0
        s = pwl_state(leg, leg.x0, d);
    end
    Y = zeros(n + 4, leg.ns);
    for m = 1:leg.ns
        s = advance(s, t + (m - 1)*leg.T_sensor, d, leg);
        [Y(:, m), s] = meas(s, leg);
    end
end

function s = advance(s, t1, d, leg)
    n = leg.n_phases;  tol = 1e-12*leg.T;
    st = zeros(n, 1);
    while s.t < t1 - tol
        t_next = t1;
        for k = 1:n
            for j = 1:s.sched_n(k)                      % next gate edge (schedule in order)
                if s.sched_t(k, j) > s.t + tol
                    t_next = min(t_next, s.sched_t(k, j));
                    break
                end
            end
            t_next = min(t_next, s.next_start(k));
        end
        dt = t_next - s.t;
        for k = 1:n
            [st(k), s] = conduction(s, k, leg);
        end
        A = interval_matrix(st, s.V_src, s.I_load, leg);
        z1 = expmv(A, dt, s.z);
        % zero crossings: the first one ends the interval
        tc = dt;  kc = 0;
        for k = 1:n
            if ~s.idle(k) && (s.z(k)*z1(k) < 0 || (z1(k) == 0 && s.z(k) ~= 0))
                tau = crossing_time(A, s.z, z1(k), dt, k);
                if tau < tc, tc = tau; kc = k; end
            end
        end
        if kc > 0
            dt = tc;  t_next = s.t + dt;
            z1 = expmv(A, dt, s.z);
            z1(kc) = 0;
            if gate_of(s, kc, s.t + 0.5*dt) == 0        % no gate: the diode blocks, idle
                s.idle(kc) = true;
            end
        end
        s.z = z1;
        s.t = t_next;
        [Kv, kv] = dcm_bus(leg.IC(st), leg);           % bus voltage at the event (the diode test)
        s.V_bus = Kv*s.z(1:n + 1) + kv*s.I_load;
        for k = 1:n                                     % periods starting now
            if abs(s.t - s.next_start(k)) < tol
                [t0, gate, ng] = dcm_gates(leg, d(k));
                s.sched_t(k, :) = s.next_start(k) + t0;
                s.sched_g(k, :) = gate;
                s.sched_n(k) = ng;
                s.next_start(k) = s.next_start(k) + leg.T;
            end
        end
        for k = 1:n                                     % a gate turning on releases an idle phase
            if s.idle(k) && gate_of(s, k, s.t + tol) ~= 0
                s.idle(k) = false;
            end
        end
    end
    s.t = max(s.t, t1);
end

function [y, s] = meas(s, leg)
    n = leg.n_phases;
    IL = s.z(1:n);
    on_hv = zeros(n, 1);
    ic = zeros(n, 1);
    for k = 1:n
        [c, s] = conduction(s, k, leg);
        on_hv(k) = leg.on_hv(c);
        ic(k) = leg.IC(c);
    end
    [Kv, kv] = dcm_bus(ic, leg);
    V_load = Kv*s.z(1:n + 1) + kv*s.I_load;     % bus voltage (ESR)
    s.V_bus = V_load;
    I_load = V_load/leg.R_load + s.I_load;
    if leg.src_lv
        V_LV = s.V_src;  V_HV = V_load;  I_LV = -sum(IL);  I_HV = I_load;
    else
        V_LV = V_load;  V_HV = s.V_src;  I_LV = I_load;  I_HV = sum(on_hv.*IL);
    end
    y = [IL; V_LV; V_HV; I_LV; I_HV];
end

function g = gate_of(s, k, tt)
    % gate of phase k at tt; before this period's first edge: the tail of the previous one
    ns = s.sched_n(k);
    g = s.sched_g(k, ns);
    for j = 1:ns
        if s.sched_t(k, j) <= tt
            g = s.sched_g(k, j);
        end
    end
end

function [c, s] = conduction(s, k, leg)
    V_load = s.V_bus;                                   % the bus voltage at the last event / sample
    if leg.src_lv, V_LV = s.V_src; V_HV = V_load; else, V_LV = V_load; V_HV = s.V_src; end
    g = gate_of(s, k, s.t + 1e-12*leg.T);
    i = s.z(k);
    fwd = V_LV - V_HV - leg.VD > 0;                     % the high diode is forward-biased at i = 0
    if s.idle(k) && g == 0
        if fwd
            c = leg.HIGH_POS;  s.idle(k) = false;       % it turns on by itself (#59)
        else
            c = leg.IDLE;
        end
        return
    end
    if g == 1
        if i < 0, c = leg.LOW_NEG; else, c = leg.LOW_POS; end
    elseif g == 2
        if i > 0 || (i == 0 && fwd)
            c = leg.HIGH_POS;
        elseif i < 0 || V_LV - V_HV + leg.VL(leg.HIGH_NEG, 4)*leg.VD < 0   % beyond the IGBT's threshold VI: else the
            % current stays at 0 (without VI: reversed and back at once, an endless loop; 2026-12-18)
            c = leg.HIGH_NEG;
        else
            c = leg.IDLE;
        end
    else
        if i > 0 || (i == 0 && fwd), c = leg.HIGH_POS; elseif i < 0, c = leg.LOW_NEG; else, c = leg.IDLE; end
    end
    if c == leg.IDLE, s.idle(k) = true; end
end

function A = interval_matrix(st, V_src, I_load, leg)
    % z = [i_1..i_n; v_C; 1]; the inductors see the bus voltage V_load = Kv*[i; v_C] + kv*I_load
    % (dcm_bus: the capacitor's ESR), the capacitor gets i_C = (V_load - v_C)/ESR
    n = leg.n_phases;
    A = zeros(n + 2);
    iv = n + 1;
    ic = leg.IC(st);
    [Kv, kv] = dcm_bus(ic, leg);
    g = 1/(1 + leg.ESR/leg.R_load);
    for k = 1:n
        r = leg.VL(st(k), :);
        A(k, k) = r(1)/leg.L;
        A(k, 1:iv) = A(k, 1:iv) + r(2)/leg.L*Kv;
        A(k, n + 2) = (r(3)*V_src + r(4)*leg.VD + r(2)*kv*I_load)/leg.L;
        A(iv, k) = g*ic(k)/leg.C;
    end
    A(iv, iv) = -g/(leg.R_load*leg.C);
    A(iv, n + 2) = -g*I_load/leg.C;         % current load (0 with the resistor alone)
end

function tau = crossing_time(A, z0, zk_end, h, k)
    % Newton on i_k(tau) = e_k' e^{A tau} z0 (derivative A(k,:) e^{A tau} z0), from the linear
    % interpolation, kept inside the bisection bracket [lo, hi] of [0, h]
    if zk_end == 0 || sign(zk_end) == sign(z0(k))
        tau = h;
        return
    end
    tau = h*z0(k)/(z0(k) - zk_end);
    lo = 0;  hi = h;
    for it = 1:30
        zt = expmv(A, tau, z0);
        v = zt(k);
        if sign(v) == sign(z0(k)), lo = tau; else, hi = tau; end
        tau_new = tau - v/(A(k, :)*zt);
        if ~(tau_new > lo && tau_new < hi), tau_new = (lo + hi)/2; end
        if abs(tau_new - tau) < 1e-9*h, tau = tau_new; break, end
        tau = tau_new;
    end
end

function z = expmv(A, h, z)
    % e^{A h} z to rounding: the Taylor series on the vector (5 x 5 products only with z, not the matrix
    % exponential), in sub-steps with norm(A*h) <= 1, stopped when a term no longer changes the sum
    ns = max(1, ceil(norm(A, 1)*h));
    h = h/ns;
    for m = 1:ns
        term = z;
        for k = 1:25
            term = A*term*(h/k);
            z = z + term;
            if sum(abs(term)) <= 1e-17*sum(abs(z)), break, end
        end
    end
end
