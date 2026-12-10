function res = dcm_exact(p, options)
%DCM_EXACT Exact event-driven simulation of the switched converter, with zero-current intervals.
%   res = DCM_EXACT(p) simulates the 3-phase interleaved leg of converter_params(p) (DC source
%   and resistor load) as a piecewise-linear circuit: in each interval every phase is in one
%   conduction state of dcm_leg (low / high device, either current sign, or idle at zero current)
%   and the solution is a matrix exponential. Intervals end at the gate edges (dcm_gates, phase
%   i's period starting at (i-1)T/3 + t_gate_delay) and at the zero crossings of a phase current
%   (found by root finding on the exact solution): with no gate the current then stays at zero
%   (DCM), with a gate it continues through the other device of that leg. Dead time: the diode
%   of the current's sign conducts, and a current that reaches zero inside the dead time stays
%   there until the next turn-on.
%
%   The duty command follows p.duty_profile (duty_profiles; else p.d0): the value at the last
%   control update k*p.T_ctrl, latched by each phase at its pulse start, as the
%   interleaved_3ph_converter model. Complementary gating: the controller's dead-time compensation
%   (DeadTimeComp, default true, as the switching plants of simulate_converter): D_top = d_top -
%   sign(IL)*t_dead/T with the sign of the phase's mean current over the last PWM period,
%   updated every T_ctrl (the controller uses its filtered estimate: close to it).
%
%   Options:
%     x0          initial [IL_1; IL_2; IL_3; V_load] (default: the periodic steady state at p.d0,
%                 from a pre-run of PreRun seconds)
%     PreRun      [s] pre-run for the default x0 (default 0.3)
%     LogWindows  [t_start t_end] rows: dense output (every T/LogPoints) inside them
%     LogPoints   points per period in the windows (default 100)
%     DeadTimeComp  see above
%   res.t_avg (period centres), res.IL_avg (n x 3), res.V_avg: means over each period
%   [kT, (k+1)T); res.idle (n x 3): fraction of each period a phase spends idle at zero current;
%   res.win.t, .IL, .V: dense output; res.x_end; res.n_expm (matrix exponentials, the cost),
%   res.exec_time [s].

    arguments
        p (1,1) struct
        options.x0 (:,1) double = []
        options.PreRun (1,1) double = 0.3
        options.LogWindows (:,2) double = zeros(0, 2)
        options.LogPoints (1,1) double = 100
        options.DeadTimeComp (1,1) logical = true
    end

    leg = dcm_leg(p);
    nph = p.n_phases;
    V_src = p.("V_" + bus_sides(p));
    comp_on = options.DeadTimeComp && leg.gating == "Complementary";

    x0 = options.x0;
    if isempty(x0)
        pre = p;
        pre = rmfield_if(pre, 'duty_profile');
        pre.t_end = round(options.PreRun/p.T)*p.T;
        r0 = dcm_exact(pre, x0=initial_guess(p, leg, V_src), DeadTimeComp=options.DeadTimeComp);
        x0 = r0.x_end;
    end

    tic;
    T = p.T;  L = p.L;  C = leg.C;
    n_per = round(p.t_end/T);
    t_end = n_per*T;
    z = [x0(:); 1];                               % [i_1..i_n, V_load, 1]
    idle = false(1, nph);                         % phase at zero current, no conduction
    for k = 1:nph
        idle(k) = z(k) == 0;
    end

    % per-phase gate schedule: absolute edge times of the current period and the next start
    t_ph = (0:nph - 1)*T/nph + p.t_gate_delay;    % first pulse start in [0, T)
    sched = cell(1, nph);                         % [t_start; gate] of the intervals in progress
    next_start = t_ph;
    comp = zeros(1, nph);
    last_mean = x0(1:nph).';                       % last period means (dead-time compensation)
    if comp_on, comp = sign(last_mean); end
    for k = 1:nph                                 % the period in progress at t = 0 (started at t_ph - T)
        sched{k} = period_schedule(next_start(k) - T, k);
    end

    % log
    t_avg = ((0:n_per - 1) + 0.5)*T;
    X_avg = zeros(n_per, nph + 1);
    idle_t = zeros(n_per, nph);
    win = options.LogWindows;
    dt_log = T/options.LogPoints;
    t_log = [];
    for w = 1:size(win, 1)
        t_log = [t_log, win(w, 1):dt_log:win(w, 2)]; %#ok<AGROW>
    end
    t_log = unique(t_log(t_log <= t_end));
    Z_log = zeros(numel(t_log), nph + 1);
    i_log = 1;
    n_expm = 0;

    t = 0;  per = 1;  acc = zeros(nph + 2, 1);  acc_idle = zeros(1, nph);
    next_ctrl = p.T_ctrl;
    while per <= n_per
        % next event: gate edge, period boundary, log point, control update
        t_edge = inf;
        for k = 1:nph
            s = sched{k};
            later = s(1, s(1, :) > t + 1e-15);
            if isempty(later), later = next_start(k); end
            t_edge = min([t_edge, later(1), next_start(k)]);
        end
        t_next = min([t_edge, per*T, next_ctrl]);
        if i_log <= numel(t_log), t_next = min(t_next, t_log(i_log)); end
        dt = t_next - t;

        % conduction state of each phase, matrix of the interval
        st = zeros(1, nph);
        for k = 1:nph
            st(k) = conduction(k);
        end
        A = interval_matrix(st);
        if dt > 0
            [Phi, Gam] = flow(A, dt);
            z1 = Phi*z;
            % zero crossings (the first one ends the interval)
            cross = find(~idle(:) & (z(1:nph).*z1(1:nph) < 0 | (z1(1:nph) == 0 & z(1:nph) ~= 0)));
            if ~isempty(cross)
                tc = dt;  kc = 0;
                for k = cross(:).'
                    tau = crossing_time(A, z, z1(k), dt, k);
                    if tau < tc, tc = tau; kc = k; end
                end
                dt = tc;  t_next = t + dt;
                [Phi, Gam] = flow(A, dt);
                z1 = Phi*z;
                z1(kc) = 0;
                if gate_of(kc, t + 0.5*dt) == 0   % no gate: the diode blocks, idle
                    idle(kc) = true;
                end
            end
            acc = acc + Gam*z;
            acc_idle = acc_idle + idle_flags(st)*dt;
            z = z1;
        end
        t = t_next;

        % period boundary: means
        if abs(t - per*T) < 1e-12*T
            X_avg(per, :) = acc(1:nph + 1).'/T;
            idle_t(per, :) = acc_idle/T;
            last_mean = X_avg(per, 1:nph);
            acc(:) = 0;  acc_idle(:) = 0;
            per = per + 1;
        end
        if abs(t - next_ctrl) < 1e-12*T
            if comp_on, comp = sign(last_mean); end
            next_ctrl = next_ctrl + p.T_ctrl;
        end
        while i_log <= numel(t_log) && abs(t - t_log(i_log)) < 1e-12*T
            Z_log(i_log, :) = z(1:nph + 1).';
            i_log = i_log + 1;
        end
        % new periods of the phases starting now
        for k = 1:nph
            if abs(t - next_start(k)) < 1e-12*T
                sched{k} = period_schedule(next_start(k), k);
                next_start(k) = next_start(k) + T;
            end
        end
        % a gate turning on releases an idle phase
        for k = 1:nph
            if idle(k) && gate_of(k, t + 1e-15) ~= 0
                idle(k) = false;
            end
        end
    end

    res.t_avg = t_avg(:);
    res.IL_avg = X_avg(:, 1:nph);
    res.V_avg = X_avg(:, nph + 1);
    res.idle = idle_t;
    res.win.t = t_log(:);
    res.win.IL = Z_log(:, 1:nph);
    res.win.V = Z_log(:, nph + 1);
    res.x_end = z(1:nph + 1);
    res.n_expm = n_expm;
    res.exec_time = toc;

    % ---------------------------------------------------------------------------------------
    function s = period_schedule(t_start, k)
        d = duty_at(t_start);
        [t0, gate] = dcm_gates(p, leg, d(min(k, numel(d))), comp(k));
        s = [t_start + t0; gate];
    end
    function d = duty_at(t_start)
        d = p.d0;
        if isfield(p, 'duty_profile') && ~isempty(p.duty_profile)
            t_upd = floor(t_start/p.T_ctrl + 1e-9)*p.T_ctrl;    % last control update
            j = find(p.duty_profile.t <= t_upd, 1, 'last');
            if ~isempty(j), d = p.duty_profile.d(j, :); end
        end
    end
    function g = gate_of(k, tt)
        s = sched{k};
        j = find(s(1, :) <= tt, 1, 'last');
        if isempty(j)
            g = s(2, end);                        % before this period: tail of the previous one
        else
            g = s(2, j);
        end
    end
    function s = conduction(k)
        V_load = z(nph + 1);
        if leg.src_lv, V_LV = V_src; V_HV = V_load; else, V_LV = V_load; V_HV = V_src; end
        g = gate_of(k, t + 1e-15);
        i = z(k);
        if idle(k) && g == 0
            s = leg.IDLE;
            return
        end
        if g == 1
            if i < 0, s = leg.LOW_NEG; else, s = leg.LOW_POS; end
        elseif g == 2
            if i > 0 || (i == 0 && V_LV - V_HV - p.VD > 0)
                s = leg.HIGH_POS;
            elseif i < 0 || V_LV - V_HV < 0
                s = leg.HIGH_NEG;
            else
                s = leg.IDLE;
            end
        else
            if i > 0, s = leg.HIGH_POS; elseif i < 0, s = leg.LOW_NEG; else, s = leg.IDLE; end
        end
        if s == leg.IDLE, idle(k) = true; end
    end
    function f = idle_flags(st)
        f = double(st == leg.IDLE);
    end
    function A = interval_matrix(st)
        A = zeros(nph + 2);
        iv = nph + 1;
        for k = 1:nph
            r = leg.VL(st(k), :);
            A(k, k) = r(1)/L;
            A(k, iv) = r(2)/L;
            A(k, end) = (r(3)*V_src + r(4)*p.VD)/L;
            A(iv, k) = leg.IC(st(k))/C;
        end
        A(iv, iv) = -1/(p.R_load*C);
    end
    function [Phi, Gam] = flow(A, h)
        n = size(A, 1);
        E = small_expm([A, eye(n); zeros(n, 2*n)]*h);    % Van Loan: e^{Ah} and its integral
        Phi = E(1:n, 1:n);
        Gam = E(1:n, n + 1:end);
        n_expm = n_expm + 1;
    end
    function tau = crossing_time(A, z0, zk_end, h, k)
        % Newton on i_k(tau) = e_k' e^{A tau} z0 (derivative A(k,:) e^{A tau} z0), from the
        % linear interpolation, kept inside [0, h]; rounding at the end: tau = h
        if zk_end == 0 || sign(zk_end) == sign(z0(k))
            tau = h;
            return
        end
        tau = h*z0(k)/(z0(k) - zk_end);
        lo = 0;  hi = h;
        for it = 1:30
            zt = small_expm(A*tau)*z0;
            n_expm = n_expm + 1;
            v = zt(k);
            if sign(v) == sign(z0(k)), lo = tau; else, hi = tau; end
            step = v/(A(k, :)*zt);
            tau_new = tau - step;
            if ~(tau_new > lo && tau_new < hi), tau_new = (lo + hi)/2; end
            if abs(tau_new - tau) < 1e-9*h, tau = tau_new; break, end
            tau = tau_new;
        end
    end
end

function E = small_expm(M)
%SMALL_EXPM Matrix exponential of a small matrix: scaling and squaring with a degree-18 Taylor
%   series (truncation below 1e-16 once the norm is scaled under 1). MATLAB's expm gives the same
%   to rounding but its parameter selection costs ~10x more on 5x5 / 10x10 matrices.
    nrm = norm(M, 1);
    s = max(0, ceil(log2(nrm)) + 1);
    M = M/2^s;
    n = size(M, 1);
    E = eye(n);  P = eye(n);
    for k = 1:18
        P = P*M/k;
        E = E + P;
    end
    for k = 1:s
        E = E*E;
    end
end

function x0 = initial_guess(p, leg, V_src)
%INITIAL_GUESS Ideal CCM steady state, the start of the pre-run.
    d = p.d0;
    switch leg.gating
        case "Low",  M = 1/(1 - d);               % boost
        case "High", M = d;                       % buck
        otherwise
            if leg.src_lv, M = 1/(1 - d); else, M = 1 - d; end
    end
    if leg.src_lv
        V = V_src*M;  i = V^2/p.R_load/V_src/p.n_phases;
    else
        V = V_src*M;  i = -V/p.R_load/p.n_phases;
    end
    x0 = [i*ones(p.n_phases, 1); V];
end

function s = rmfield_if(s, f)
    if isfield(s, f), s = rmfield(s, f); end
end
