function iv = dcm_intervals(leg, d, predictor, i0, V_load, V_src)
%DCM_INTERVALS Conduction intervals of one phase over its next PWM period.
%   iv = DCM_INTERVALS(leg, d, predictor, i0, V_load, V_src) (leg from dcm_leg) returns the
%   intervals of the phase's period from its pulse start: the first iv.n entries of iv.t0 (start,
%   in [0, T)), iv.dt (length) and iv.s (conduction state, dcm_leg); fixed size (8 entries: at most
%   two per gate interval, split by a zero crossing) for code generation. Gate duty d (dcm_gates),
%   bus voltages held over the period. predictor:
%     1 "ccm"   the current keeps the sign of the power flow (source on LV: positive): every gate-off
%               interval on the diode of that sign, no idle interval. The GSSAM's assumption.
%     2 "edge"  from the phase current i0 at the pulse start (the harmonic model's waveform there):
%               the period is integrated piece by piece in closed form, the current of a single
%               phase being first order with the voltages held, i(t) = i_inf + (i0 - i_inf) e^{-t/tau};
%               a zero crossing ends the piece (gate off: idle until the next turn-on; gate on:
%               the other device of the leg). Gives the extinction time d2 and the dead-time
%               intervals of the actual waveform.
%     3 "average"  from the phase's mean current i0 = <i> (order 0, or the harmonic model's DC
%               coefficient). Low or High gating: the duty-ratio constraint of the full-order averaged
%               model (Sun et al. 2001; Mao et al. 2018 eq. 19): the triangle of peak v_on d T / L
%               whose mean is <i>, d2 = 2 L <i> / (v_on d T) - d, limited to [0, 1 - d] (1 - d: CCM).
%               Complementary gating: the start current whose period ("edge") has the mean <i>
%               (bisection), then "edge".
%   iv.i_end: the current at the end of the period (edge), iv.mean: its mean.

    T = leg.T;  L = leg.L;
    [g0, gate, ng] = dcm_gates(leg, d);
    gend = zeros(1, 4);
    for j = 1:ng
        gend(j) = T;
        if j < ng, gend(j) = g0(j + 1); end
    end
    if leg.src_lv, V_LV = V_src; V_HV = V_load; else, V_LV = V_load; V_HV = V_src; end
    i_dir = leg.i_dir;

    if predictor == 1
        iv = empty_iv();
        for j = 1:ng
            iv = push(iv, g0(j), gend(j) - g0(j), state_of(leg, gate(j), i_dir));
        end
    elseif predictor == 2
        iv = run_period(leg, i0, g0, gate, gend, ng, V_LV, V_HV, V_load, V_src);
    elseif leg.gating ~= leg.COMP
        on = leg.gating;                                % gate code: 1 low, 2 high
        s_on = state_of(leg, on, i_dir);
        v_on = abs(V_LV - (on == 2)*V_HV);
        ia = i_dir*i0;                                  % mean in the power-flow direction
        d2 = 0;
        if ia > 0 && d > 0 && v_on > 0
            d2 = 2*L*ia/(v_on*d*T) - d;
        end
        d2 = min(max(d2, 0), 1 - d);
        t0 = [0; d*T; (d + d2)*T];
        dt = [d*T; d2*T; (1 - d - d2)*T];
        s = [s_on; state_of(leg, 0, i_dir); leg.IDLE];
        iv = empty_iv();
        for j = 1:3
            if dt(j) > 1e-15*T
                iv = push(iv, t0(j), dt(j), s(j));
            end
        end
        iv.mean = i0;
    else
        % start current whose period has the mean i0 (the mean grows with it)
        span = abs(V_HV)*T/L + abs(i0) + 1;
        lo = i0 - span;  hi = i0 + span;
        for it = 1:60
            mid = (lo + hi)/2;
            r = run_period(leg, mid, g0, gate, gend, ng, V_LV, V_HV, V_load, V_src);
            if r.mean < i0, lo = mid; else, hi = mid; end
            if hi - lo < 1e-9*(1 + abs(i0)), break, end
        end
        iv = run_period(leg, (lo + hi)/2, g0, gate, gend, ng, V_LV, V_HV, V_load, V_src);
    end
end

function iv = empty_iv()
    iv = struct('t0', zeros(8, 1), 'dt', zeros(8, 1), 's', zeros(8, 1), 'n', 0, 'i_end', NaN, 'mean', NaN);
end

function iv = push(iv, t0, dt, s)
    if iv.n < 8
        iv.n = iv.n + 1;
        iv.t0(iv.n) = t0;  iv.dt(iv.n) = dt;  iv.s(iv.n) = s;
    else                                                % cannot happen (two pieces per gate interval)
        iv.dt(8) = t0 + dt - iv.t0(8);
    end
end

function s = state_of(leg, g, sgn)
    if g == 1
        s = leg.LOW_POS*(sgn >= 0) + leg.LOW_NEG*(sgn < 0);
    elseif g == 2
        s = leg.HIGH_POS*(sgn > 0) + leg.HIGH_NEG*(sgn <= 0);
    else
        s = leg.HIGH_POS*(sgn > 0) + leg.LOW_NEG*(sgn < 0) + leg.IDLE*(sgn == 0);
    end
end

function iv = run_period(leg, i_start, g0, gate, gend, ng, V_LV, V_HV, V_load, V_src)
    T = leg.T;  L = leg.L;  VD = leg.VD;
    iv = empty_iv();
    i = i_start;  area = 0;
    for j = 1:ng
        t = g0(j);
        while t < gend(j) - 1e-15*T
            % state at the start of this piece
            if gate(j) == 0 && i == 0
                st = leg.IDLE;
            elseif i == 0 && gate(j) == 1
                st = leg.LOW_POS;
            elseif i == 0 && gate(j) == 2
                st = leg.HIGH_NEG;
                if V_LV - V_HV - VD > 0, st = leg.HIGH_POS; end
            else
                st = state_of(leg, gate(j), sign(i));
            end
            h = gend(j) - t;
            if st == leg.IDLE
                iv = push(iv, t, h, st);
                t = gend(j);
                continue
            end
            r = leg.VL(st, :);
            a = r(1)/L;                                 % di/dt = a i + b
            b = (r(2)*V_load + r(3)*V_src + r(4)*VD)/L;
            i_inf = -b/a;
            i_h = i_inf + (i - i_inf)*exp(a*h);
            tc = h;
            if i ~= 0 && sign(i_h) ~= sign(i)           % zero crossing inside
                tc = log(-i_inf/(i - i_inf))/a;
                tc = min(max(tc, 0), h);
                i_h = 0;
            end
            area = area + i_inf*tc + (i - i_inf)*(exp(a*tc) - 1)/a;
            iv = push(iv, t, tc, st);
            i = i_h;  t = t + tc;
        end
    end
    iv.i_end = i;
    iv.mean = area/T;
end
