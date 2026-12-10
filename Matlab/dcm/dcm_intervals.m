function iv = dcm_intervals(p, leg, d, comp, predictor, i0, V_load, V_src)
%DCM_INTERVALS Conduction intervals of one phase over its next PWM period.
%   iv = DCM_INTERVALS(p, leg, d, comp, predictor, i0, V_load, V_src) returns the intervals
%   [start, length] (rows of iv.t0, iv.dt, from the phase's pulse start, [0, T)) and the
%   conduction state of each (iv.s, dcm_leg), for the duty d and dead-time compensation sign
%   comp (dcm_gates), with the bus voltages held over the period. predictor:
%     "ccm"   the current keeps the sign of the power flow (source on LV: positive): every gate-off
%             interval on the diode of that sign, no idle interval. The GSSAM's assumption.
%     "edge"  from the phase current i0 at the pulse start (the harmonic model's waveform there):
%             the period is integrated phase by phase in closed form, the current of a single
%             phase being first order with the voltages held, i(t) = i_inf + (i0 - i_inf) e^{-t/tau};
%             a zero crossing ends the interval (gate off: idle until the next turn-on; gate on:
%             the other device of the leg). Gives the extinction time d2 and the dead-time
%             intervals of the actual waveform.
%     "average"  from the phase's mean current i0 = <i> (order 0, or the harmonic model's DC
%             coefficient). Low or High gating: the duty-ratio constraint of the full-order averaged
%             model (Sun et al. 2001; Mao et al. 2018 eq. 19): the triangle of peak v_on d T / L
%             whose mean is <i>, d2 = 2 L <i> / (v_on d T) - d, limited to [0, 1 - d] (1 - d: CCM).
%             Complementary gating: the start current whose period ("edge") has the mean <i>
%             (bisection), then "edge".
%   iv.i_end: the current at the end of the period (edge), iv.mean: its mean.

    T = p.T;  L = p.L;
    [g0, gate] = dcm_gates(p, leg, d, comp);
    gend = [g0(2:end), T];
    if leg.src_lv, V_LV = V_src; V_HV = V_load; else, V_LV = V_load; V_HV = V_src; end
    i_dir = 2*leg.src_lv - 1;

    switch predictor
        case "ccm"
            s = zeros(size(gate));
            for j = 1:numel(gate)
                s(j) = state_of(gate(j), i_dir);
            end
            iv = struct('t0', g0(:), 'dt', (gend - g0).', 's', s(:), 'i_end', NaN, 'mean', NaN);
        case "edge"
            iv = run_period(i0);
        case "average"
            if leg.gating ~= "Complementary"
                on = 1 + (leg.gating == "High");               % gate code
                s_on = state_of(on, i_dir);
                v_on = abs(V_LV - (leg.gating == "High")*V_HV);
                ia = i_dir*i0;                                  % mean in the power-flow direction
                d2 = 0;
                if ia > 0 && d > 0 && v_on > 0
                    d2 = 2*L*ia/(v_on*d*T) - d;
                end
                d2 = min(max(d2, 0), 1 - d);
                t0 = [0; d*T; (d + d2)*T];
                dt = [d*T; d2*T; (1 - d - d2)*T];
                s = [s_on; state_of(0, i_dir); leg.IDLE];
                keep = dt > 1e-15*T;
                iv = struct('t0', t0(keep), 'dt', dt(keep), 's', s(keep), 'i_end', NaN, 'mean', i0);
            else
                % start current whose period has the mean i0 (the mean grows with it)
                span = abs(V_HV)*T/L + abs(i0) + 1;
                lo = i0 - span;  hi = i0 + span;
                for it = 1:60
                    mid = (lo + hi)/2;
                    r = run_period(mid);
                    if r.mean < i0, lo = mid; else, hi = mid; end
                    if hi - lo < 1e-9*(1 + abs(i0)), break, end
                end
                iv = run_period((lo + hi)/2);
            end
    end

    % -------------------------------------------------------------------------------------
    function s = state_of(g, sgn)
        if g == 1
            s = leg.LOW_POS*(sgn >= 0) + leg.LOW_NEG*(sgn < 0);
        elseif g == 2
            s = leg.HIGH_POS*(sgn > 0) + leg.HIGH_NEG*(sgn <= 0);
        else
            s = leg.HIGH_POS*(sgn > 0) + leg.LOW_NEG*(sgn < 0) + leg.IDLE*(sgn == 0);
        end
    end
    function r = run_period(i_start)
        t0 = [];  dt = [];  s = [];  i = i_start;  area = 0;
        for j = 1:numel(gate)
            t = g0(j);
            while t < gend(j) - 1e-15*T
                % state at the start of this piece
                if gate(j) == 0 && i == 0
                    st = leg.IDLE;
                elseif i == 0 && gate(j) == 1
                    st = leg.LOW_POS;
                elseif i == 0 && gate(j) == 2
                    st = leg.HIGH_NEG;
                    if V_LV - V_HV - p.VD > 0, st = leg.HIGH_POS; end
                else
                    st = state_of(gate(j), sign(i));
                end
                h = gend(j) - t;
                if st == leg.IDLE
                    t0(end + 1) = t; dt(end + 1) = h; s(end + 1) = st; %#ok<AGROW>
                    t = gend(j);
                    continue
                end
                r = leg.VL(st, :);
                a = r(1)/L;                                 % di/dt = a i + b
                b = (r(2)*V_load + r(3)*V_src + r(4)*p.VD)/L;
                i_inf = -b/a;
                i_h = i_inf + (i - i_inf)*exp(a*h);
                tc = h;
                if i ~= 0 && sign(i_h) ~= sign(i)          % zero crossing inside
                    tc = log(-i_inf/(i - i_inf))/a;
                    tc = min(max(tc, 0), h);
                    i_h = 0;
                end
                area = area + i_inf*tc + (i - i_inf)*(exp(a*tc) - 1)/a;
                t0(end + 1) = t; dt(end + 1) = tc; s(end + 1) = st; %#ok<AGROW>
                i = i_h;  t = t + tc;
            end
        end
        r = struct('t0', t0(:), 'dt', dt(:), 's', s(:), 'i_end', i, 'mean', area/T);
    end
end
