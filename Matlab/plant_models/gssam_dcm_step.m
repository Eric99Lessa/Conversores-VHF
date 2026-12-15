function x_next = gssam_dcm_step(t, d, u, x, gssam_p)
%GSSAM_DCM_STEP State of the GSSAM_DCM plant (block State update / DCM step) at the next sample.
%   x_next = GSSAM_DCM_STEP(t, d, u, x, gssam_p): the harmonic state x (the GSSAM's: current states
%   i_dir*IL, then the load-side voltage; order gssam_p.order) at t + gssam_p.T_sensor, the exact
%   step of x_dot = A x + B u with A held over the sample (u = [V_src; VD; I_load], Inputs u). A has
%   one indicator function per conduction interval of each phase (dcm_phase_matrices: idle
%   intervals drop out, dead-time intervals on the diode of the current's sign), so it depends on
%   the state:
%     - every h = gssam_p.h (T/3) one phase starts its period (pulse start t + t_gate_delay): it
%       latches its gate duty d(k) (the GSSAM's per-phase latched duty: D_bot, or D_top in the buck,
%       with the Controller's dead-time compensation) and gets its intervals from dcm_intervals with
%       the predictor gssam_p.dcm_predictor (1 "ccm", 2 "edge", 3 "average"; edge: from the
%       waveform's current at the pulse start; average: from the phase's mean current, Sun et al.)
%     - with gssam_p.dcm_substeps > 1, every phase is predicted again dcm_substeps times per h
%       (the "average" predictor needs it, see Matlab/dcm/LEARNINGS.md)
%   Only the blocks of a phase whose intervals changed are rebuilt. The step itself, by cost:
%     - a set of intervals seen before (among the last cached): x+ = Phi x + G u, Phi and G
%       from one expm of the Van Loan matrix, built the second time the set is seen (as
%       GSSAM_expint rebuilds only when d changes): a periodic steady state repeats its sets;
%     - a set seen for the first time: e^{A Ts} applied to [x; 1] by its Taylor series on the
%       vector, to rounding (no matrix exponential: in DCM the extinction time moves at every
%       period until the bus settles, so most sets are new).
%   The key of a set is the intervals' positions within the period and lengths, rounded to
%   gssam_p.dcm_quantum (s; 0: exact); the matrices are built from the rounded intervals, so a hit
%   is the propagator a miss would build. State (intervals, matrices, cache: gssam_dcm_state)
%   persistent here; t = 0 starts a new run (the periods in progress at t = 0 get their intervals
%   from the predictor with d). Code-generation compatible: the block runs it compiled.

    leg = gssam_p.dcm;
    N = gssam_p.order;
    nph = leg.n_phases;
    nh = 2*N + 1;
    n = (nph + 1)*nh;
    T = leg.T;  h = gssam_p.h;  Ts = gssam_p.T_sensor;
    ns = round(h/Ts);                                   % samples per step h
    sub = ns/gssam_p.dcm_substeps;                      % samples between predictions
    persistent st                                       % here: a copy per sample would cost more than the step
    if isempty(st)
        st = gssam_dcm_state(gssam_p);
    end

    j = round(t/Ts);
    if mod(j, sub) == 0                                 % new intervals (every h, or dcm_substeps per h)
        xp = x;
        xp(1:nph*nh) = leg.i_dir*x(1:nph*nh);           % physical currents
        changed = false(nph, 1);
        if j == 0
            st = gssam_dcm_state(gssam_p);
            st.t_start = (0:nph - 1).'*h + leg.t_gate_delay - T;
            for k = 1:nph
                st.ivs = predict(st.ivs, k, st.t_start(k), d(k), u, xp, gssam_p);
            end
            changed(:) = true;
            [st.A, st.B] = dcm_harmonic_matrices(st.ivs, N, leg, zeros(nph, 1));   % the bus block
        end
        if mod(j, ns) == 0                              % phase k starts its period
            k = mod(j/ns, nph) + 1;
            st.t_start(k) = t + leg.t_gate_delay;
            st.ivs = predict(st.ivs, k, st.t_start(k), d(k), u, xp, gssam_p);
            changed(k) = true;
        else
            for k = 1:nph
                st.ivs = predict(st.ivs, k, st.t_start(k), d(k), u, xp, gssam_p);
            end
            changed(:) = true;
        end

        % key of each changed phase: its intervals' positions in the period and lengths, rounded;
        % its blocks rebuilt from them when the key moved (A, B kept in the GSSAM's states)
        q = gssam_p.dcm_quantum;
        rV = nph*nh + (1:nh);
        for k = 1:nph
            if ~changed(k), continue, end
            ivq = st.ivs;
            for i = 1:ivq.n(k)
                a = mod(st.t_start(k) + ivq.t0(k, i), T);
                dt = ivq.dt(k, i);
                if q > 0
                    a = mod(round(a/q)*q, T);
                    dt = round(dt/q)*q;
                end
                ivq.t0(k, i) = a;
                ivq.dt(k, i) = dt;
            end
            in = (1:8) <= ivq.n(k);
            pk = [ivq.n(k), ivq.s(k, :).*in, ivq.t0(k, :).*in, ivq.dt(k, :).*in];
            st.esr_t0(k, :) = ivq.t0(k, :);             % phase k's intervals for the ESR coupling
            st.esr_dt(k, :) = ivq.dt(k, :).*in;
            for i = 1:8
                if in(i)
                    st.esr_cv(k, i) = leg.VL(ivq.s(k, i), 2);
                    st.esr_cc(k, i) = leg.IC(ivq.s(k, i));
                else
                    st.esr_cv(k, i) = 0;  st.esr_cc(k, i) = 0;
                end
            end
            o = (k - 1)*25;
            if j == 0 || ~isequal(st.key(o + (1:25)), pk)
                st.key(o + (1:25)) = pk;
                r = (k - 1)*nh + (1:nh);
                [Aii, AiV, AVi, Bi] = dcm_phase_matrices(ivq, k, N, leg);
                st.A(r, r) = Aii;
                st.A(r, rV) = leg.i_dir*AiV;
                st.A(rV, r) = leg.i_dir*AVi;
                st.B(r, 1:2) = leg.i_dir*Bi;
            end
        end
        if leg.ESR > 0                                  % the capacitor's ESR (gssam_esr, esr_products)
            Pr = esr_products(st.esr_t0, st.esr_dt, st.esr_cv, st.esr_cc, st.ivs.n, N, T);
            [st.Ae, st.Be] = gssam_esr(st.A, st.B, nph, nh, leg.C, leg.R_load, leg.ESR, Pr, leg.L);
        else
            st.Ae = st.A;  st.Be = st.B;
        end

        st.n_steps = st.n_steps + 1;
        c = 0;
        for i = 1:st.n_cached
            if isequal(st.keys(i, :), st.key)
                c = i;
                break
            end
        end
        if c == 0
            seen = false;
            for i = 1:st.n_seen
                if isequal(st.seen(i, :), st.key)
                    seen = true;
                    break
                end
            end
            if seen                                     % second time: build and cache its propagator
                M = zeros(n + 3);
                M(1:n, 1:n) = st.Ae*Ts;
                M(1:n, n + 1:n + 3) = st.Be*Ts;
                E = expm(M);
                c = st.next;
                st.keys(c, :) = st.key;
                st.Phi(:, :, c) = E(1:n, 1:n);
                st.G(:, :, c) = E(1:n, n + 1:n + 3);
                st.n_cached = max(st.n_cached, c);
                st.next = mod(c, size(st.keys, 1)) + 1;
                st.n_built = st.n_built + 1;
            else                                        % first time: Taylor on the state
                i = st.seen_next;
                st.seen(i, :) = st.key;
                st.n_seen = max(st.n_seen, i);
                st.seen_next = mod(i, size(st.seen, 1)) + 1;
                st.nrm = norm(st.Ae, 1)*Ts;
                st.n_taylor = st.n_taylor + 1;
            end
        end
        st.c = c;
    end
    if st.c > 0
        x_next = st.Phi(:, :, st.c)*x + st.G(:, :, st.c)*u;
    else
        x_next = expmv_taylor(st.Ae, st.Be*u, x, Ts, st.nrm);
    end
end

function y = expmv_taylor(A, b, x, Ts, nrm)
    % e^{M Ts} [x; 1] of M = [A b; 0 0] (x_dot = A x + b, b held), by its Taylor series on the
    % vector, to rounding: substeps keep each ||A dt||_1 <= 3.5 (largest term < 6: no digits lost to
    % cancellation), terms until they no longer change the sum (dense products: in the compiled
    % block they beat index loops over A's nonzero blocks, which pay a bounds check per element)
    s = max(1, ceil(nrm/3.5));
    dt = Ts/s;
    y = x;
    for i = 1:s
        term = dt*(A*y + b);
        acc = y + term;
        for k = 2:80
            term = (dt/k)*(A*term);
            acc = acc + term;
            if norm(term, Inf) <= eps*norm(acc, Inf)
                break
            end
        end
        y = acc;
    end
end

function ivs = predict(ivs, k, ts, dk, u, xp, gssam_p)
    % intervals of phase k's period (start ts) from the state xp (physical currents) at t
    leg = gssam_p.dcm;
    N = gssam_p.order;
    nph = leg.n_phases;
    nh = 2*N + 1;
    V_load = xp(nph*nh + 1);
    i0 = 0;
    if gssam_p.dcm_predictor == 2                       % edge: waveform at the pulse start
        w = 2*pi/leg.T;
        i0 = xp((k - 1)*nh + 1);
        for m = 1:N
            i0 = i0 + cos(m*w*ts)*xp((k - 1)*nh + 2*m) + sin(m*w*ts)*xp((k - 1)*nh + 2*m + 1);
        end
    elseif gssam_p.dcm_predictor == 3                   % average: mean current (DC coefficient)
        i0 = xp((k - 1)*nh + 1);
    end
    iv = dcm_intervals(leg, dk, gssam_p.dcm_predictor, i0, V_load, u(1));
    ivs.t0(k, :) = iv.t0.';
    ivs.dt(k, :) = iv.dt.';
    ivs.s(k, :) = iv.s.';
    ivs.n(k) = iv.n;
end

function st = gssam_dcm_state(gssam_p)
%GSSAM_DCM_STATE Empty state of the GSSAM_DCM step (gssam_dcm_step), for the block's persistent copy.
%   st = GSSAM_DCM_STATE(gssam_p): the conduction intervals of the period in progress of each phase
%   (ivs: rows of t0, dt, s, count n; dcm_intervals) and its start t_start; the cache of sample
%   propagators: the last n_cache sets of intervals seen twice (keys) with their Phi and G (Van
%   Loan, the GSSAM's states); the last n_cache sets seen once (seen); the A, B in use when the
%   current set is not cached. Fixed sizes for code generation.

    leg = gssam_p.dcm;
    nph = leg.n_phases;
    nh = 2*gssam_p.order + 1;
    n = (nph + 1)*nh;
    n_cache = 32;                       % > the distinct sets of a periodic steady state (n_phases) with margin
    n_key = nph*(1 + 3*8);
    st.ivs = struct('t0', zeros(nph, 8), 'dt', zeros(nph, 8), 's', zeros(nph, 8), 'n', zeros(nph, 1));
    st.t_start = zeros(nph, 1);
    st.key = zeros(1, n_key);           % the current set: per phase [n, states, positions, lengths] (gssam_dcm_step)
    st.keys = zeros(n_cache, n_key);
    st.Phi = zeros(n, n, n_cache);
    st.G = zeros(n, 3, n_cache);
    st.n_cached = 0;
    st.next = 1;                        % round-robin slot to overwrite
    st.seen = zeros(n_cache, n_key);    % sets seen once (not cached: propagated by Taylor on the state)
    st.n_seen = 0;
    st.seen_next = 1;
    st.c = 0;                           % cache slot in use (0: Taylor with A, B below)
    st.A = zeros(n, n);
    st.B = zeros(n, 3);
    st.Ae = zeros(n, n);                % A, B with the capacitor's ESR (gssam_esr): the ones stepped
    st.Be = zeros(n, 3);
    st.esr_t0 = zeros(nph, 8);          % every phase's intervals (absolute start, length) and their
    st.esr_dt = zeros(nph, 8);          %   coefficients of V in the inductor (VL(:, 2)) and of the
    st.esr_cv = zeros(nph, 8);          %   current in the bus capacitor (IC): esr_products
    st.esr_cc = zeros(nph, 8);
    st.nrm = 0;                         % ||A Ts||_1
    st.n_steps = 0;                     % sets of intervals
    st.n_built = 0;                     % ... whose propagator was built and cached (expm)
    st.n_taylor = 0;                    % ... propagated by Taylor (first sight)
end
