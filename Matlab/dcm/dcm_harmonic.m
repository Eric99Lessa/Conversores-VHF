function res = dcm_harmonic(p, N, predictor, options)
%DCM_HARMONIC Harmonic (GSSAM-type) model of order N with the conduction intervals of each period.
%   res = DCM_HARMONIC(p, N, predictor) simulates the 3-phase leg of converter_params(p) (DC source,
%   resistor load) with the matrices of dcm_harmonic_matrices and the exact step of the project's
%   GSSAM_expint: h = T/3, x+ = e^{Ah} x + (integral) b with A, b held over the step. At each step
%   boundary one phase starts its period: it latches the duty command (p.duty_profile at the last
%   control update, as dcm_exact) and gets its conduction intervals for the whole period from
%   dcm_intervals(..., predictor):
%     "ccm"      fixed conduction by the power flow (the GSSAM's assumption, with dead time)
%     "edge"     from the current the model's waveform has at the pulse start (order >= 1)
%     "average"  from the phase's mean current (DC coefficient): the full-order averaged model's
%                duty-ratio constraint (Sun et al. 2001) at N = 0
%   N = 0 is an averaged model (one state per variable). Complementary gating: the controller's
%   dead-time compensation, the sign of each phase's DC coefficient every T_ctrl (DeadTimeComp).
%
%   Options: x0 (default: the "ccm" model's periodic steady state at p.d0, the start the
%   switching plants of simulate_converter get from the GSSAM), LogWindows, LogPoints (per period,
%   a multiple of 3), DeadTimeComp (default true), Substeps (default 1): each step split in
%   Substeps parts, every phase's intervals predicted again at each part. The "average" predictor
%   needs it: its d2 follows the mean current (a continuous constraint in Sun et al.), and held for
%   a whole period from the value at the pulse start it turns into a sampled feedback that
%   oscillates (the phases drift apart in steady DCM).
%   res.t_dc, res.IL_dc, res.V_dc: DC coefficients at every step; res.win.t, .IL, .V: waveform in
%   the windows; res.idle: predicted idle fraction of each phase's latest period (per step);
%   res.n_states, res.n_expm (one (n+1)x(n+1) exponential per step), res.exec_time [s].

    arguments
        p (1,1) struct
        N (1,1) double {mustBeInteger, mustBeNonnegative}
        predictor (1,1) string {mustBeMember(predictor, ["ccm", "edge", "average"])}
        options.x0 (:,1) double = []
        options.LogWindows (:,2) double = zeros(0, 2)
        options.LogPoints (1,1) double = 99
        options.DeadTimeComp (1,1) logical = true
        options.Substeps (1,1) double {mustBeInteger, mustBePositive} = 1
    end
    if predictor == "edge" && N == 0
        error("dcm_harmonic:order", "The edge predictor needs the waveform (N >= 1).");
    end

    leg = dcm_leg(p);
    nph = p.n_phases;
    nh = 2*N + 1;
    n = (nph + 1)*nh;
    T = p.T;  h = T/nph;  w = 2*pi/T;
    V_src = p.("V_" + bus_sides(p));
    comp_on = options.DeadTimeComp && leg.gating == "Complementary";
    i_dir = 2*leg.src_lv - 1;
    t_gd = p.t_gate_delay;

    basis = @(t) [1, reshape([cos((1:N)*w*t); sin((1:N)*w*t)], 1, [])];
    dc = @(x, e) x((e - 1)*nh + 1);
    inst = @(x, e, t) basis(t)*x((e - 1)*nh + (1:nh));

    % initial state: periodic steady state of the "ccm" model at p.d0
    comp = zeros(1, nph);
    t_start = (0:nph - 1)*h + t_gd - T;                  % pulse starts of the periods in progress at t = 0
    ivs = cell(1, nph);
    if comp_on, comp = i_dir*ones(1, nph); end
    for k = 1:nph
        ivs{k} = dcm_intervals(p, leg, p.d0, comp(k), "ccm", 0, 0, V_src);
    end
    x = options.x0;
    if isempty(x)
        [A, b] = dcm_harmonic_matrices(ivs, N, p, leg, t_start);
        x = -A\b;
    end
    % intervals of the periods in progress at t = 0, from the predictor
    d_lat = zeros(1, nph);
    for k = 1:nph
        d_lat(k) = pick(p.d0, k);
    end
    for k = 2:nph
        ivs{k} = predict(k, t_start(k), d_lat(k));
    end

    tic;
    n_steps = round(p.t_end/h);
    t_dc = (0:n_steps).'*h;
    X_dc = zeros(n_steps + 1, nph + 1);
    idle = zeros(n_steps + 1, nph);
    win = options.LogWindows;
    ns = max(1, round(options.LogPoints/nph));            % sub-steps per step in the windows
    t_w = [];  Y_w = [];
    n_expm = 0;
    next_ctrl = p.T_ctrl;
    for st = 0:n_steps
        t = st*h;
        X_dc(st + 1, :) = x(1:nh:n).';
        for k = 1:nph
            idle(st + 1, k) = sum(ivs{k}.dt(ivs{k}.s == leg.IDLE))/T;
        end
        if st == n_steps, break, end
        if t >= next_ctrl - 1e-12*T
            if comp_on, comp = sign(X_dc(st + 1, 1:nph)); comp(comp == 0) = i_dir; end
            next_ctrl = next_ctrl + p.T_ctrl;
        end
        % phase starting its period in this step: latches the duty, gets its intervals
        k = mod(st, nph) + 1;
        t_start(k) = t + t_gd;
        d_lat(k) = pick(duty_at(t_start(k)), k);
        ivs{k} = predict(k, t_start(k), d_lat(k));
        in_win = any(t + h > win(:, 1) & t < win(:, 2));
        ps = options.Substeps;                           % prediction parts per step
        ms = ps;
        if in_win, ms = ps*ceil(ns/ps); end              % output sub-steps, a multiple of ps
        reuse = false;
        for j = 1:ms
            if j > 1 && ps > 1 && mod(j - 1, ms/ps) == 0     % re-predict every phase (Substeps)
                for kk = 1:nph
                    ivs{kk} = predict(kk, t_start(kk), d_lat(kk));
                end
                reuse = false;
            end
            if ~reuse
                [A, b] = dcm_harmonic_matrices(ivs, N, p, leg, t_start);
                E = expm([A, b; zeros(1, n + 1)]*h/ms);  n_expm = n_expm + 1;
                reuse = true;
            end
            x = E(1:n, 1:n)*x + E(1:n, end);
            if in_win
                tj = t + j*h/ms;
                t_w(end + 1, 1) = tj; %#ok<AGROW>
                Y_w(end + 1, :) = basis(tj)*reshape(x, nh, []); %#ok<AGROW>
            end
        end
    end

    res.t_dc = t_dc;
    res.IL_dc = X_dc(:, 1:nph);
    res.V_dc = X_dc(:, nph + 1);
    res.idle = idle;
    res.win.t = t_w;
    if isempty(Y_w), Y_w = zeros(0, nph + 1); end
    res.win.IL = Y_w(:, 1:nph);
    res.win.V = Y_w(:, nph + 1);
    res.n_states = n;
    res.n_expm = n_expm;
    res.exec_time = toc;
    res.order = N;
    res.predictor = predictor;

    function v = pick(d, k)
        v = d(min(k, numel(d)));
    end
    function iv = predict(k, ts, d)
        V_load = dc(x, nph + 1);
        switch predictor
            case "ccm"
                iv = dcm_intervals(p, leg, d, comp(k), "ccm", 0, V_load, V_src);
            case "edge"
                iv = dcm_intervals(p, leg, d, comp(k), "edge", inst(x, k, ts), V_load, V_src);
            case "average"
                iv = dcm_intervals(p, leg, d, comp(k), "average", dc(x, k), V_load, V_src);
        end
    end
    function d = duty_at(ts)
        d = p.d0;
        if isfield(p, 'duty_profile') && ~isempty(p.duty_profile)
            t_upd = floor(ts/p.T_ctrl + 1e-9)*p.T_ctrl;
            j = find(p.duty_profile.t <= t_upd, 1, 'last');
            if ~isempty(j), d = p.duty_profile.d(j, :); end
        end
    end
end
