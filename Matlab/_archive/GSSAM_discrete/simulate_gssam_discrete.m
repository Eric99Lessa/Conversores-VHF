function res = simulate_gssam_discrete(order, p, options)
%SIMULATE_GSSAM_DISCRETE Simulate simulink/GSSAM_sim_discrete.slx (exact discrete GSSAM).
%   res = SIMULATE_GSSAM_DISCRETE(order, p) advances the GSSAM exactly one
%   duty update interval (T_ctrl) per step, x[k+1] = A_d(d)*x[k] + B_d(d)*u,
%   with the duty held between updates. The states are saved every
%   p.log_decimation steps; gssam_waveforms rebuilds any instant exactly. No ODE solver: the result is exact for
%   piecewise-constant d. Starts in periodic steady state at duty p.d0.
%
%   Matrices="exact": A_d, B_d computed with expm at each duty update.
%   Matrices="lut": interpolated from tables built before the run
%                   (build_gssam_dlut, equal phase duties), table passed to
%                   the Simulink block as a parameter.
%   Matrices="lut_matlab" (default): same table and interpolation, but the table stays
%                   in MATLAB (gssam_dlut_lookup) and the block calls it as
%                   MATLAB code, so the table is not part of the model compile.
%   Source="numeric" (default): A(d), B(d) from gssam_matrices, no symbolic model.
%   Source="symbolic": from the generated gssam_ss (built on first use).
%
%   res has the same fields as simulate_gssam (t, X, IL_avg, Vout_avg,
%   order, n_basis, matrices, prep_time, sim_time, init_time, exec_time)
%   plus res.discrete = true, res.Ts (step), res.t_d / res.d_full (duty at
%   every step) and res.d (duty at the saved samples), used by
%   gssam_waveforms to rebuild exact values between the saved samples.

    arguments
        order (1,1) double {mustBeInteger, mustBeNonnegative}
        p (1,1) struct
        options.Matrices (1,1) string {mustBeMember(options.Matrices, ["exact", "lut", "lut_matlab"])} = "lut_matlab"
        options.Source (1,1) string {mustBeMember(options.Source, ["numeric", "symbolic"])} = "numeric"
    end

    if abs(p.T_ctrl/p.T - round(p.T_ctrl/p.T)) > 1e-9
        error("simulate_gssam_discrete:rate", "T_ctrl must be a multiple of the PWM period T.");
    end

    gssam_p = gssam_block_params(p, order, options.Source);
    info.n_states = gssam_p.n;
    info.n_basis = 2*order + 1;
    if options.Source == "symbolic"
        build_gssam(order, p, Verbose=false);
        use_gssam_order(order, p);
    end

    % Start in the periodic steady state of the initial duty
    [A, B] = gssam_matrices(p.d0*ones(p.n_phases, 1), order, p);
    x0 = -A\(B*[p.Vin; p.VD; 0]);

    res.prep_time = 0;
    dlut_unused = struct('d_grid', [0; 1], 'Ad', zeros(1, 1, 2), 'Bd', zeros(1, 3, 2));
    dlut = dlut_unused;
    if options.Matrices ~= "exact"
        t_prep = tic;
        table = build_gssam_dlut(order, p, Source=options.Source);
        res.prep_time = toc(t_prep);
        if options.Matrices == "lut"
            dlut = table;                           % block parameter
        else
            gssam_dlut_lookup([], table);           % kept on the MATLAB side
        end
    end
    variant = find(["exact", "lut", "lut_matlab"] == options.Matrices) - 1;   % gssam_lut = 0, 1, 2

    simIn = Simulink.SimulationInput("GSSAM_sim_discrete");
    simIn = simIn.setVariable("p", p);
    simIn = simIn.setVariable("gssam_p", gssam_p);
    simIn = simIn.setVariable("x0", x0);
    simIn = simIn.setVariable("gssam_lut", variant);
    simIn = simIn.setVariable("dlut", dlut);

    fprintf("  Discrete GSSAM order %d (%d states, %s matrices, %s A(d), d updated at %.0f Hz): simulating %.2f s...\n", ...
            order, info.n_states, options.Matrices, options.Source, p.f_ctrl, p.t_end);
    t_sim = tic;
    out = sim(simIn);
    res.sim_time = toc(t_sim);
    timing = out.SimulationMetadata.TimingInfo;
    res.init_time = timing.InitializationElapsedWallTime;
    res.exec_time = timing.ExecutionElapsedWallTime;
    fprintf("    done in %.1f s (compile %.1f s, execution %.1f s)\n", res.sim_time, res.init_time, res.exec_time);

    res.order = order;
    res.matrices = options.Matrices;
    res.source = options.Source;
    res.mode = "normal";
    res.solver = "discrete, exact (one step per duty update, T_ctrl)";
    res.discrete = true;
    res.n_basis = info.n_basis;
    res.t = out.X.Time;
    res.X = squeeze(out.X.Data);
    if size(res.X, 1) ~= numel(res.t)
        res.X = res.X.';
    end
    dd = squeeze(out.d.Data);
    if size(dd, 1) ~= numel(out.d.Time)
        dd = dd.';
    end
    res.Ts = p.T_ctrl;                      % model step
    res.t_d = out.d.Time;                   % duty at every step (logged without decimation)
    res.d_full = dd;
    res.d = interp1(res.t_d, dd, res.t, 'previous', 'extrap');   % duty at the saved samples

    nb = info.n_basis;
    res.IL_avg = res.X(:, 1:nb:p.n_phases*nb);
    res.Vout_avg = res.X(:, p.n_phases*nb + 1);
end
