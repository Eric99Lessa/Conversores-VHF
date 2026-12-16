function metrics = run_order_study(options)
%RUN_ORDER_STUDY How many harmonics does a spectral plant need? Its orders against Simscape.
%   metrics = RUN_ORDER_STUDY() simulates a spectral plant (GSSAM_expint by default; GSSAM, GSSAM_DCM)
%   at each order of Orders on one case of model_cases, compares every order with the Simscape run
%   (simulate_converter's saved run, run_cache) by compare_models, the one metric of the plant
%   studies, counts the floating-point operations of each run (order_ops: the cost that does not
%   depend on the machine) and picks the order (order_gain: the highest order whose step still
%   gains GainMin %-points of ripple error per Gflop). The comparison of every plant is
%   run_plant_study.
%
%   Options
%     Case=      model_cases name (default "bidir_hv_R1_step"; the order study's cases: boost_R1_step,
%                buck_R1_step, bidir_hv_R1_step, bidir_lv_R1_step)
%     Plant=     "GSSAM_expint" (exact step T/p.expint_spp) | "GSSAM" (ode45) | "GSSAM_DCM"
%     Options=   more simulate_converter options of every order (e.g. {"DCMPredictor", "edge"})
%     Orders=    the orders (default [0 1 3 6 9 12])
%     Load=      "current" (default: R_load removed, the load current measured in the Simscape run is
%                the input; the Simscape run always has the resistor) | "resistor"
%     Reuse=     true: an order already simulated with the same parameters is loaded from
%                results/runs/ (saved_runs; false after changing the Simulink model)
%     Timing=    extra runs of each order only to time it (simulate_converter TimingRuns); default 0
%     MaxTimeRatio= stop at the first order whose run takes longer than this fraction of the Simscape
%                run's execution time (that order is kept, no higher one is run; default Inf: every order).
%                The GSSAM_DCM's limit is 0.5 (user, 2026-12-16): a DCM model slower than half the switching
%                run is not worth it. Needs an uncharged-CPU session (times depend on the clock).
%     GainMin=   threshold of order_gain [%-points of ripple error per Gflop] (default 0.05)
%     Docs=      true: copy the figures to docs/img
%   Results: results/order_<case>_<stamp>/ (metrics.csv, order_gain.csv, study.mat) and the figures
%   order_<case>_<figure>.png (plot_signals; Simscape black, the orders in the default colour order):
%     averaged     period means of the load-side voltage and i_L1 over the run
%     V, IL        the instantaneous outputs over one PWM period: initial, at the duty update, final
%                  (these three: orders 0, 1, 3, 6, 12 and the highest run; the others every order)
%     errors       ripple and DC errors against the order
%     order_choice ripple error against the operations, and the gain of each step
%     order_cost   operations of one run per order (order_ops)
%     timing       execution and total time per order (Simscape's in the title)

    arguments
        options.Case (1,1) string = "bidir_hv_R1_step"
        options.Plant (1,1) string {mustBeMember(options.Plant, ["GSSAM_expint", "GSSAM", "GSSAM_DCM"])} = "GSSAM_expint"
        options.Options cell = {}
        options.Orders (1,:) double = [0 1 3 6 9 12]
        options.Load (1,1) string {mustBeMember(options.Load, ["current", "resistor"])} = "current"
        options.Reuse (1,1) logical = true
        options.Timing (1,1) double = 0
        options.MaxTimeRatio (1,1) double {mustBePositive} = Inf
        options.GainMin (1,1) double {mustBePositive} = 0.05
        options.Docs (1,1) logical = false
    end
    here = fileparts(mfilename('fullpath'));
    c = model_cases(options.Case);
    p = c.p;
    if options.Load == "current"
        p.gssam_load = "current";        % only then, so saved resistor runs still match
    end
    t_study = tic;

    %% 1. Simulate
    sw = simulate_converter(p, Plant="Simscape");
    if options.Load == "current" && ~isfield(sw, 'I_load')
        sw = simulate_converter(p, Plant="Simscape", Refresh=true);   % a saved run without I_load
    end
    bdclose('all');
    load_current = struct();
    if options.Load == "current"
        load_current = struct('t', sw.t, 'I', sw.I_load);
    end
    % Each finished order is saved to results/runs/ at once (a crash loses one order) and reused.
    % With the measured load current, a run depends on the Simscape run it was fed from: its name is
    % part of the key, so a new Simscape run never reuses runs driven by another one's load current.
    runs_dir = fullfile(here, "results", "runs");
    ignore = ["max_run_time", "sw_rel_tol", "sw_abs_tol", "sw_log_spp", "t_dead", ...   % not in a finished GSSAM run
              "adc_noise_counts", "var_IL", "var_LV", "var_HV"];
    if options.Plant == "GSSAM", ignore = [ignore, "expint_spp", "expint_dense_pts"]; end
    p_key = p;
    if options.Load == "current"
        ref = sw.cache_name;
        if isfield(sw, 'reference'), ref = sw.reference; end
        p_key.switching_reference = ref;   % field name kept: part of the saved runs' key
    end
    tag = struct('GSSAM', "_gssam_order", 'GSSAM_expint', "_gssam_expint_order", 'GSSAM_DCM', "_gssam_dcm_order");
    runs = {};
    for o = options.Orders
        prefix = run_name(p) + tag.(options.Plant) + o + strjoin(string(options.Options), "");
        r = [];
        if options.Reuse
            r = saved_runs("load", runs_dir, prefix, p_key, Ignore=ignore);
        end
        if isempty(r)
            try
                r = simulate_converter(p, "Plant", options.Plant, "Order", o, "LoadCurrent", load_current, ...
                                       "TimingRuns", options.Timing, options.Options{:});
            catch err
                if err.identifier ~= "simulate_converter:timeout", rethrow(err); end
                fprintf("  order %d SKIPPED: %s\n", o, err.message);
                continue
            end
            saved_runs("save", runs_dir, prefix, p_key, r);
            bdclose('all');
        end
        runs{end + 1} = r; %#ok<AGROW>
        if r.exec_time > options.MaxTimeRatio*sw.exec_time
            fprintf("  order %d took %.0f s > %g x Simscape's %.0f s: higher orders not run\n", o, r.exec_time, ...
                    options.MaxTimeRatio, sw.exec_time);
            break
        end
    end

    %% 2. Compare
    metrics = compare_models(runs, sw, p);
    metrics = order_ops(metrics, p);
    [gain, best] = order_gain(metrics, options.GainMin);
    disp(metrics); disp(gain);
    fprintf("Suggested order (gain >= %g %%-points/Gflop): %d (V: %d, IL: %d)%s\n", options.GainMin, best.order, ...
            best.V, best.IL, repmat(" - highest order tested, gains continue", 1, ~best.converged));

    %% 3. Save and plot
    % file names: the case, plus the plant unless the default GSSAM_expint (the pages' figure names)
    stem = c.name + replace(lower(extractAfter(options.Plant, "GSSAM")), "_expint", "");
    if options.Plant == "GSSAM", stem = c.name + "_ode45"; end
    out = fullfile(here, "results", "order_" + stem + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    mkdir(out);
    writetable(metrics, fullfile(out, "metrics.csv"));
    writetable(gain, fullfile(out, "order_gain.csv"));
    save(fullfile(out, "study.mat"), 'p', 'options', 'metrics', 'gain', 'best');
    img = "";
    if options.Docs, img = fullfile(here, "docs", "img"); end
    plot_order(runs, sw, p, metrics, gain, best, c, stem, out, img);
    fprintf("Results: %s\nTotal time: %.1f min\n", out, toc(t_study)/60);
end

function metrics = order_ops(metrics, p)
%ORDER_OPS Floating-point operations of each exact-step run (columns step_ops, update_ops, ops [flop]):
%   a cost of the run that does not depend on the machine, counted from the block Exact step:
%     step_ops    n_steps*(2n^2 + 12n): x = Phi x + G0 u + G1 du at every step of h = T/p.expint_spp,
%                 n states, 3 inputs; n_steps = p.t_end/h
%     update_ops  n_updates*expm: when a phase latches a new duty the block recomputes Phi, G0, G1 with
%                 one expm of the (n + 6) Van Loan matrix, counted as MATLAB's expm (scaling and
%                 squaring, Pade degree m by the 1-norm, Higham 2005): (products(m) + s squarings)
%                 products of 2N^3 and one solve of 8/3 N^3; the norm that of A(d) of the last duty.
%                 n_updates = n_phases per duty value of the run (open loop only).
%   Not counted: gssam_matrices itself and Simulink's per-step overhead (the same at every order).
    h = p.T/p.expint_spp;
    n_steps = round(p.t_end/h);
    d = p.d0;
    if isfield(p, 'duty_profile'), d = p.duty_profile.d; end
    n_updates = p.n_phases*size(d, 1);
    theta = [1.495585217958292e-2, 2.539398330063230e-1, 9.504178996162932e-1, 2.097847961257068, 5.371920351148152];
    products = [2 3 4 5 6];
    m_in = 3;
    [step_ops, update_ops] = deal(zeros(height(metrics), 1));
    for k = 1:height(metrics)
        n = metrics.n_states(k);
        [A, B] = gssam_matrices(d(end, :).*ones(1, p.n_phases), metrics.order(k), p);
        M = zeros(n + 2*m_in);
        M(1:n, 1:n) = A*h;
        M(1:n, n + (1:m_in)) = B*h;
        M(n + (1:m_in), n + m_in + (1:m_in)) = eye(m_in);
        N = n + 2*m_in;
        j = find(norm(M, 1) <= theta, 1);
        s = 0;
        if isempty(j)
            s = ceil(log2(norm(M, 1)/theta(end)));
            j = numel(theta);
        end
        step_ops(k) = n_steps*(2*n^2 + 12*n);
        update_ops(k) = n_updates*((products(j) + s)*2*N^3 + 8/3*N^3);
    end
    metrics.step_ops = step_ops;
    metrics.update_ops = update_ops;
    metrics.ops = step_ops + update_ops;
    metrics.Properties.UserData.n_steps = n_steps;
    metrics.Properties.UserData.n_updates = n_updates;
end

function [g, best] = order_gain(metrics, gain_min)
%ORDER_GAIN Gain of each order: -Delta(ripple_final_err)/Delta(ops) from the previous order
%   [%-points of ripple error per Gflop]. best: per signal the highest order whose step still gains
%   gain_min; best.order the larger of the two; best.converged false when that is the highest order
%   tested (gains continue: test higher orders).
    ops = metrics.ops/1e9;
    err = [metrics.ripple_final_err_V, metrics.ripple_final_err_IL];
    gain = [nan(1, 2); -diff(err)./diff(ops)];
    g = table(metrics.order, metrics.n_states, ops, metrics.exec_time, err(:, 1), err(:, 2), gain(:, 1), gain(:, 2), ...
        'VariableNames', ["order", "n_states", "ops", "exec_time", "ripple_final_err_V", "ripple_final_err_IL", "gain_V", "gain_IL"]);
    best = struct('gain_min', gain_min);
    for s = ["V", "IL"]
        k = find(g.("gain_" + s) >= gain_min, 1, 'last');
        if isempty(k), k = 1; end
        best.(s) = g.order(k);
    end
    best.order = max(best.V, best.IL);
    best.converged = best.order < g.order(end);
end

function plot_order(runs, sw, p, metrics, g, best, c, stem, out, img)
%PLOT_ORDER The study's figures (standard plot functions).
    [~, side] = bus_sides(p);
    V = "V_" + side;  Vl = "V_{" + side + "}";
    names = "order " + string(metrics.order);
    show = find(ismember(metrics.order, unique([0 1 3 6 12 max(metrics.order)])));   % waveforms: a readable subset
    file = @(f) fullfile(out, "order_" + stem + "_" + f + ".png");
    gw = gssam_windows(p);

    % averaged signals
    t = (p.T/2:p.T:p.t_end - p.T/2).';
    ref = period_average(sw.t, [sw.(V), sw.IL(:, 1)], p.T, t + p.T/2);
    [f, tl] = new_figure(2, 1, Title=c.label + " — period means (Simscape: centred period average)");
    lab = [Vl + " (V)", "i_{L1} (A)"];
    for s = 1:2
        L = {1e3*t, ref(:, s), "Simscape", "ref", "-"};
        for k = show.'
            y = runs{k}.(V + "_avg");
            if s == 2, y = runs{k}.IL_avg(:, 1); end
            L(end + 1, :) = {1e3*runs{k}.t_dc, y, names(k), "", "--"}; %#ok<AGROW>
        end
        xl = "";  if s == 2, xl = "t (ms)"; end
        leg = "none";  if s == 1, leg = "east"; end
        plot_signals(nexttile(tl), L, YLabel=lab(s), XLabel=xl, Legend=leg);
    end
    save_figure(f, file("averaged"), Copy=img);

    % one PWM period: initial, at the duty update, final
    wins = [gw.plot_initial; gw.plot_step; gw.plot_final];
    ttl = ["initial steady state", "duty update", "final steady state"];
    sig = struct('V', {{V, Vl + " (V)", " — load-side bus voltage over one period"}}, ...
                 'IL', {{"IL", "i_{L1} (A)", " — phase 1 current over one period"}});
    for name = ["V", "IL"]
        q = sig.(name);
        [f, tl] = new_figure(1, 3, Title=c.label + q{3}, Size=[1300 420]);
        for j = 1:3
            tw = linspace(wins(j, 1), wins(j, 2), 600).';
            L = {1e6*(tw - tw(1)), interp1(sw.t, sw.(q{1})(:, 1), tw), "Simscape", "ref", "-"};
            for k = show.'
                L(end + 1, :) = {1e6*(tw - tw(1)), interp1(runs{k}.win.t, runs{k}.win.(q{1})(:, 1), tw), names(k), "", "--"}; %#ok<AGROW>
            end
            yl = "";  if j == 1, yl = q{2}; end
            leg = "none";  if j == 3, leg = "east"; end
            ax = nexttile(tl);
            plot_signals(ax, L, Title=ttl(j) + sprintf(" (t_0 = %.5f s)", tw(1)), XLabel="t - t_0 (\mus)", YLabel=yl, ...
                         XLim=[0, 1e6*p.T], Legend=leg);
            if j == 2
                xline(ax, 1e6*(gw.t_upd - tw(1)), 'k:', 'duty update', 'HandleVisibility', 'off', ...
                      'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'bottom');
            end
        end
        save_figure(f, file(name), Copy=img);
    end

    % errors against the order
    x = metrics.order;
    [f, tl] = new_figure(1, 2, Title=c.label + " — accuracy against the order", Size=[1300 480]);
    plot_signals(nexttile(tl), {x, metrics.ripple_init_err_IL, "i_{L1} initial", "", "o:"
                                x, metrics.ripple_step_err_IL, "i_{L1} after the step", "", "o--"
                                x, metrics.ripple_final_err_IL, "i_{L1} final", "", "o-"
                                x, metrics.ripple_init_err_V, Vl + " initial", "", "s:"
                                x, metrics.ripple_final_err_V, Vl + " final", "", "s-"
                                x, metrics.change_IL, "i_{L1} change from the previous order", "", "d-."}, ...
                 YScale="log", XLabel="order", YLabel="RMS ripple error (% of Simscape's ripple)", ...
                 Title="Ripple (y minus its period average)", Legend="southoutside", LegendColumns=2);
    plot_signals(nexttile(tl), {x, 1e3*metrics.dc_err_IL, "i_{L1} whole run (mA)", "", "o-"
                                x, 1e3*metrics.dc_step_err_IL, "i_{L1} after the step (mA)", "", "o--"
                                x, 1e3*metrics.dc_err_V, Vl + " whole run (mV)", "", "s-"
                                x, 1e3*metrics.dc_step_err_V, Vl + " after the step (mV)", "", "s--"
                                x, 1e6*metrics.ripple_step_err_V, Vl + " ripple after the step (\muV)", "", "s:"}, ...
                 YScale="log", XLabel="order", YLabel="RMS error (mA, mV, \muV)", ...
                 Title="DC component (averaged model); " + Vl + " ripple after the step in \muV", ...
                 Legend="southoutside", LegendColumns=2);
    save_figure(f, file("errors"), Copy=img);

    % choice of the order
    conv = "";  if ~best.converged, conv = " (highest order tested: gains continue)"; end
    [f, tl] = new_figure(1, 2, Size=[1300 480], Title=sprintf("Choice of the order: %d (%s: %d, i_{L1}: %d)%s", ...
                         best.order, Vl, best.V, best.IL, conv), ...
                         Subtitle=sprintf("cost: floating-point operations of one run; threshold %g %%-points per Gflop", best.gain_min));
    ax = nexttile(tl);
    plot_signals(ax, {g.ops, g.ripple_final_err_V, Vl, "", "s-"; g.ops, g.ripple_final_err_IL, "i_{L1}", "", "o-"}, ...
                 XScale="log", YScale="log", XLabel="operations (Gflop)", YLabel="final ripple error (% of Simscape's ripple)", ...
                 Title="Error against cost (labels: order)", Legend="southwest");
    text(ax, g.ops, g.ripple_final_err_IL, " " + string(g.order), 'FontSize', 8, 'VerticalAlignment', 'bottom');
    gV = g.gain_V;  gV(gV <= 0) = NaN;  gI = g.gain_IL;  gI(gI <= 0) = NaN;   % no gain: a gap on the log axis
    ax = nexttile(tl);
    plot_signals(ax, {g.order, gV, Vl, "", "s-"; g.order, gI, "i_{L1}", "", "o-"}, YScale="log", ...
                 XLabel="order (gain of the step from the previous order)", YLabel="gain (%-points per Gflop)", ...
                 Title="Gain per step: -\Delta error / \Delta operations", Legend="northeast");
    yline(ax, best.gain_min, 'k--', sprintf('threshold %g', best.gain_min), 'HandleVisibility', 'off');
    save_figure(f, file("order_choice"), Copy=img);

    % cost of one run
    ud = metrics.Properties.UserData;
    [f, tl] = new_figure(1, 1, Size=[1100 450], Title="Cost of one run (exact step): floating-point operations");
    plot_signals(nexttile(tl), {x, metrics.ops/1e9, "total", "", "o-"
                                x, metrics.step_ops/1e9, sprintf("steps: %d per run (2n^2 + 12n each)", ud.n_steps), "", "o--"
                                x, metrics.update_ops/1e9, sprintf("matrix updates: %d per run (one expm of n + 6)", ud.n_updates), "", "s:"}, ...
                 YScale="log", XLabel="order", YLabel="operations (Gflop)", Legend="southeast");
    save_figure(f, file("order_cost"), Copy=img);

    % time
    [f, tl] = new_figure(1, 1, Size=[1100 450], Title="Time of one run", ...
                         Subtitle=sprintf("Simscape: %.1f s total, %.1f s execution", ud.switching_time, ud.switching_exec));
    plot_signals(nexttile(tl), {x, metrics.sim_time, "total (compile + execution + overhead)", "", "o-"
                                x, metrics.exec_time, "execution", "", "o--"
                                x, metrics.init_time, "compile", "", "s:"}, ...
                 YScale="log", XLabel="order", YLabel="wall time (s)", Legend="eastoutside");
    save_figure(f, file("timing"), Copy=img);
end
