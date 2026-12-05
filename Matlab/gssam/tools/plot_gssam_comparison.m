function figs = plot_gssam_comparison(gssam, sw, p, metrics)
%PLOT_GSSAM_COMPARISON Figures comparing the GSSAM orders with the switching model.
%   figs = PLOT_GSSAM_COMPARISON(gssam, sw, p, metrics) creates:
%     1. Averaged V and IL1 over the whole test (DC components vs the
%        switching signals averaged over one period); V is the load-side bus
%        voltage (V_HV in the boost, V_LV in the buck, see bus_sides)
%     2. V over one PWM period: initial steady state, duty step, final steady state
%     3. IL1, same windows (gssam_windows; 2 and 3: instantaneous outputs computed
%        in the GSSAM model, dense log res.win)
%     4. Error metrics versus approximation order
%     5. Total wall time of each run vs the switching model
%     6. Wall time split into execution, compile, other
%     7. Choice of the order: ripple error vs operation count, and the gain of each step (gssam_ops, gssam_order_gain; threshold
%        metrics.Properties.UserData.order_gain_min, default 0.05 %-point per Gflop)
%   Line color: order. Switching model: thick black line.
%     8. Cost of one run per order: operations (total, steps, matrix updates; gssam_ops)
%   figs = PLOT_GSSAM_COMPARISON([], [], p, metrics) creates only 4-8 (study saved
%   without the simulated signals).

    if ~ismember('ops', metrics.Properties.VariableNames)
        metrics = gssam_ops(metrics, p);           % studies saved before the operation count
    end
    if isempty(gssam)
        figs = plot_errors(metrics);
        [figs(2), figs(3)] = plot_timing(metrics);
        figs(4) = plot_order_choice(metrics);
        figs(5) = plot_order_cost(metrics);
        return
    end

    [~, V_side] = bus_sides(p);
    V = "V_" + V_side;                                  % field of the load-side bus voltage
    V_label = "V_{" + V_side + "}";
    n = numel(gssam);
    orders_all = cellfun(@(g) g.order, gssam);
    [~, ~, order_idx] = unique(orders_all);
    colors = lines(max(order_idx));
    color = colors(order_idx, :);                       % same color per order
    style = repmat("--", n, 1);
    names = "Order " + string(orders_all(:));
    t_upd = gssam_windows(p).t_upd;              % new duty is applied at the next update

    %% 1. Averaged signals
    figs(1) = figure('Name', 'GSSAM - averaged signals');
    tl = tiledlayout(2, 1, 'TileSpacing', 'compact');
    title(tl, sprintf('Duty step %g \\rightarrow %g at t = %.3f s (duty updated at %.0f Hz)', ...
          p.duty_profile.d(1, 1), p.duty_profile.d(end, 1), t_upd, p.f_ctrl));
    t_avg = (p.T/2:p.T:p.t_end - p.T/2).';
    sw_avg = period_average(sw.t, [sw.(V), sw.IL(:, 1)], p.T, t_avg + p.T/2);   % centred on t_avg (as compare_gssam)
    labels = [V_label + " [V]", "I_{L1} [A]"];
    for s = 1:2
        ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
        plot(ax, t_avg, sw_avg(:, s), 'k', 'LineWidth', 2.5, 'DisplayName', 'Switching (centred period average)');
        for k = 1:n
            if s == 1, y = gssam{k}.(V + "_avg"); else, y = gssam{k}.IL_avg(:, 1); end
            plot(ax, gssam{k}.t_dc, y, style(k), 'Color', color(k, :), 'LineWidth', 1.2, 'DisplayName', names(k));
        end
        ylabel(ax, labels(s));
    end
    xlabel(ax, 't [s]');
    legend(ax, 'Location', 'southeast');

    %% 2-3. Instantaneous waveforms over one PWM period
    % Windows: one period before the update, one centred on it, the last one
    gw = gssam_windows(p);
    win(1) = struct('t0', gw.plot_initial(1), 'title', 'Initial steady state', 'mark', NaN);
    win(2) = struct('t0', gw.plot_step(1), 'title', 'Duty step', 'mark', t_upd);
    win(3) = struct('t0', gw.plot_final(1), 'title', 'Final steady state', 'mark', NaN);
    n_pts = 600;
    for w = 1:numel(win)
        win(w).t = linspace(win(w).t0, win(w).t0 + p.T, n_pts).';
        win(w).sw_V = interp1(sw.t, sw.(V), win(w).t);
        win(w).sw_IL = interp1(sw.t, sw.IL(:, 1), win(w).t);
        win(w).V = zeros(n_pts, n);
        win(w).IL = zeros(n_pts, n);
        for k = 1:n
            win(w).V(:, k) = interp1(gssam{k}.win.t, gssam{k}.win.(V), win(w).t);
            win(w).IL(:, k) = interp1(gssam{k}.win.t, gssam{k}.win.IL(:, 1), win(w).t);
        end
    end
    signals = {"V",    "sw_V",    V_label + " [V]", V_side + " bus voltage"; ...
               "IL",   "sw_IL",   "I_{L1} [A]",  "Phase 1 inductor current"};
    for s = 1:2
        figs(1 + s) = figure('Name', "GSSAM - " + signals{s, 4});
        tl = tiledlayout(1, numel(win), 'TileSpacing', 'compact');
        title(tl, signals{s, 4} + " over one PWM period (GSSAM: instantaneous outputs of the model)");
        subtitle(tl, 'Small DC offsets: slow L/R_L phase-current transient');
        for w = 1:numel(win)
            ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
            tw = 1e6*(win(w).t - win(w).t0);             % microseconds from window start
            plot(ax, tw, win(w).(signals{s, 2}), 'k', 'LineWidth', 2.5, 'DisplayName', 'Switching');
            for k = 1:n
                plot(ax, tw, win(w).(signals{s, 1})(:, k), style(k), 'Color', color(k, :), ...
                     'LineWidth', 1.5, 'DisplayName', names(k));
            end
            if ~isnan(win(w).mark)
                xline(ax, 1e6*(win(w).mark - win(w).t0), 'k:', 'Duty update', 'LineWidth', 1.2, ...
                      'HandleVisibility', 'off');
            end
            xlim(ax, [0, 1e6*p.T]);
            title(ax, sprintf('%s (t_0 = %.5f s)', win(w).title, win(w).t0));
            xlabel(ax, 't - t_0 [\mus]');
            if w == 1, ylabel(ax, signals{s, 3}); end
        end
        lgd = legend(ax);
        lgd.Layout.Tile = 'east';
    end

    %% 4. Metrics vs order
    figs(4) = plot_errors(metrics);

    %% 5-6. Simulation time
    [figs(5), figs(6)] = plot_timing(metrics);

    %% 7. Choice of the order
    figs(7) = plot_order_choice(metrics);
    figs(8) = plot_order_cost(metrics);
end

function fig = plot_order_choice(metrics)
%PLOT_ORDER_CHOICE Choice of the order by operation count (gssam_ops, gssam_order_gain).
%   Lines with one marker per order. Left: final ripple error of V and IL vs operations,
%   log-log (diminishing returns; star: suggested order). Right: gain of each step (error
%   reduction per added Gflop, plotted at the step's higher order) against the threshold;
%   steps without gain (error flat or rising) are gaps (log scale). The cost of each order:
%   plot_order_cost.
    gain_min = 0.05;
    if isfield(metrics.Properties.UserData, 'order_gain_min')
        gain_min = metrics.Properties.UserData.order_gain_min;
    end
    [g, best] = gssam_order_gain(metrics, GainMin=gain_min);
    V_label = "V_{" + metrics.Properties.UserData.V_side + "}";
    sig = ["V", "IL"]; lab = [V_label, "I_{L1}"]; mk = ["s-", "o-"];
    col = [0.85 0.325 0.098; 0 0.447 0.741];

    fig = figure('Name', 'GSSAM - choice of the order');
    tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
    conv = "";
    if ~best.converged
        conv = " (highest order tested: gains continue)";
    end
    title(tl, sprintf('Choice of the order: suggested %d (%s: %d, I_{L1}: %d)%s', best.order, V_label, ...
          best.V, best.IL, conv));
    subtitle(tl, sprintf('Cost: floating-point operations of one run (gssam\\_ops, figure order\\_cost); threshold %g %%-points per Gflop', gain_min));

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); set(ax, 'XScale', 'log', 'YScale', 'log');
    for s = 1:2
        y = g.("ripple_final_err_" + sig(s));
        plot(ax, g.ops, y, mk(s), 'Color', col(s, :), 'LineWidth', 1.5, 'DisplayName', lab(s));
        text(ax, g.ops, y, " " + string(g.order), 'Color', col(s, :), 'FontSize', 8, ...
             'VerticalAlignment', 'bottom');
        k = g.order == best.(sig(s));
        plot(ax, g.ops(k), y(k), 'p', 'Color', col(s, :), 'MarkerSize', 14, ...
             'MarkerFaceColor', col(s, :), 'HandleVisibility', 'off');
    end
    xlabel(ax, 'Operations [Gflop]'); ylabel(ax, 'Final ripple error [% of switching ripple]');
    title(ax, 'Error vs cost (labels: order; star: suggested)');
    legend(ax, 'Location', 'southwest');

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); set(ax, 'YScale', 'log');
    for s = 1:2
        y = g.("gain_" + sig(s));
        y(y <= 0) = NaN;                              % no gain: gap on the log axis
        plot(ax, g.order, y, mk(s), 'Color', col(s, :), 'LineWidth', 1.5, 'DisplayName', lab(s));
        k = g.order == best.(sig(s));
        plot(ax, g.order(k), y(k), 'p', 'Color', col(s, :), 'MarkerSize', 14, ...
             'MarkerFaceColor', col(s, :), 'HandleVisibility', 'off');
    end
    yline(ax, gain_min, 'k--', sprintf('threshold %g', gain_min), 'HandleVisibility', 'off');
    xlabel(ax, 'Order (gain of the step from the previous order)');
    ylabel(ax, 'Gain [%-points of ripple error per Gflop]');
    title(ax, 'Gain per step: -\Delta error / \Delta operations');
    legend(ax, 'Location', 'northeast');
end

function fig = plot_order_cost(metrics)
%PLOT_ORDER_COST Floating-point operations of one run per order (gssam_ops): total, the
%   steps and the matrix updates, log scale (MATLAB's default line colors).
    ud = metrics.Properties.UserData;
    fig = figure('Name', 'GSSAM - cost of one run');
    ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); set(ax, 'YScale', 'log');
    plot(ax, metrics.order, metrics.ops/1e9, '.-', 'LineWidth', 1.5, 'MarkerSize', 14, 'DisplayName', 'total');
    plot(ax, metrics.order, metrics.step_ops/1e9, 'o-', 'LineWidth', 1.5, 'DisplayName', ...
         sprintf('steps: %d per run (x = \\Phi x + G_0u + G_1\\Delta u, 2n^2 + 12n each)', ud.n_steps));
    plot(ax, metrics.order, metrics.update_ops/1e9, 's-', 'LineWidth', 1.5, 'DisplayName', ...
         sprintf('matrix updates: %d per run (one expm of n + 6 each time a phase takes a new duty)', ud.n_updates));
    xlabel(ax, 'Order'); ylabel(ax, 'Operations [Gflop]');
    title(ax, 'Cost of one GSSAM run (exact step): floating-point operations (gssam\_ops)');
    legend(ax, 'Location', 'southeast');
end

function fig = plot_errors(metrics)
%PLOT_ERRORS Errors versus approximation order (from compare_gssam).
%   Left: ripple error (y - its centred period average) in the initial, step and final windows,
%   % of the switching ripple. Right: DC (averaged model) error.
    V_label = "V_{" + metrics.Properties.UserData.V_side + "}";   % load-side bus voltage
    fig = figure('Name', 'GSSAM - error vs order');
    tl = tiledlayout(1, 2, 'TileSpacing', 'compact');
    title(tl, 'Accuracy versus approximation order');

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    series = {'ripple_init_err_IL', 'o:', 'I_{L1} initial'; 'ripple_init_err_V', 's:', V_label + " initial"; ...
              'ripple_step_err_IL', 'o--', 'I_{L1} after step'; 'ripple_step_err_V', 's--', V_label + " after step"; ...
              'ripple_final_err_IL', 'o-', 'I_{L1} final'; 'ripple_final_err_V', 's-', V_label + " final"; ...
              'change_IL', 'd-.', 'I_{L1} change vs previous order'};
    colors = lines(2);
    for s = 1:size(series, 1)
        c = colors(1 + endsWith(series{s, 1}, '_V'), :);
        if series{s, 1} == "change_IL", c = [0.3 0.3 0.3]; end
        plot(ax, metrics.order, metrics.(series{s, 1}), series{s, 2}, 'Color', c, 'LineWidth', 1.5, ...
             'DisplayName', series{s, 3});
    end
    set(ax, 'YScale', 'log'); xticks(ax, unique(metrics.order));
    xlabel(ax, 'Approximation order'); ylabel(ax, 'RMS ripple error [% of switching ripple]');
    title(ax, 'Ripple (y - its period average)');
    legend(ax, 'Location', 'southoutside', 'NumColumns', 2);

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    yyaxis(ax, 'left');
    plot(ax, metrics.order, 1e3*metrics.dc_err_V, 's-', 'LineWidth', 1.5, 'DisplayName', V_label + " whole run");
    plot(ax, metrics.order, 1e3*metrics.dc_init_err_V, 's:', 'LineWidth', 1.5, 'DisplayName', V_label + " initial");
    plot(ax, metrics.order, 1e3*metrics.dc_step_err_V, 's--', 'LineWidth', 1.5, 'DisplayName', V_label + " after step");
    ylabel(ax, "RMS error " + V_label + " [mV]");
    yyaxis(ax, 'right');
    plot(ax, metrics.order, 1e3*metrics.dc_err_IL, 'o-', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} whole run');
    plot(ax, metrics.order, 1e3*metrics.dc_init_err_IL, 'o:', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} initial');
    plot(ax, metrics.order, 1e3*metrics.dc_step_err_IL, 'o--', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} after step');
    ylabel(ax, 'RMS error I_{L1} [mA]');
    xticks(ax, unique(metrics.order)); xlabel(ax, 'Approximation order');
    title(ax, 'DC component (averaged model)');
    legend(ax, 'Location', 'southoutside', 'NumColumns', 2);
end

function [fig_total, fig_parts] = plot_timing(metrics)
%PLOT_TIMING Wall time of each GSSAM run, with the switching model as text.
%   [fig_total, fig_parts] = PLOT_TIMING(metrics) creates
%     fig_total  one bar per GSSAM order with its total time (sim()); each
%                label also shows how many times faster than the switching run
%     fig_parts  one bar chart per part of the time:
%                Execution, Compile, Others (sim() overhead)
%   The switching (Simscape) run is much slower, so it is not drawn (it would
%   squash the GSSAM bars): its times are written in the titles instead.
%   Uses the time columns of compare_gssam and metrics.Properties.UserData
%   (switching_time, and switching_init / switching_exec when recorded).

    ud = metrics.Properties.UserData;
    sw_init = NaN; sw_exec = NaN;
    if isfield(ud, 'switching_init'), sw_init = ud.switching_init; end
    if isfield(ud, 'switching_exec'), sw_exec = ud.switching_exec; end
    sw_other = max(ud.switching_time - sw_init - sw_exec, 0);   % NaN without the breakdown

    labels = "Order " + string(metrics.order);
    exec_main = metrics.exec_time;                      % the run whose sim_time is shown
    if ismember('exec_time_main', metrics.Properties.VariableNames)
        exec_main = metrics.exec_time_main;
    end
    other = max(metrics.sim_time - metrics.init_time - exec_main, 0);

    %% Total time
    fig_total = figure('Name', 'GSSAM - total time');
    ax = axes(fig_total);
    time_bars(ax, labels, metrics.sim_time, ud.switching_time);
    ylabel(ax, 'Wall time [s]');
    title(ax, 'Total time of one run (compile + execution + overhead, same simulated time for all)');
    subtitle(ax, sprintf('Switching model: %s', sw_text(ud.switching_time)));

    %% Parts of the time
    fig_parts = figure('Name', 'GSSAM - time by part');
    tl = tiledlayout(fig_parts, 1, 3, 'TileSpacing', 'compact');
    title(tl, 'Time of one run, by part');
    exec_name = 'Execution';
    if ismember('exec_time_std', metrics.Properties.VariableNames) && any(~isnan(metrics.exec_time_std))
        exec_name = 'Execution (mean of the timing runs)';
    end
    parts = {exec_name, metrics.exec_time, sw_exec; ...
             'Compile',   metrics.init_time, sw_init; ...
             'Others',    other,             sw_other};
    for i = 1:size(parts, 1)
        ax = nexttile(tl);
        time_bars(ax, labels, parts{i, 2}, parts{i, 3});
        title(ax, parts{i, 1});
        subtitle(ax, "Switching model: " + sw_text(parts{i, 3}));
        ylabel(ax, 'Wall time [s]');
    end
end

function time_bars(ax, labels, values, sw_value)
%TIME_BARS One bar per GSSAM run, labelled with its time and the speed-up
%   relative to the switching model (sw_value; omitted when NaN).
    hold(ax, 'on'); grid(ax, 'on');
    bar(ax, categorical(labels, labels), values, 'FaceColor', [0 0.447 0.741]);
    txt = compose("%.3g s", values);
    if ~isnan(sw_value)
        txt = txt + compose("\n(%.0f× faster)", sw_value./values);
    end
    text(ax, 1:numel(values), values, txt, ...
         'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9);
    ylim(ax, [0, 1.2*max([values; eps])]);
    xtickangle(ax, 30);
end

function s = sw_text(value)
    if isnan(value)
        s = "not recorded";
    else
        s = sprintf("%.1f s", value);
    end
end
