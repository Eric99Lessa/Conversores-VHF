function figs = plot_gssam_comparison(gssam, sw, p, metrics)
%PLOT_GSSAM_COMPARISON Figures comparing the GSSAM orders with the switching model.
%   figs = PLOT_GSSAM_COMPARISON(gssam, sw, p, metrics) creates:
%     1. Averaged Vout and IL1 over the whole test (DC components vs the
%        switching signals averaged over one period)
%     2. Vout over one PWM period: initial steady state, duty step, final steady state
%     3. IL1, same windows (gssam_windows; 2 and 3: instantaneous outputs computed
%        in the GSSAM model, dense log res.win)
%     4. Error metrics versus approximation order (plot_gssam_errors)
%     5. Total wall time of each run vs the switching model (plot_gssam_timing)
%     6. Wall time split into execution, compile, other
%   Line color: order. Switching model: thick black line.

    n = numel(gssam);
    orders_all = cellfun(@(g) g.order, gssam);
    [~, ~, order_idx] = unique(orders_all);
    colors = lines(max(order_idx));
    color = colors(order_idx, :);                       % same color per order
    style = repmat("--", n, 1);
    names = "Order " + string(orders_all(:));
    t_upd = ceil(p.t_step/p.T_ctrl)*p.T_ctrl;    % new duty is applied at the next update

    %% 1. Averaged signals
    figs(1) = figure('Name', 'GSSAM - averaged signals');
    tl = tiledlayout(2, 1, 'TileSpacing', 'compact');
    title(tl, sprintf('Duty step %.2f \\rightarrow %.2f at t = %.3f s (duty updated at %.0f Hz)', ...
          p.d0, p.d1, t_upd, p.f_ctrl));
    t_avg = (p.T/2:p.T:p.t_end - p.T/2).';
    sw_avg = period_average(sw.t, [sw.Vout, sw.IL(:, 1)], p.T, t_avg + p.T/2);   % centred on t_avg (as compare_gssam)
    labels = ["V_{out} [V]", "I_{L1} [A]"];
    for s = 1:2
        ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
        plot(ax, t_avg, sw_avg(:, s), 'k', 'LineWidth', 2.5, 'DisplayName', 'Switching (centred period average)');
        for k = 1:n
            if s == 1, y = gssam{k}.Vout_avg; else, y = gssam{k}.IL_avg(:, 1); end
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
        win(w).sw_Vout = interp1(sw.t, sw.Vout, win(w).t);
        win(w).sw_IL = interp1(sw.t, sw.IL(:, 1), win(w).t);
        win(w).Vout = zeros(n_pts, n);
        win(w).IL = zeros(n_pts, n);
        for k = 1:n
            win(w).Vout(:, k) = interp1(gssam{k}.win.t, gssam{k}.win.Vout, win(w).t);
            win(w).IL(:, k) = interp1(gssam{k}.win.t, gssam{k}.win.IL(:, 1), win(w).t);
        end
    end
    signals = {"Vout", "sw_Vout", "V_{out} [V]", "Output voltage"; ...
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
    figs(4) = plot_gssam_errors(metrics);

    %% 5-6. Simulation time
    [figs(5), figs(6)] = plot_gssam_timing(metrics);
end
