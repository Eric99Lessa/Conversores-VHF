function files = plot_control_results(runs, names, prefix, options)
%PLOT_CONTROL_RESULTS Figures of closed-loop runs: what the plant did and what the controller saw.
%   files = PLOT_CONTROL_RESULTS(runs, names, prefix) with runs a cell array of results of
%   simulate_converter (with res.est, controller_results) and names their labels (e.g. the
%   control laws). Writes PNG files <prefix>_current.png / _voltage.png (one run) and returns
%   their paths:
%     one run     current: top the true phase current (the plant's logged signal, ripple
%                 included: for a GSSAM plant its dense output res.win, logged over the whole run
%                 with LogWindows=[0 p.t_end]; the CasADi plant has no ripple: its averaged state), the current the
%                 controller used (res.est.IL: ADC samples or the observer's estimate) and the
%                 reference; bottom the duty. voltage: top the true and the controller's V_LV and
%                 V_HV; bottom the duty.
%     several     <prefix>_compare_current.png / _voltage.png: only what each controller used
%                 (current and reference; voltages) and each duty (no true signals).
%   PLOT_CONTROL_RESULTS(..., Phase=k) plots phase k (default 1, U); Title= adds a title line;
%   TimeRange=[t1 t2] (s) plots that interval (default the whole run).

    arguments
        runs (1,:) cell
        names (1,:) string
        prefix (1,1) string
        options.Phase (1,1) double {mustBeInteger, mustBePositive} = 1
        options.Title (1,1) string = ""
        options.TimeRange (1,2) double = [NaN NaN]
    end
    k = options.Phase;
    ph = "UVW";
    ph = ph{1}(k);
    files = strings(0);
    tr = options.TimeRange;
    if isscalar(runs)
        r = true_signals(runs{1});
        e = runs{1}.est;
        tag = prefix;
        f = new_figure(options.Title + " – " + names(1));
        ax = nexttile;
        plot(ax, r.t*1e3, r.IL(:, k), 'Color', [0.55 0.7 0.95], 'DisplayName', "I_{L," + ph + "} plant");
        hold(ax, 'on');
        stairs(ax, e.t*1e3, e.IL(:, k), 'Color', [0 0.3 0.75], 'LineWidth', 1.4, 'DisplayName', "I_{L," + ph + "} controller");
        stairs(ax, e.t*1e3, e.IL_ref, 'k--', 'LineWidth', 1.1, 'DisplayName', "reference");
        finish(ax, "current (A)", "north");
        duty_axes(e, k, "duty " + ph, [0 0.3 0.75]);
        files(end + 1) = save_figure(f, tr, tag + "_current.png");
        f = new_figure(options.Title + " – " + names(1));
        ax = nexttile;
        plot(ax, r.t*1e3, r.V_LV, 'Color', [0.95 0.65 0.45], 'DisplayName', "V_{LV} plant");
        hold(ax, 'on');
        plot(ax, r.t*1e3, r.V_HV, 'Color', [0.55 0.85 0.55], 'DisplayName', "V_{HV} plant");
        stairs(ax, e.t*1e3, e.V_LV, 'Color', [0.8 0.35 0], 'LineWidth', 1.4, 'DisplayName', "V_{LV} controller");
        stairs(ax, e.t*1e3, e.V_HV, 'Color', [0 0.5 0], 'LineWidth', 1.4, 'DisplayName', "V_{HV} controller");
        finish(ax, "voltage (V)", "east");
        duty_axes(e, k, "duty " + ph, [0 0.3 0.75]);
        files(end + 1) = save_figure(f, tr, tag + "_voltage.png");
    else
        cols = lines(numel(runs));
        f = new_figure(options.Title + " – comparison");
        ax = nexttile;
        hold(ax, 'on');
        for j = 1:numel(runs)
            e = runs{j}.est;
            stairs(ax, e.t*1e3, e.IL(:, k), 'Color', cols(j, :), 'LineWidth', 1.3, 'DisplayName', "I_{L," + ph + "} " + names(j));
        end
        stairs(ax, e.t*1e3, e.IL_ref, 'k--', 'LineWidth', 1.1, 'DisplayName', "reference");
        finish(ax, "current used by the controller (A)", "north");
        compare_duties(runs, names, k, ph, cols);
        files(end + 1) = save_figure(f, tr, prefix + "_compare_current.png");
        f = new_figure(options.Title + " – comparison");
        ax = nexttile;
        hold(ax, 'on');
        for j = 1:numel(runs)
            e = runs{j}.est;
            stairs(ax, e.t*1e3, e.V_LV, '-', 'Color', cols(j, :), 'LineWidth', 1.3, 'DisplayName', "V_{LV} " + names(j));
            stairs(ax, e.t*1e3, e.V_HV, '--', 'Color', cols(j, :), 'LineWidth', 1.3, 'DisplayName', "V_{HV} " + names(j));
        end
        finish(ax, "voltages used by the controller (V)", "east");
        compare_duties(runs, names, k, ph, cols);
        files(end + 1) = save_figure(f, tr, prefix + "_compare_voltage.png");
    end
end

function r = true_signals(res)
%TRUE_SIGNALS The plant's signals with the ripple: a GSSAM run's dense output res.win when it was
%   logged over the whole run (simulate_converter LogWindows=[0 t_end]), else res.t / IL / V_*.
    r = res;
    if isfield(res, 'win') && ~isempty(res.win.t) && res.win.t(1) <= res.t(1) + res.est.t(2) ...
            && res.win.t(end) >= res.t(end) - res.est.t(2)
        r = res.win;
    end
end

function f = new_figure(ttl)
    f = figure('Visible', 'off', 'Position', [0 0 1100 700]);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, ttl, 'Interpreter', 'tex', 'FontSize', 11);
end

function finish(ax, ylab, loc)
    ylabel(ax, ylab);
    axis(ax, 'tight');
    xl = xlim(ax);  yl = ylim(ax);
    ylim(ax, yl + [-0.05 0.25]*diff(yl));     % room for the legend
    xlim(ax, xl);
    grid(ax, 'on');
    legend(ax, 'Location', loc, 'NumColumns', 2);
end

function duty_axes(e, k, label, col)
    ax = nexttile;
    stairs(ax, e.t*1e3, e.duty(:, k), 'Color', col, 'LineWidth', 1.3, 'DisplayName', label);
    ylabel(ax, 'duty');
    xlabel(ax, 't (ms)');
    axis(ax, 'tight');
    grid(ax, 'on');
    legend(ax, 'Location', 'northwest');
end

function compare_duties(runs, names, k, ph, cols)
    ax = nexttile;
    hold(ax, 'on');
    for j = 1:numel(runs)
        e = runs{j}.est;
        stairs(ax, e.t*1e3, e.duty(:, k), 'Color', cols(j, :), 'LineWidth', 1.3, 'DisplayName', "duty " + ph + " " + names(j));
    end
    ylabel(ax, 'duty');
    xlabel(ax, 't (ms)');
    axis(ax, 'tight');
    grid(ax, 'on');
    legend(ax, 'Location', 'northwest');
end

function file = save_figure(f, tr, file)
    if all(isfinite(tr))
        ax = findobj(f, 'Type', 'axes');
        for a = ax.'
            xlim(a, tr*1e3);
            yl = [inf -inf];
            for h = findobj(a, '-property', 'YData').'
                x = h.XData;  y = h.YData;
                in = x >= tr(1)*1e3 & x <= tr(2)*1e3;
                if any(in)
                    yl = [min(yl(1), min(y(in))), max(yl(2), max(y(in)))];
                end
            end
            top = 0.05 + 0.20*~isempty(a.Legend);   % room for the legend
            ylim(a, yl + [-0.05 top]*diff(yl));
        end
    end
    exportgraphics(f, file, 'Resolution', 110);
    close(f);
end
