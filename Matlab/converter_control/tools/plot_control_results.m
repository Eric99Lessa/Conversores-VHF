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
%     several     <prefix>_compare_current.png / _voltage.png: what each controller used
%                 (current and reference; voltages) and each duty; with PlantAverage=T (s) the
%                 plant's true phase current and voltages averaged over T (centred, every T/4;
%                 e.g. the PWM period: what the metrics of step_metrics see) instead.
%   PLOT_CONTROL_RESULTS(..., Phase=k) plots phase k (default 1, U); Title= adds a title line;
%   TimeRange=[t1 t2] (s) plots that interval (default the whole run). The current plots
%   always show the designed (pole-placement) response of the feedback linearization (perfect
%   cancellation, expected_current), black dotted: gains Expected=[Kp Ki], by default those of
%   the first feedback-linearization or model-free run (res.ctrl; none if every run is a PI); if
%   one of those runs has no reference prefilter (ctrl.ref_beta 0), also the response with the
%   PI's zero (gray dotted).

    arguments
        runs (1,:) cell
        names (1,:) string
        prefix (1,1) string
        options.Phase (1,1) double {mustBeInteger, mustBePositive} = 1
        options.Title (1,1) string = ""
        options.TimeRange (1,2) double = [NaN NaN]
        options.Expected double = []
        options.PlantAverage (1,1) double = NaN
    end
    if isempty(options.Expected)
        options.Expected = design_gains(runs);
    end
    zero = any(cellfun(@(r) ismember(r.ctrl.mode, [2 3]) && r.ctrl.ref_beta == 0, runs));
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
        plot_expected(ax, e, options.Expected, zero);
        finish(ax, "current (A)");
        duty_axes(e, k, "duty " + ph, [0 0.3 0.75]);
        files(end + 1) = save_figure(f, tr, tag + "_current.png");
        f = new_figure(options.Title + " – " + names(1));
        ax = nexttile;
        plot(ax, r.t*1e3, r.V_LV, 'Color', [0.95 0.65 0.45], 'DisplayName', "V_{LV} plant");
        hold(ax, 'on');
        plot(ax, r.t*1e3, r.V_HV, 'Color', [0.55 0.85 0.55], 'DisplayName', "V_{HV} plant");
        stairs(ax, e.t*1e3, e.V_LV, 'Color', [0.8 0.35 0], 'LineWidth', 1.4, 'DisplayName', "V_{LV} controller");
        stairs(ax, e.t*1e3, e.V_HV, 'Color', [0 0.5 0], 'LineWidth', 1.4, 'DisplayName', "V_{HV} controller");
        finish(ax, "voltage (V)");
        duty_axes(e, k, "duty " + ph, [0 0.3 0.75]);
        files(end + 1) = save_figure(f, tr, tag + "_voltage.png");
    else
        % a run without the reference prefilter (FL / model-free) takes the color of its sibling
        % (same label without ", no prefilter"), dashed
        nopf = cellfun(@(r) ismember(r.ctrl.mode, [2 3]) && r.ctrl.ref_beta == 0, runs);
        [~, ~, ci] = unique(erase(names, ", no prefilter"), 'stable');
        cols = lines(max(ci));  cols = cols(ci, :);
        sty = repmat("-", 1, numel(runs));  sty(nopf) = "--";
        f = new_figure(options.Title + " – comparison");
        ax = nexttile;
        hold(ax, 'on');
        T = options.PlantAverage;  plant = ~isnan(T);
        src = "used by the controller";
        if plant
            src = sprintf("plant, %.3g ms average", 1e3*T);
        end
        for j = 1:numel(runs)
            e = runs{j}.est;
            [t, y] = signal(runs{j}, "IL", k, T);
            draw(ax, plant, t, y, sty(j), cols(j, :), "I_{L," + ph + "} " + names(j));
        end
        stairs(ax, e.t*1e3, e.IL_ref, 'k--', 'LineWidth', 1.1, 'DisplayName', "reference");
        plot_expected(ax, e, options.Expected, zero);
        finish(ax, "current, " + src + " (A)");
        compare_duties(runs, names, k, ph, cols, sty);
        files(end + 1) = save_figure(f, tr, prefix + "_compare_current.png");
        f = new_figure(options.Title + " – comparison");
        ax = nexttile;
        hold(ax, 'on');
        for j = 1:numel(runs)
            [t, y] = signal(runs{j}, "V_LV", 1, T);
            vs = ["-", "--"];                           % V_LV, V_HV; without the prefilter -. and :
            if nopf(j), vs = ["-.", ":"]; end
            draw(ax, plant, t, y, vs(1), cols(j, :), "V_{LV} " + names(j));
            [t, y] = signal(runs{j}, "V_HV", 1, T);
            draw(ax, plant, t, y, vs(2), cols(j, :), "V_{HV} " + names(j));
        end
        finish(ax, "voltages, " + src + " (V)");
        compare_duties(runs, names, k, ph, cols, sty);
        files(end + 1) = save_figure(f, tr, prefix + "_compare_voltage.png");
    end
end

function [t, y] = signal(res, name, k, T)
%SIGNAL Column k of a signal: the controller's (res.est, T NaN) or the plant's averaged over T.
    if isnan(T)
        t = res.est.t;  y = res.est.(name)(:, k);
        return
    end
    t = (res.t(1) + T/2:T/4:res.t(end) - T/2).';
    y = plant_average(res, name, k, T, t);
end

function draw(ax, plant, t, y, style, col, name)
%DRAW A plant average as a line, a controller signal as stairs (held between updates).
    if plant
        plot(ax, t*1e3, y, style, 'Color', col, 'LineWidth', 1.3, 'DisplayName', name);
    else
        stairs(ax, t*1e3, y, style, 'Color', col, 'LineWidth', 1.3, 'DisplayName', name);
    end
end

function g = design_gains(runs)
%DESIGN_GAINS [Kp_i Ki_i] of the first run whose law is the feedback linearization or the
%   model-free one (control_task modes 2, 3: the pole-placement design); [] otherwise.
    g = [];
    for j = 1:numel(runs)
        c = runs{j}.ctrl;
        if ismember(c.mode, [2 3])
            g = [c.Kp_i, c.Ki_i];
            return
        end
    end
end

function plot_expected(ax, e, gains, zero)
%PLOT_EXPECTED The designed FL response (expected_current) on the controller's reference, black
%   dotted; with zero, also the response without the prefilter (the PI's zero stays), gray dotted.
    if isempty(gains)
        return
    end
    t = linspace(e.t(1), e.t(end), 20*numel(e.t)).';
    plot(ax, t*1e3, expected_current(t, e.t, e.IL_ref(:, 1), gains(1), gains(2)), 'k:', 'LineWidth', 1.5, ...
         'DisplayName', "expected (FL design)");
    if zero
        plot(ax, t*1e3, expected_current(t, e.t, e.IL_ref(:, 1), gains(1), gains(2), false), ':', ...
             'Color', [0.5 0.5 0.5], 'LineWidth', 1.5, 'DisplayName', "expected, no prefilter");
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
    f = figure('Visible', 'off', 'Position', [0 0 1400 700]);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, ttl, 'Interpreter', 'tex', 'FontSize', 11);
end

function finish(ax, ylab)
%FINISH One legend per figure, outside the plots on the right (it never covers a line; the
%   duty below has the same colors, or its line is named by its y label).
    ylabel(ax, ylab);
    axis(ax, 'tight');
    xl = xlim(ax);  yl = ylim(ax);
    ylim(ax, yl + [-0.05 0.05]*diff(yl));
    xlim(ax, xl);
    grid(ax, 'on');
    lg = legend(ax);
    lg.Layout.Tile = 'east';
end

function duty_axes(e, k, label, col)
    ax = nexttile;
    stairs(ax, e.t*1e3, e.duty(:, k), 'Color', col, 'LineWidth', 1.3, 'DisplayName', label);
    ylabel(ax, label);
    xlabel(ax, 't (ms)');
    axis(ax, 'tight');
    grid(ax, 'on');
end

function compare_duties(runs, names, k, ph, cols, sty)
    ax = nexttile;
    hold(ax, 'on');
    for j = 1:numel(runs)
        e = runs{j}.est;
        stairs(ax, e.t*1e3, e.duty(:, k), sty(j), 'Color', cols(j, :), 'LineWidth', 1.3, 'DisplayName', "duty " + ph + " " + names(j));
    end
    ylabel(ax, "duty " + ph + " (colors as above)");
    xlabel(ax, 't (ms)');
    axis(ax, 'tight');
    grid(ax, 'on');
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
            ylim(a, yl + [-0.05 0.05]*diff(yl));   % (legends outside the axes)
        end
    end
    exportgraphics(f, file, 'Resolution', 110);
    close(f);
end
