function files = plot_control_results(runs, names, prefix, options)
%PLOT_CONTROL_RESULTS Figures of closed-loop runs: what the plant did and what the controller saw.
%   files = PLOT_CONTROL_RESULTS(runs, names, prefix) with runs a cell array of results of
%   simulate_converter (with res.est, controller_results) and names their labels (e.g. the
%   control laws). Writes PNG files <prefix>_current.png / _voltage.png (one run) and returns
%   their paths (standard plot functions, common/plot):
%     one run     current: top the true phase current (gray: the plant's logged signal, ripple
%                 included: for a GSSAM plant its dense output res.win, logged over the whole run
%                 with LogWindows=[0 p.t_end]; the CasADi plant has no ripple: its averaged state), the current the
%                 controller used (res.est.IL: ADC samples or the observer's estimate) and the
%                 reference; bottom the duty. voltage: top the true (gray) and the controller's V_LV and
%                 V_HV; bottom the duty.
%     several     <prefix>_compare_current.png / _voltage.png: what each controller used
%                 (current and reference; V_LV and V_HV, a plot each) and each duty; with PlantAverage=T (s) the
%                 plant's true phase current and voltages averaged over T (centred, every T/4;
%                 e.g. the PWM period: what the metrics of step_metrics see) instead. One colour per
%                 run; a run without the reference prefilter takes its sibling's (same label without
%                 ", no prefilter"), dashed.
%   PLOT_CONTROL_RESULTS(..., Phase=k) plots phase k (default 1, U); Title= adds a title line;
%   TimeRange=[t1 t2] (s) plots that interval (default the whole run). The current plots
%   always show the designed (pole-placement) response of the feedback linearization (perfect
%   cancellation, expected_current), black dotted: gains Expected=[Kp Ki], by default those of
%   the first feedback-linearization or model-free run (res.ctrl; none if every run is a PI); if
%   one of those runs has no reference prefilter (ctrl.ref_beta 0), also the response with the
%   PI's zero (gray).

    arguments
        runs (1,:) cell
        names (1,:) string
        prefix (1,1) string
        options.Phase (1,1) double {mustBeInteger, mustBePositive} = 1
        options.Title (1,1) string = ""
        options.TimeRange (1,2) double = [-Inf Inf]
        options.Expected double = []
        options.PlantAverage (1,1) double = NaN
    end
    if isempty(options.Expected)
        options.Expected = design_gains(runs);
    end
    nopf = cellfun(@(r) ismember(r.ctrl.mode, [2 3]) && r.ctrl.ref_beta == 0, runs);
    k = options.Phase;  T = options.PlantAverage;  tr = options.TimeRange;
    IL = "i_{L" + k + "}";
    e = runs{1}.est;
    design = [design_rows(e, options.Expected, any(nopf), tr); line_row(e.t, e.IL_ref(:, 1), "reference", "black", "stairs--", tr)];

    if isscalar(runs)
        r = true_signals(runs{1});
        ttl = strip(options.Title + " – " + names(1), " ");
        duty = {line_row(e.t, e.duty(:, k), "", 1, "stairs", tr)};
        cur = [line_row(r.t, r.IL(:, k), "plant", "gray", "-", tr); design; ...
               line_row(e.t, e.IL(:, k), "controller", 1, "stairs", tr)];
        files = draw([{cur}, duty], [IL + " (A)", "duty"], ttl, prefix + "_current.png");
        vol = [line_row(r.t, r.V_LV, "plant", "gray", "-", tr); line_row(r.t, r.V_HV, "", "gray", "-", tr); ...
               line_row(e.t, e.V_LV, "V_{LV}, controller", 1, "stairs", tr); ...
               line_row(e.t, e.V_HV, "V_{HV}, controller", 2, "stairs", tr)];
        files(2) = draw([{vol}, duty], ["voltage (V)", "duty"], ttl, prefix + "_voltage.png");
        return
    end

    [~, ~, colour] = unique(erase(names, ", no prefilter"), 'stable');
    n = numel(runs);
    rows = struct('IL', {cell(n, 5)}, 'V_LV', {cell(n, 5)}, 'V_HV', {cell(n, 5)}, 'duty', {cell(n, 5)});
    for j = 1:n
        dash = "-";
        if nopf(j), dash = "--"; end
        held = "";
        if isnan(T), held = "stairs"; end          % a controller signal: held between updates
        for s = ["IL", "V_LV", "V_HV"]
            [t, y] = signal(runs{j}, s, 1 + (s == "IL")*(k - 1), T);
            rows.(s)(j, :) = line_row(t, y, names(j), colour(j), held + dash, tr);
        end
        rows.duty(j, :) = line_row(runs{j}.est.t, runs{j}.est.duty(:, k), "", colour(j), "stairs" + dash, tr);
    end
    what = ", controller";
    if ~isnan(T), what = sprintf(", %.3g ms mean", 1e3*T); end
    files = draw({[design; rows.IL], rows.duty}, [IL + what + " (A)", "duty"], options.Title, prefix + "_compare_current.png");
    files(2) = draw({rows.V_LV, rows.V_HV, rows.duty}, ["V_{LV}" + what + " (V)", "V_{HV}" + what + " (V)", "duty"], ...
                    options.Title, prefix + "_compare_voltage.png");
end

function file = draw(tiles, ylabels, ttl, file)
%DRAW One figure: a plot per cell of tiles (rows of plot_signals), one legend on the right (the first
%   plot's; the others have the same colours).
    n = numel(tiles);
    [f, tl] = new_figure(n, 1, Title=ttl);
    for i = 1:n
        leg = "none";  xl = "";
        if i == 1, leg = "east"; end
        if i == n, xl = "t (ms)"; end
        t = cell2mat(cellfun(@(x) [min(x), max(x)], tiles{i}(:, 1), 'UniformOutput', false));
        y = cell2mat(cellfun(@(x) [min(x), max(x)], tiles{i}(:, 2), 'UniformOutput', false));
        yl = [];  y = [min(y(:, 1)), max(y(:, 2))];
        if diff(y) < 1e-3*abs(y(1)), yl = mean(y) + 0.01*abs(y(1))*[-1 1]; end   % a constant (DC source): not its numerical noise
        plot_signals(nexttile(tl), tiles{i}, YLabel=ylabels(i), XLabel=xl, Legend=leg, XLim=[min(t(:, 1)), max(t(:, 2))], YLim=yl);
    end
    save_figure(f, file);
end

function row = line_row(t, y, name, key, style, tr)
%LINE_ROW A row of plot_signals: the samples inside the time range tr (s), time in ms.
    in = t >= tr(1) & t <= tr(2);
    row = {1e3*t(in), y(in), name, key, style};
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

function rows = design_rows(e, gains, zero, tr)
%DESIGN_ROWS The designed FL response (expected_current) on the controller's reference, black
%   dotted; with zero, also the response without the prefilter (the PI's zero stays), gray.
    rows = cell(0, 5);
    if isempty(gains)
        return
    end
    t = linspace(e.t(1), e.t(end), 20*numel(e.t)).';
    if zero
        rows = line_row(t, expected_current(t, e.t, e.IL_ref(:, 1), gains(1), gains(2), false), ...
                        "FL design, no prefilter", "gray", "-", tr);
    end
    rows = [rows; line_row(t, expected_current(t, e.t, e.IL_ref(:, 1), gains(1), gains(2)), "FL design", "black", ":", tr)];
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
