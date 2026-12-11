%RUN_DCM_STUDY Compare the DCM plants with the switching model (Simscape) on every dcm_cases case.
%   Every model is a plant of simulate_converter (interleaved_3ph_converter), open loop, the
%   Controller writing the duty profile (and, Bidirectional, its dead-time compensation):
%     exact        Plant "PWL": exact event-driven switched model, zero-current intervals
%     avg_ccm      Plant "GSSAM_DCM", Order 0, "ccm": the classic averaged model (no DCM)
%     avg_dcm      "GSSAM_DCM", Order 0, "average", DCMSubsteps 5: full-order averaged DCM model (Sun et al.)
%     h12_ccm      "GSSAM_DCM", Order 12, "ccm": the GSSAM's assumption (with dead time)
%     h12_avg      "GSSAM_DCM", Order 12, "average", DCMSubsteps 5: intervals from the mean current
%     h12_edge     "GSSAM_DCM", Order 12, "edge": intervals from the waveform at each pulse start
%     h6_edge      the same at order 6
%     gssam        the project's default plant (GSSAM_expint, order 12)
%   Starts: Simscape and PWL at the GSSAM's (CCM) waveforms at t = 0, the GSSAM_DCM runs at their
%   own "ccm" steady state (dcm_steady_state). Errors against Simscape: period means over
%   [kT, (k+1)T) (all phases pooled, RMS) in three windows (PWL: from its samples every T_sensor;
%   GSSAM plants: the DC states), and the instantaneous waveform in three dense windows (10 periods
%   each). Currents toward the load (res.IL of every plant). Writes results/<stamp>/ (metrics.csv,
%   study.mat, figures) and, with docs = true, docs/img/. Simscape runs cached in reference/.

docs = true;
cases = dcm_cases();
only = [];                                     % e.g. [1 2]: a subset
N = 12;
avg_win = [0.005 0.02; 0.021 0.04; 0.08 0.1];  % before the step, after it, final
den_win = [0.0185 0.019; 0.0235 0.024; 0.0995 0.1];
win_names = ["pre", "step", "end"];
% order 12 only (user, 2026-12-11: the comparison with the GSSAM at its order; the order choice is a
% separate study): avg_ccm, avg_dcm, h6_edge stay defined below, their last run is results/20261210_185227
models = ["exact", "h12_ccm", "h12_avg", "h12_edge", "gssam"];
runs = struct( ...                             % simulate_converter options of each model
    'exact',    {{"Plant", "PWL"}}, ...
    'avg_ccm',  {{"Plant", "GSSAM_DCM", "Order", 0, "DCMPredictor", "ccm"}}, ...
    'avg_dcm',  {{"Plant", "GSSAM_DCM", "Order", 0, "DCMPredictor", "average", "DCMSubsteps", 5}}, ...
    'h12_ccm',  {{"Plant", "GSSAM_DCM", "Order", N, "DCMPredictor", "ccm"}}, ...
    'h12_avg',  {{"Plant", "GSSAM_DCM", "Order", N, "DCMPredictor", "average", "DCMSubsteps", 5}}, ...
    'h12_edge', {{"Plant", "GSSAM_DCM", "Order", N, "DCMPredictor", "edge"}}, ...
    'h6_edge',  {{"Plant", "GSSAM_DCM", "Order", 6, "DCMPredictor", "edge"}}, ...
    'gssam',    {{"Plant", "GSSAM_expint", "Order", N}});

here = fileparts(mfilename('fullpath'));
stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
out = fullfile(here, "results", stamp);
mkdir(out);
if isempty(only), only = 1:numel(cases); end

rows = {};
store = struct();
for ci = only
    c = cases(ci);
    p = c.p;
    fprintf("== %s\n", c.name);
    side = setdiff(["LV", "HV"], bus_sides(p));          % load side
    sw = reference_run(c);
    V_sw = sw.("V_" + side);
    [tc, Ysw] = dcm_period_means(sw.t, [sw.IL, V_sw], p.T, p.t_end);

    R = struct();
    for m = models
        o = runs.(m);
        r = simulate_converter(p, o{:}, LogWindows=den_win, MaxRunTime=1800);
        if m == "exact"                                  % samples every T_sensor
            [t_dc, Y] = dcm_period_means(r.t, [r.IL, r.("V_" + side)], p.T, p.t_end);
            R.(m) = struct('t_dc', t_dc, 'IL_dc', Y(:, 1:end - 1), 'V_dc', Y(:, end), ...
                           'win', struct('t', r.t, 'IL', r.IL, 'V', r.("V_" + side)), ...
                           'idle', idle_fraction(r.t, r.IL, p.T, p.t_end), 'exec_time', r.exec_time, 'n_states', NaN);
        else
            R.(m) = struct('t_dc', r.t_dc, 'IL_dc', r.IL_avg, 'V_dc', r.("V_" + side + "_avg"), ...
                           'win', struct('t', r.win.t, 'IL', r.win.IL, 'V', r.win.("V_" + side)), ...
                           'exec_time', r.exec_time, 'n_states', r.n_states);
        end
    end

    for m = models
        r = R.(m);
        Ym = [interp1(r.t_dc, r.IL_dc, tc, 'linear', NaN), interp1(r.t_dc, r.V_dc, tc, 'linear', NaN)];
        E = Ym - Ysw;
        if m == "exact"
            % PWL's means come from its samples (trapezoids, T/30): Simscape's the same way at those
            % instants, so the error is the model's, not the quadrature's (~1 mA)
            [~, Ys] = dcm_period_means(r.win.t, interp1(sw.t, [sw.IL, V_sw], r.win.t), p.T, p.t_end);
            E = Ym - Ys;
        end
        row = {c.name, m};
        for w = 1:3
            k = tc > avg_win(w, 1) & tc < avg_win(w, 2);
            e = E(k, :);
            row = [row, {rms_all(e(:, 1:3)), rms_all(e(:, 4))}]; %#ok<AGROW>
        end
        for w = 1:3
            if startsWith(m, "avg_")                  % order 0: no waveform
                row = [row, {NaN, NaN}]; %#ok<AGROW>
                continue
            end
            k = r.win.t >= den_win(w, 1) & r.win.t <= den_win(w, 2);
            yref = interp1(sw.t, [sw.IL, V_sw], r.win.t(k));
            e = [r.win.IL(k, :), r.win.V(k)] - yref;
            row = [row, {rms_all(e(:, 1:3)), rms_all(e(:, 4))}]; %#ok<AGROW>
        end
        rows(end + 1, :) = [row, {r.exec_time, r.n_states}]; %#ok<SAGROW>
    end
    store.(c.name) = struct('label', c.label, 'tc', tc, 'Ysw', Ysw, 'sw_t', sw.t, 'sw_IL', sw.IL, ...
                            'sw_V', V_sw, 'R', R, 'idle_exact', R.exact.idle, 'side', side);
    dcm_plot_case(store.(c.name), c, out, docs, here);
end

names = ["case", "model"];
for w = win_names, names = [names, "avg_IL_" + w, "avg_V_" + w]; end %#ok<AGROW>
for w = win_names, names = [names, "inst_IL_" + w, "inst_V_" + w]; end %#ok<AGROW>
names = [names, "exec_time", "n_states"];
metrics = cell2table(rows, 'VariableNames', cellstr(names));
writetable(metrics, fullfile(out, "metrics.csv"));
save(fullfile(out, "study.mat"), 'metrics', 'store', '-v7.3');
disp(metrics(:, ["case", "model", "avg_IL_step", "avg_V_step", "inst_IL_step", "avg_IL_end", "inst_IL_end", "exec_time"]))
fprintf("Results: %s\n", out);

function sw = reference_run(c)
%REFERENCE_RUN Simscape run of a case (simulate_converter), cached in dcm/reference/<name>_<stamp>.mat
%   (saved_runs; the fields of p the switching plant does not use are ignored).
    folder = fullfile(fileparts(mfilename('fullpath')), "reference");
    ignore = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
              "expint_spp", "expint_dense_pts", "R_closed", "R_open", "t_dead_shift", ...
              "adc_noise_counts", "var_IL", "var_LV", "var_HV"];
    [sw, file] = saved_runs("load", folder, c.name, c.p, Ignore=ignore);
    if ~isempty(sw)
        fprintf("  %s: loading %s\n", c.name, file);
        return
    end
    sw = simulate_converter(c.p, Plant="Simscape");
    sw = rmfield(sw, intersect(fieldnames(sw), "ctrl"));
    saved_runs("save", folder, c.name, c.p, sw);
end

function idle = idle_fraction(t, IL, T, t_end)
%IDLE_FRACTION Fraction of each period [kT, (k+1)T) a phase sits at zero current (PWL samples:
%   exactly 0 when idle; resolution T/samples per period).
    n = floor(t_end/T + 1e-9);
    k = min(floor(t/T + 1e-9) + 1, n);
    idle = zeros(n, size(IL, 2));
    for j = 1:size(IL, 2)
        idle(:, j) = accumarray(k, IL(:, j) == 0, [n 1], @mean);
    end
end

function v = rms_all(e)
    v = sqrt(mean(e(:).^2, 'omitnan'));
end
