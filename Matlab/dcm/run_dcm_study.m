%RUN_DCM_STUDY Compare the DCM models with the switching model (Simscape) on every dcm_cases case.
%   Models (all from the same start: Simscape's initial state, i.e. the GSSAM's CCM steady state at
%   the first duty; the harmonic models from their own "ccm" steady state):
%     exact        dcm_exact: event-driven switched model, zero-current intervals
%     avg_ccm      dcm_harmonic order 0, "ccm": the classic averaged model (no DCM)
%     avg_dcm      dcm_harmonic order 0, "average", Substeps 3: full-order averaged DCM model (Sun et al.)
%     h12_ccm      dcm_harmonic order 12, "ccm": the GSSAM's assumption (with dead time)
%     h12_avg      dcm_harmonic order 12, "average", Substeps 3: intervals from the mean current
%     h12_edge     dcm_harmonic order 12, "edge": intervals from the waveform at each pulse start
%     h6_edge      the same at order 6 (a quarter of the exponential's cost)
%     gssam        the project's plant, simulate_converter(p) (GSSAM_expint, order 12)
%   Errors against Simscape: period means over [kT, (k+1)T) (all phases pooled, RMS) in three
%   windows, and the instantaneous waveform in three dense windows (10 periods each). Currents in
%   the GSSAM's convention (toward the load side: i_dir * IL). Writes results/<stamp>/
%   (metrics.csv, study.mat, figures) and, with docs = true, docs/img/.

docs = true;
cases = dcm_cases();
only = [];                                     % e.g. [1 2]: a subset
N = 12;
avg_win = [0.005 0.02; 0.021 0.04; 0.08 0.1];  % before the step, after it, final
den_win = [0.0185 0.019; 0.0235 0.024; 0.0995 0.1];
win_names = ["pre", "step", "end"];
models = ["exact", "avg_ccm", "avg_dcm", "h12_ccm", "h12_avg", "h12_edge", "h6_edge", "gssam"];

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
    leg = dcm_leg(p);
    sgn = 2*leg.src_lv - 1;                    % physical IL -> toward the load side
    sw = dcm_reference(c);
    V_sw = sw.("V_" + string(load_side(leg)));
    [tc, Ysw] = dcm_period_means(sw.t, [sw.IL, V_sw], p.T, p.t_end);
    x0 = [sgn*sw.IL(1, :).'; V_sw(1)];

    R = struct();
    R.exact = dcm_exact(p, x0=x0, LogWindows=den_win);
    R.exact.t_dc = R.exact.t_avg;  R.exact.IL_dc = R.exact.IL_avg;  R.exact.V_dc = R.exact.V_avg;
    R.avg_ccm = dcm_harmonic(p, 0, "ccm");
    R.avg_dcm = dcm_harmonic(p, 0, "average", Substeps=3);
    R.h12_ccm = dcm_harmonic(p, N, "ccm", LogWindows=den_win);
    R.h12_avg = dcm_harmonic(p, N, "average", LogWindows=den_win, Substeps=3);
    R.h12_edge = dcm_harmonic(p, N, "edge", LogWindows=den_win);
    R.h6_edge = dcm_harmonic(p, 6, "edge", LogWindows=den_win);
    g = simulate_converter(p, LogWindows=den_win);
    R.gssam = struct('t_dc', g.t_dc, 'IL_dc', g.IL_avg, 'V_dc', g.("V_" + load_side(leg) + "_avg"), ...
                     'exec_time', g.exec_time, 'n_expm', NaN, 'n_states', g.n_states);
    R.gssam.win = struct('t', g.win.t, 'IL', g.win.IL, 'V', g.win.("V_" + load_side(leg)));
    % the GSSAM's convention (toward the load, as Simscape's res.IL) for the models of this folder
    for m = models(1:end - 1)
        R.(m).IL_dc = sgn*R.(m).IL_dc;
        if isfield(R.(m), 'win') && ~isempty(R.(m).win.t)
            R.(m).win.IL = sgn*R.(m).win.IL;
        end
    end

    for m = models
        r = R.(m);
        Ym = [interp1(r.t_dc, r.IL_dc, tc, 'linear', NaN), interp1(r.t_dc, r.V_dc, tc, 'linear', NaN)];
        if m == "exact"
            Ym = [r.IL_dc(1:numel(tc), :), r.V_dc(1:numel(tc))];
        end
        E = Ym - Ysw;
        row = {c.name, m};
        for w = 1:3
            k = tc > avg_win(w, 1) & tc < avg_win(w, 2);
            e = E(k, :);
            row = [row, {rms_all(e(:, 1:3)), rms_all(e(:, 4))}]; %#ok<AGROW>
        end
        for w = 1:3
            if isfield(r, 'win') && ~isempty(r.win.t)
                k = r.win.t >= den_win(w, 1) & r.win.t <= den_win(w, 2);
                yref = interp1(sw.t, [sw.IL, V_sw], r.win.t(k));
                e = [r.win.IL(k, :), r.win.V(k)] - yref;
                row = [row, {rms_all(e(:, 1:3)), rms_all(e(:, 4))}]; %#ok<AGROW>
            else
                row = [row, {NaN, NaN}]; %#ok<AGROW>
            end
        end
        n_states = NaN;
        if isfield(r, 'n_states'), n_states = r.n_states; end
        rows(end + 1, :) = [row, {r.exec_time, r.n_expm, n_states}]; %#ok<SAGROW>
    end
    store.(c.name) = struct('label', c.label, 'tc', tc, 'Ysw', Ysw, 'sw_t', sw.t, 'sw_IL', sw.IL, ...
                            'sw_V', V_sw, 'R', R, 'idle_exact', R.exact.idle, 'side', load_side(leg));
    dcm_plot_case(store.(c.name), c, out, docs, here);
end

names = ["case", "model"];
for w = win_names, names = [names, "avg_IL_" + w, "avg_V_" + w]; end %#ok<AGROW>
for w = win_names, names = [names, "inst_IL_" + w, "inst_V_" + w]; end %#ok<AGROW>
names = [names, "exec_time", "n_expm", "n_states"];
metrics = cell2table(rows, 'VariableNames', cellstr(names));
writetable(metrics, fullfile(out, "metrics.csv"));
save(fullfile(out, "study.mat"), 'metrics', 'store', '-v7.3');
disp(metrics(:, ["case", "model", "avg_IL_step", "avg_V_step", "inst_IL_step", "avg_IL_end", "inst_IL_end", "exec_time"]))
fprintf("Results: %s\n", out);

function s = load_side(leg)
    if leg.src_lv, s = "HV"; else, s = "LV"; end
end

function v = rms_all(e)
    v = sqrt(mean(e(:).^2, 'omitnan'));
end
