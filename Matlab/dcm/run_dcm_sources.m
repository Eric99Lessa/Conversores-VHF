function T = run_dcm_sources(options)
%RUN_DCM_SOURCES The DCM plants against Simscape with the AC sources, the ZIP load and a duty staircase.
%   T = RUN_DCM_SOURCES() runs every case of source_cases on the plants "PWL" and "GSSAM_DCM"
%   (order 12, "edge") and on "Simscape" (simulate_converter, open loop; Simscape runs are saved
%   and reused by simulate_converter, run_cache) with the staircase of common/test_profiles.sldd
%   (duty_profiles "dictionary": 0.3 -> 0.7 -> 0.3 in changes of 0.1, a 20 ms ramp each, 50 ms
%   holds; the first level 150 ms, so the AC sources settle from their no-load voltage), and
%   compares them:
%     - period means [kT, (k+1)T) of the phase currents (pooled), the load-side and the
%       source-side bus voltages, RMS over each hold (its last 40 ms) and over the whole run after
%       the first level (from 0.1 s). PWL: from its samples every T_sensor, Simscape interpolated
%       at those instants (as run_dcm_study); GSSAM_DCM: its period means against Simscape's;
%     - the waveform (RMS of the phase-current difference) over the last 5 ms of each hold.
%   Writes results/dcm_sources_<stamp>/ (<case>_<plant>.mat, metrics.csv, dcm_src_<case>.png) and,
%   with Docs=true, the figures to docs/img/. Folder= an earlier folder continues it (runs already
%   saved there are skipped; one call per case keeps each MATLAB call short: Cases= names).
%   Plants= a subset of the plants; Replot=true redraws the figures of the saved runs only.
%   An AC source: both DCM plants get the GSSAM's source-side circuit, V_src averaged over each
%   step h = T/3 and held over the next (simulate_converter). ZIP: the load-side circuit's
%   current, the same way.
    arguments
        options.Cases (1,:) string = string.empty
        options.Plants (1,:) string = ["PWL", "GSSAM_DCM"]
        options.Folder (1,1) string = ""
        options.Docs (1,1) logical = true
        options.Replot (1,1) logical = false
    end
    here = fileparts(mfilename('fullpath'));
    cases = source_cases();
    if isempty(options.Cases), options.Cases = [cases.name]; end
    out = options.Folder;
    if out == ""
        out = fullfile(here, "results", "dcm_sources_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    end
    if ~isfolder(out), mkdir(out); end
    run_opts = struct('PWL', {{"Plant", "PWL"}}, ...
                      'GSSAM_DCM', {{"Plant", "GSSAM_DCM", "Order", 12, "DCMPredictor", "edge"}});

    for c = cases(ismember([cases.name], options.Cases))
        todo = options.Plants(~arrayfun(@(m) isfile(run_file(out, c, m)), options.Plants));
        if ~isempty(todo) && ~options.Replot
            fprintf("== %s\n", c.name);
            sw = simulate_converter(c.p, Plant="Simscape");
            for m = todo
                o = run_opts.(m);
                r = simulate_converter(c.p, o{:}, LogWindows=wave_windows(c.p), MaxRunTime=3600);
                bdclose('all');
                R = compare(c, sw, r, m);
                save(run_file(out, c, m), 'R');
            end
        end
        Rs = saved(out, c, options.Plants);
        if ~isempty(Rs), plot_case(Rs, c, out, options.Docs, here); end
    end

    rows = {};
    for c = cases
        for R = saved(out, c, ["PWL", "GSSAM_DCM"])
            R = R{1}; %#ok<FXSET>
            rows(end + 1, :) = {c.name, R.plant, R.IL_all, R.Vload_all, R.Vsrc_all, max(R.IL_hold), ...
                                max(R.Vload_hold), max(R.wave_IL), R.IL_scale, R.exec, R.exec_sw}; %#ok<AGROW>
        end
    end
    T = cell2table(rows, 'VariableNames', {'case', 'model', 'IL_mean_rms', 'Vload_mean_rms', 'Vsrc_mean_rms', ...
        'IL_hold_max', 'Vload_hold_max', 'IL_wave_max', 'IL_peak', 'exec', 'exec_simscape'});
    writetable(T, fullfile(out, "metrics.csv"));
    disp(T);
    fprintf("Results: %s\n", out);
end

function cases = source_cases()
%SOURCE_CASES Converter, source and load of each case: 43.9 V source (the generator's no-load
%   voltage at ~3464 rpm, as compare_filters), 5 Ohm resistor (the bench's largest; the ZIP load's
%   power at its start voltage). No AC source on HV: the Simscape reference of the buck with the
%   generator on HV stops at 4.9 us (1000 consecutive zero crossings of High U; also with the start
%   10 / 20 mV higher, 2026-12-11; findings.md).
    defs = {
        "boost_dc",     "Boost",         "LV", "DC",        "Resistor", "Boost, DC source"
        "boost_gen",    "Boost",         "LV", "Generator", "Resistor", "Boost, generator"
        "boost_variac", "Boost",         "LV", "Variac",    "Resistor", "Boost, variac"
        "buck_dc",      "Buck",          "HV", "DC",        "Resistor", "Buck, DC source"
        "bidir_lv_gen", "Bidirectional", "LV", "Generator", "Resistor", "Bidirectional (source LV), generator"
        "boost_zip",    "Boost",         "LV", "DC",        "ZIP",      "Boost, DC source, ZIP load"
    };
    cases = struct('name', {}, 'label', {}, 'p', {});
    for k = 1:size(defs, 1)
        [name, conv, side, src, load, label] = defs{k, :};
        if side == "LV"
            p = converter_params(conv, LV=src, HV=load, V_src=43.9);
        else
            p = converter_params(conv, LV=load, HV=src, V_src=43.9);
        end
        p.R_load = 5;
        p.duty_profile = duty_profiles(p, "dictionary");
        p.d0 = p.duty_profile.d(1);                    % start in the steady state of the first duty
        tc = p.duty_profile.t_changes;                 % one level more after the last change
        p.t_end = round((2*tc(end) - tc(end - 1) - p.T/2)/p.T)*p.T;
        cases(k) = struct('name', name, 'label', label, 'p', p);
    end
end

function f = run_file(out, c, plant)
    f = fullfile(out, c.name + "_" + lower(plant) + ".mat");
end

function Rs = saved(out, c, plants)
    Rs = {};
    for m = plants
        if isfile(run_file(out, c, m))
            S = load(run_file(out, c, m), 'R');
            Rs{end + 1} = S.R; %#ok<AGROW>
        end
    end
end

function holds = hold_windows(p)
%HOLD_WINDOWS The last 40 ms before each duty change, and before the end.
    tch = [p.duty_profile.t_changes(:); p.t_end + p.T/2];
    holds = [tch - 0.04, tch];
end

function w = wave_windows(p)
%WAVE_WINDOWS The last 5 ms of each hold (GSSAM plants: res.win there).
    h = hold_windows(p);
    w = [h(:, 2) - 0.005, min(h(:, 2), p.t_end)];
end

function R = compare(c, sw, r, plant)
    p = c.p;
    [src_side, load_side] = bus_sides(p);
    n = p.n_phases;
    cols = ["V_" + load_side, "V_" + src_side];
    if plant == "PWL"
        % PWL samples every T_sensor: Simscape at the same instants, both period means by the same
        % quadrature (the error is the model's)
        t = r.t;
        Y = [r.IL, r.(cols(1)), r.(cols(2))];
        Y_sw = interp1(sw.t, [sw.IL, sw.(cols(1)), sw.(cols(2))], t);
        [tc, M] = dcm_period_means(t, Y, p.T, p.t_end);
        [~, M_sw] = dcm_period_means(t, Y_sw, p.T, p.t_end);
    else
        % GSSAM plant: its period means (res.t_dc) against Simscape's; waveform in res.win
        [tc, M_sw] = dcm_period_means(sw.t, [sw.IL, sw.(cols(1)), sw.(cols(2))], p.T, p.t_end);
        M = interp1(r.t_dc, [r.IL_avg, r.(cols(1) + "_avg"), r.(cols(2) + "_avg")], tc, 'linear', NaN);
        t = r.win.t;
        Y = [r.win.IL, r.win.(cols(1)), r.win.(cols(2))];
        Y_sw = interp1(sw.t, [sw.IL, sw.(cols(1)), sw.(cols(2))], t);
    end
    E = M - M_sw;
    holds = hold_windows(p);
    R.IL_hold = zeros(size(holds, 1), 1);  R.Vload_hold = R.IL_hold;  R.wave_IL = R.IL_hold;
    for w = 1:size(holds, 1)
        k = tc > holds(w, 1) & tc < holds(w, 2);
        R.IL_hold(w) = rms_all(E(k, 1:n));
        R.Vload_hold(w) = rms_all(E(k, n + 1));
        kw = t > holds(w, 2) - 0.005 & t < holds(w, 2);
        R.wave_IL(w) = rms_all(Y(kw, 1:n) - Y_sw(kw, 1:n));
    end
    k = tc > 0.1;
    R.IL_all = rms_all(E(k, 1:n));
    R.Vload_all = rms_all(E(k, n + 1));
    R.Vsrc_all = rms_all(E(k, n + 2));
    R.IL_scale = max(abs(M_sw(:, 1:n)), [], 'all');
    R.tc = tc;  R.M = M;  R.M_sw = M_sw;  R.holds = holds;
    R.t = t;  R.Y = single(Y);  R.Y_sw = single(Y_sw);
    R.load_side = load_side;  R.src_side = src_side;
    R.plant = plant;  R.exec = r.exec_time;  R.exec_sw = sw.exec_time;
end

function plot_case(Rs, c, out, docs, here)
%PLOT_CASE Period means of phase 1's current and of both buses, Simscape (black) and each DCM
%   plant; the waveform of phase 1 over the last 1 ms of the highest-duty hold.
    f = figure('Visible', 'off', 'Position', [0 0 1100 800]);
    tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact');
    n = c.p.n_phases;
    cols = [1, n + 1, n + 2];
    R1 = Rs{1};
    ylab = ["I_{L1} mean (A)", "V_{" + R1.load_side + "} mean (V)", "V_{" + R1.src_side + "} mean (V)"];
    for j = 1:3
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        plot(ax, R1.tc, R1.M_sw(:, cols(j)), 'k', 'LineWidth', 2.2, 'DisplayName', "Simscape");
        for i = 1:numel(Rs)
            plot(ax, Rs{i}.tc, Rs{i}.M(:, cols(j)), 'LineWidth', 1.1, 'DisplayName', Rs{i}.plant);
        end
        ylabel(ax, ylab(j));
        if j == 1, legend(ax, 'Location', 'northwest', 'Interpreter', 'none'); end
        if j == 3 && range(R1.M_sw(:, cols(j))) < 1e-3     % ideal DC source: constant
            ylim(ax, mean(R1.M_sw(:, cols(j))) + [-1 1]);
        end
    end
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    prof = c.p.duty_profile;                           % the hold at the highest duty (0.7)
    d_hold = interp1(prof.t, prof.d(:, 1), R1.holds(:, 2) - 1e-3, 'previous', 'extrap');
    [~, w] = max(d_hold);
    t1 = R1.holds(w, 2);
    k = R1.t > t1 - 1e-3 & R1.t < t1;
    plot(ax, R1.t(k)*1e3, R1.Y_sw(k, 1), 'k', 'LineWidth', 2.2);
    for i = 1:numel(Rs)
        k = Rs{i}.t > t1 - 1e-3 & Rs{i}.t < t1;
        plot(ax, Rs{i}.t(k)*1e3, Rs{i}.Y(k, 1), 'LineWidth', 1.1);
    end
    xlabel(ax, 't (ms)'); ylabel(ax, "i_{L1} (A)");
    xlabel(tl, 't (s), last panel in ms'); title(tl, c.label + ", duty 0.3 → 0.7 → 0.3, 5 \Omega");
    name = "dcm_src_" + c.name + ".png";
    exportgraphics(f, fullfile(out, name), 'Resolution', 110);
    if docs, copyfile(fullfile(out, name), fullfile(here, "docs", "img", name)); end
    close(f);
end

function r = rms_all(e)
    e = e(~isnan(e));
    r = sqrt(mean(e.^2));
end
