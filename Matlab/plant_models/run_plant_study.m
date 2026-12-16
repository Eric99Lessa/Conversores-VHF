function M = run_plant_study(options)
%RUN_PLANT_STUDY Every plant against Simscape on the model cases: accuracy, run time and figures.
%   M = RUN_PLANT_STUDY() runs every plant of plant_names() (simulate_converter's Plant= list: a plant
%   added there is studied too) on every case of model_cases(), open loop, and compares each run with
%   the Simscape run of the case (simulate_converter's saved run, run_cache) by compare_models, the
%   one metric of the plant studies. Returns the table of every case and run (also metrics.csv).
%   The order of the spectral plants is the other study, run_order_study.
%
%   Options
%     Cases=   model_cases names, or a group ("step" | "source"); default every case
%     Runs=    the runs of each case: a struct array with fields name, plant, opts (simulate_converter
%              options, a cell) and style (line style); default plant_runs(): every plant once.
%              Variants of a plant (e.g. GSSAM_DCM's predictors): more runs of the same plant, other
%              name and style; the colour is the plant's (plot_signals). Simscape: the reference.
%     Name=    prefix of the results folder (results/<Name>_<stamp>) and of the figures
%              (default "plants": the plants page; "dcm" the DCM page's predictors, ...)
%     Docs=    true: copy the figures to docs/img (the pages)
%     Timing=  extra runs to time each plant (simulate_converter TimingRuns; exec_time = their mean),
%              1 for the slow plants (GSSAM, SPS), none for the saved ones (Simscape, SPS: their own
%              times); CasADi (no Simulink model): the median of Timing + 1 runs. Default 0: the main
%              run's time (within 2 % of the mean of 3 extra runs in the 2026-12-15 study; user, 2026-12-16).
%              Check the CPU clock (400 MHz lock on the charger): printed per case.
%     Folder=, Replot=true   redraw the figures of an earlier run (results folder) without simulating
%
%   Figures (plot_signals; Simscape black, each plant its fixed colour):
%     <Name>_summary.png      execution time and the DC error of i_L1 per case, one series per run
%     <Name>_<case>_avg.png   period means of i_L1 and of both buses over the run
%     <Name>_<case>_wave.png  i_L1 and the load-side voltage after the duty change and at the end
%                             (compare_models' step and final windows); averaged plants left out
%     <Name>_<case>_idle.png  with a PWL run: the fraction of each period the phases sit at zero current
%   Data: results/<Name>_<stamp>/ (metrics.csv, summary.csv, <case>.mat: the plotted signals).

    arguments
        options.Cases (1,:) string = string.empty
        options.Runs struct = plant_runs()
        options.Name (1,1) string = "plants"
        options.Docs (1,1) logical = false
        options.Timing (1,1) double {mustBeNonnegative, mustBeInteger} = 0
        options.Folder (1,1) string = ""
        options.Replot (1,1) logical = false
    end
    here = fileparts(mfilename('fullpath'));
    cases = model_cases(options.Cases);
    out = options.Folder;
    if out == ""
        out = fullfile(here, "results", options.Name + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    end
    if ~isfolder(out), mkdir(out); end
    img = "";
    if options.Docs, img = fullfile(here, "docs", "img"); end
    runs = options.Runs;

    if options.Replot
        M = readtable(fullfile(out, "metrics.csv"), 'TextType', 'string', 'VariableNamingRule', 'preserve');
    else
        M = table();
        for c = cases
            fprintf("== %s (CPU: AC %s, cores at %s MHz)\n", c.name, strtrim(fileread("/sys/class/power_supply/AC/online")), ...
                    strjoin(string(round(cpu_mhz())), " "));
            sw = simulate_converter(c.p, Plant="Simscape");
            bdclose('all');
            S = struct('sw', signals(sw, c.p, "Simscape"), 'runs', struct('name', {}, 'plant', {}, 'style', {}, 's', {}));
            for r = runs
                try
                    res = run_plant(c.p, r, sw, options.Timing);
                    m = compare_models({res}, sw, c.p);
                    S.runs(end + 1) = struct('name', r.name, 'plant', r.plant, 'style', r.style, 's', signals(res, c.p, r.plant));
                    err = "";
                catch e
                    fprintf("  %s FAILED: %s\n", r.name, e.message);
                    m = compare_models({sw}, sw, c.p);
                    m{:, vartype('numeric')} = NaN;
                    err = string(e.message);
                end
                bdclose('all');
                row = [table(c.name, c.group, r.name, r.plant, string(strjoin(string(r.opts), " ")), mean(cpu_mhz()), ...
                             sw.exec_time, err, 'VariableNames', ["case", "group", "run", "plant", "options", "cpu_mhz", ...
                             "simscape_exec", "error"]), m];
                M = [M; row]; %#ok<AGROW>
                writetable(M, fullfile(out, "metrics.csv"));      % after every run: a crash loses one
            end
            save(fullfile(out, c.name + ".mat"), 'S', '-v7.3');
        end
    end

    % summary per run over the cases
    names = unique(M.run, 'stable');
    U = table(names, 'VariableNames', "run");
    for i = 1:numel(names)
        k = M.run == names(i);
        U.exec_median(i) = median(M.exec_time(k), 'omitnan');
        U.x_simscape_median(i) = median(M.simscape_exec(k)./M.exec_time(k), 'omitnan');
        U.dc_err_IL_median(i) = median(M.dc_err_IL(k), 'omitnan');
        U.dc_err_IL_max(i) = max(M.dc_err_IL(k));
        U.dc_step_err_IL_max(i) = max(M.dc_step_err_IL(k));
        U.ripple_final_err_IL_median(i) = median(M.ripple_final_err_IL(k), 'omitnan');
        U.ripple_final_err_V_median(i) = median(M.ripple_final_err_V(k), 'omitnan');
    end
    disp(U);
    writetable(U, fullfile(out, "summary.csv"));

    plot_summary(M, runs, out, img, options.Name);
    for c = cases
        f = fullfile(out, c.name + ".mat");
        if isfile(f)
            L = load(f, 'S');
            plot_case(L.S, c, out, img, options.Name);
        end
    end
    fprintf("Results: %s\n", out);
end

function runs = plant_runs()
%PLANT_RUNS Every plant of plant_names once (Simscape is the reference), with the options of the
%   project's use: the spectral plants at simulate_converter's default order (gssam_order: per plant and
%   converter since 2026-12-16; 36 on 2026-12-15, 12 before), GSSAM_DCM with the "edge" predictor.
    opts = struct('GSSAM_DCM', {{"DCMPredictor", "edge"}});
    runs = struct('name', {}, 'plant', {}, 'opts', {}, 'style', {});
    for plant = plant_names()
        if plant == "Simscape", continue; end
        o = {};
        if isfield(opts, plant), o = opts.(plant); end
        runs(end + 1) = struct('name', plant, 'plant', plant, 'opts', {o}, 'style', "-"); %#ok<AGROW>
    end
end

function res = run_plant(p, r, sw, n_timing)
%RUN_PLANT One run of a plant, with its timing runs; the saved Simscape run is the reference itself.
    switch r.plant
        case "Simscape"
            res = sw;
        case "CasADi"                                   % no TimingRuns: the median of separate runs
            res = simulate_converter(p, "Plant", r.plant, r.opts{:});
            t = arrayfun(@(~) getfield(simulate_converter(p, "Plant", r.plant, r.opts{:}), 'exec_time'), 1:n_timing);
            res.exec_time = median([res.exec_time, t]);
        otherwise
            timing = {};
            if ~ismember(r.plant, "SPS") && n_timing > 0
                timing = {"TimingRuns", max(1, n_timing*~ismember(r.plant, "GSSAM"))};
            end
            res = simulate_converter(p, "Plant", r.plant, r.opts{:}, timing{:}, "MaxRunTime", 3600);
    end
end

function s = signals(r, p, plant)
%SIGNALS What the figures need of a run: period means on one grid (one point per period, centred)
%   and the waveform in compare_models' step and final windows (dense: the GSSAM plants' res.win,
%   the samples of the others; none for an averaged plant, sampled slower than T/10).
    [src_side, load_side] = bus_sides(p);
    V = "V_" + load_side;  Vs = "V_" + src_side;
    T = p.T;
    s.t_dc = (T/2:T:p.t_end - T/2).';
    if isfield(r, 't_dc')                               % GSSAM plants: the DC states
        s.dc = interp1(r.t_dc, [r.IL_avg(:, 1), r.(V + "_avg"), r.(Vs + "_avg")], s.t_dc, 'linear', NaN);
        w = r.win;
    elseif median(diff(r.t)) > T/10                     % averaged: its samples are the means
        s.dc = interp1(r.t, [r.IL(:, 1), r.(V), r.(Vs)], s.t_dc, 'linear', NaN);
        w = [];
    else
        s.dc = period_average(r.t, [r.IL(:, 1), r.(V), r.(Vs)], T, s.t_dc + T/2);
        w = struct('t', r.t, 'IL', r.IL, char(V), r.(V));
    end
    gw = gssam_windows(p);
    s.wins = [gw.step; gw.final];
    s.wave = {};
    for j = 1:2
        if isempty(w)
            s.wave{j} = [];
            continue
        end
        k = w.t >= s.wins(j, 1) & w.t <= s.wins(j, 2);
        s.wave{j} = [w.t(k), w.IL(k, 1), w.(V)(k)];
    end
    s.idle = [];
    if plant == "PWL"          % PWL samples are exactly 0 while a phase idles
        n = floor(p.t_end/T + 1e-9);
        k = min(floor(r.t/T + 1e-9) + 1, n);
        s.idle = zeros(n, size(r.IL, 2));
        for j = 1:size(r.IL, 2)
            s.idle(:, j) = accumarray(k, r.IL(:, j) == 0, [n 1], @mean);
        end
    end
    s.load_side = load_side;  s.src_side = src_side;
end

function plot_case(S, c, out, img, prefix)
%PLOT_CASE The case's figures: period means, waveforms and (PWL) the idle fraction.
    sw = S.sw;
    Vl = "V_{" + sw.load_side + "}";  Vs = "V_{" + sw.src_side + "}";

    % period means
    rows = 3 - (range(sw.dc(:, 3)) < 1e-3);             % no source-side panel for an ideal DC source
    [f, tl] = new_figure(rows, 1, Title=c.label + " — period means");
    lab = ["i_{L1} (A)", Vl + " (V)", Vs + " (V)"];
    for j = 1:rows
        L = {1e3*sw.t_dc, sw.dc(:, j), "Simscape", "ref", "-"};
        for r = S.runs
            L(end + 1, :) = {1e3*r.s.t_dc, r.s.dc(:, j), r.name, r.plant, r.style}; %#ok<AGROW>
        end
        leg = "none";  if j == 1, leg = "east"; end
        xl = "";  if j == rows, xl = "t (ms)"; end
        plot_signals(nexttile(tl), L, YLabel=lab(j), XLabel=xl, Legend=leg);
    end
    save_figure(f, fullfile(out, prefix + "_" + c.name + "_avg.png"), Copy=img);

    % waveforms
    [f, tl] = new_figure(2, 2, Title=c.label + " — waveforms");
    ttl = ["after the duty change", "at the end"];
    for q = 1:2                                          % i_L1, load-side voltage
        for j = 1:2
            w = sw.wave{j};
            L = {1e3*w(:, 1), w(:, 1 + q), "Simscape", "ref", "-"};
            for r = S.runs
                if isempty(r.s.wave{j}), continue; end
                w = r.s.wave{j};
                L(end + 1, :) = {1e3*w(:, 1), w(:, 1 + q), r.name, r.plant, r.style}; %#ok<AGROW>
            end
            leg = "none";  if q == 1 && j == 1, leg = "north"; end
            xl = "";  if q == 2, xl = "t (ms)"; end
            plot_signals(nexttile(tl), L, Title=ttl(j), YLabel=lab(q), XLabel=xl, ...
                         XLim=1e3*sw.wins(j, :), Legend=leg, LegendColumns=min(size(L, 1), 5));
        end
    end
    save_figure(f, fullfile(out, prefix + "_" + c.name + "_wave.png"), Copy=img);

    % idle fraction (PWL)
    k = find(arrayfun(@(r) ~isempty(r.s.idle), S.runs), 1);
    if ~isempty(k)
        idle = S.runs(k).s.idle;
        [f, tl] = new_figure(1, 1, Title=c.label + " — zero-current time per period (PWL)", Size=[1100 330]);
        plot_signals(nexttile(tl), {1e3*S.sw.t_dc(1:size(idle, 1)), idle, "phase " + (1:size(idle, 2))}, ...
                     XLabel="t (ms)", YLabel="idle fraction of T", YLim=[0 1], Legend="eastoutside");
        save_figure(f, fullfile(out, prefix + "_" + c.name + "_idle.png"), Copy=img);
    end
end

function plot_summary(M, runs, out, img, prefix)
%PLOT_SUMMARY Execution time and the DC error of i_L1 per case, one series per run (plant colour).
    cs = unique(M.("case"), 'stable');
    x = categorical(cs, cs);
    [f, tl] = new_figure(1, 2, Title="Plants against Simscape", Size=[1300 480]);
    ax1 = nexttile(tl);  ax2 = nexttile(tl);
    L1 = {};  L2 = {};
    for r = runs
        k = M.run == r.name;
        if ~any(k), continue; end
        [~, i] = ismember(cs, M.("case")(k));
        e = M.exec_time(k);  d = M.dc_err_IL(k);
        e = e(i(i > 0));  d = d(i(i > 0));
        mk = marker(r.style) + r.style;                % variants of a plant: same colour, own marker
        L1(end + 1, :) = {x(i > 0), e, r.name, r.plant, mk}; %#ok<AGROW>
        L2(end + 1, :) = {x(i > 0), 1e3*d, r.name, r.plant, mk}; %#ok<AGROW>
    end
    plot_signals(ax1, L1, YScale="log", YLabel="execution (s), compile excluded", Title="Run time", Legend="none");
    plot_signals(ax2, L2, YScale="log", YLabel="period-mean i_{L1} error, RMS over the run (mA)", ...
                 Title="Accuracy against Simscape", Legend="eastoutside");
    set([ax1 ax2], 'TickLabelInterpreter', 'none');
    save_figure(f, fullfile(out, prefix + "_summary.png"), Copy=img);
end

function m = marker(style)
%MARKER The summary's marker of a line style ("-" o, "--" s, ":" d, "-." ^).
    m = containers.Map({'-', '--', ':', '-.'}, {'o', 's', 'd', '^'});
    m = string(m(char(style)));
end

function f = cpu_mhz()
    d = dir("/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq");
    f = zeros(1, numel(d));
    for k = 1:numel(d)
        f(k) = str2double(fileread(fullfile(d(k).folder, d(k).name)))/1e3;
    end
end
