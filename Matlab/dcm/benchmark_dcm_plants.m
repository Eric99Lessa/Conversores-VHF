%% Benchmark of the CCM and DCM plants: execution time on the DCM cases
% The method of gssam/benchmark_plants and run_gssam_study's timing runs: every plant through
% simulate_converter with TimingRuns (the run repeated, execution only, compile excluded; a sample
% over 1.25x the median of the others run again), on the seven dcm_cases (DC source, resistor,
% 0.1 s, duty step at 20 ms), all at order 12 (user, 2026-12-11; the order choice is separate):
%   CCM plant    GSSAM_expint order 12 (the project's default)
%   DCM plants   GSSAM_DCM order 12 "edge", PWL (exact switched)
%   Simscape     the cached reference run of run_dcm_study (one run, its own exec_time)
% Accuracy: the errors of the same runs (deterministic) from the DCM study's metrics.csv (study
% below). Check the CPU first (memory: 400 MHz lock on the charger); the clock is logged per case.
% Results: dcm/results/benchmark_<stamp>/ (timing.csv written after every case, benchmark.csv
% with the accuracy, summary.csv, benchmark.png).

n_timing = 3;                         % timing runs per plant and case
study = "";                           % run_dcm_study results with the accuracy of the same runs ("": the latest)
cases = dcm_cases();
plants = struct( ...                  % name, simulate_converter options, study model name
    'name',  {"GSSAM_expint 12", "GSSAM_DCM 12 edge", "PWL"}, ...
    'opts',  {{"Plant", "GSSAM_expint", "Order", 12}, {"Plant", "GSSAM_DCM", "Order", 12, "DCMPredictor", "edge"}, {"Plant", "PWL"}}, ...
    'model', {"gssam", "h12_edge", "exact"});

here = fileparts(mfilename('fullpath'));
out = fullfile(here, "results", "benchmark_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out);
fprintf("CPU: AC online %s, cores at %s MHz\n", strtrim(fileread("/sys/class/power_supply/AC/online")), ...
        strjoin(string(round(cpu_mhz())), " "));

rows = {};
for ci = 1:numel(cases)
    c = cases(ci);
    fprintf("== %s\n", c.name);
    sw = load_reference(c);
    rows(end + 1, :) = {c.name, "Simscape", sw.init_time, sw.exec_time, 0, 1}; %#ok<SAGROW>
    for k = 1:numel(plants)
        n = n_timing;
        o = plants(k).opts;
        r = simulate_converter(c.p, o{:}, TimingRuns=n, MaxRunTime=1800);
        sd = 0;
        if isfield(r, 'exec_time_std'), sd = r.exec_time_std; end
        rows(end + 1, :) = {c.name, plants(k).name, r.init_time, r.exec_time, sd, n + 1}; %#ok<SAGROW>
        bdclose('all');
    end
    T = cell2table(rows, 'VariableNames', ["case", "plant", "init_time", "exec_time", "exec_time_std", "runs"]);
    writetable(T, fullfile(out, "timing.csv"));
    fprintf("  cores at %s MHz\n", strjoin(string(round(cpu_mhz())), " "));
end

% accuracy of the same runs (DCM study): averaged IL error after the step, waveform after the step
if study == ""
    d = dir(fullfile(here, "results", "2*", "metrics.csv"));
    [~, i] = max([d.datenum]);
    [~, study] = fileparts(d(i).folder);
end
fprintf("Accuracy from results/%s\n", study);
M = readtable(fullfile(here, "results", study, "metrics.csv"), TextType="string", VariableNamingRule="preserve");
T.avg_IL_step = NaN(height(T), 1);
T.inst_IL_step = NaN(height(T), 1);
for i = 1:height(T)
    j = find([plants.name] == T.plant(i));
    if isempty(j) || plants(j).model == "", continue, end
    m = M(M.("case") == T.("case")(i) & M.model == plants(j).model, :);
    T.avg_IL_step(i) = m.avg_IL_step;
    T.inst_IL_step(i) = m.inst_IL_step;
end
writetable(T, fullfile(out, "benchmark.csv"));

% summary: execution time per plant (range over the cases) and relative to GSSAM_expint
names = ["Simscape", [plants.name]];
S = table(names(:), 'VariableNames', "plant");
for i = 1:numel(names)
    for conv = ["buck_boost", "bidir"]
        k = T.plant == names(i) & startsWith(T.("case"), "bidir") == (conv == "bidir");
        ref = T.exec_time(T.plant == "GSSAM_expint 12" & startsWith(T.("case"), "bidir") == (conv == "bidir"));
        S.("exec_" + conv)(i) = string(sprintf("%.3g-%.3g", min(T.exec_time(k)), max(T.exec_time(k))));
        S.("x_expint_" + conv)(i) = string(sprintf("%.3g-%.3g", min(T.exec_time(k)./ref), max(T.exec_time(k)./ref)));
    end
end
disp(S)
writetable(S, fullfile(out, "summary.csv"));

f = figure('Visible', 'off', 'Position', [0 0 1100 450]);
ax = axes(f);
G = groupsummary(T, "plant", "median", "exec_time");
[~, o] = ismember(names, G.plant);
barh(ax, categorical(names, names), G.median_exec_time(o));
set(ax, 'XScale', 'log', 'TickLabelInterpreter', 'none'); grid(ax, 'on');
xlim(ax, [0.1, 10^ceil(log10(max(G.median_exec_time)))]);
xlabel(ax, "execution for 0.1 s, median over the 7 cases [s] (compile excluded)");
title(ax, "CCM and DCM plants on the DCM cases");
exportgraphics(f, fullfile(out, "benchmark.png"), 'Resolution', 110);
close(f);
fprintf("Results: %s\n", out);

function sw = load_reference(c)
%LOAD_REFERENCE The cached Simscape run of a case (run_dcm_study's reference/).
    folder = fullfile(fileparts(mfilename('fullpath')), "reference");
    ignore = ["log_decimation", "log_decimation_dc", "max_run_time", "rel_tol", "abs_tol", "max_step", ...
              "expint_spp", "expint_dense_pts", "R_closed", "R_open", "t_dead_shift", ...
              "adc_noise_counts", "var_IL", "var_LV", "var_HV"];
    sw = saved_runs("load", folder, c.name, c.p, Ignore=ignore);
    if isempty(sw)
        error("benchmark_dcm_plants:reference", "No cached Simscape run of %s: run run_dcm_study first.", c.name);
    end
end

function f = cpu_mhz()
    d = dir("/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq");
    f = zeros(1, numel(d));
    for k = 1:numel(d)
        f(k) = str2double(fileread(fullfile(d(k).folder, d(k).name)))/1e3;
    end
end
