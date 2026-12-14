%% Benchmark of the plants of interleaved_3ph_converter: run time and accuracy
% Runs the GSSAM study case (as run_gssam_study: Bidirectional, source on HV, 80 uH inductor, the load
% current measured in the switching run fed to the GSSAM, duty step at 20 ms, 0.1 s) on every
% Plant variant of simulink/interleaved_3ph_converter.slx:
%   Simscape       switching model, Simscape Electrical (the reference)
%   SPS            the same switching model with Specialized Power Systems blocks
%   GSSAM ode45    harmonic model, continuous (orders below)
%   GSSAM expint   harmonic model, exact discrete step T/p.expint_spp (orders below)
%   GSSAM_DCM      harmonic model with conduction intervals (DCM, dead time), order 12, "edge"
%   PWL            exact event-driven switched model (DCM, dead time; dcm/)
% Not the CasADi plant of simulate_converter: it is the averaged model (no switching ripple), and
% this benchmark compares the plants' ripple.
% Simscape and SPS: the saved runs of simulate_converter when they exist (run_cache; their times are
% those of the saved run), else simulated here; the other plants are simulated here, one after the
% other in this MATLAB session. The DCM plants get the measured load current too (LoadCurrent).
% Accuracy against Simscape: compare_gssam (DC and ripple errors in the initial, step and final
% windows); the SPS run gets the same treatment, with its period averages as the DC.
% Times: compile (initialization), execution (solver) and total wall time of sim() [s].
% Results: gssam/results/benchmarks/<run_name(p)>/<date_time>/ (benchmark.csv, benchmark.mat, figures).

clear; clc; close all;

orders = [3 12];                    % GSSAM orders to time
p = converter_params("Bidirectional", LV="Resistor", HV="DC", Inductor="inductor_80uH");
p.duty_profile = duty_profiles(p, "step");
p.gssam_load = "current";

out_dir = fullfile(fileparts(mfilename('fullpath')), "results", "benchmarks", run_name(p), ...
                   string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
t_all = tic;

%% Switching plants
fprintf("[1/3] Switching plants\n");
sw = simulate_converter(p, Plant="Simscape");       % reference
bdclose('all');
sps = simulate_converter(p, Plant="SPS");
bdclose('all');

%% GSSAM plants (measured load current of the Simscape run as input)
fprintf("[2/3] GSSAM plants\n");
lc = struct('t', sw.t, 'I', sw.I_load);
runs = {};
labels = strings(0);
for method = ["ode45", "expint"]
    plant = "GSSAM";                % ode45
    if method == "expint"
        plant = "GSSAM_expint";
    end
    for k = orders
        g = simulate_converter(p, Plant=plant, Order=k, LoadCurrent=lc);
        bdclose('all');
        runs{end+1} = g; %#ok<SAGROW>
        labels(end+1) = sprintf("GSSAM %s, order %d", method, k); %#ok<SAGROW>
    end
end
g = simulate_converter(p, Plant="GSSAM_DCM", Order=12, DCMPredictor="edge", LoadCurrent=lc);
bdclose('all');
runs{end+1} = g;
labels(end+1) = "GSSAM_DCM, order 12, edge";
pwl = simulate_converter(p, Plant="PWL", LoadCurrent=lc);
bdclose('all');

%% Accuracy and table
fprintf("[3/3] Comparing with Simscape\n");
[~, V_side] = bus_sides(p);
V = "V_" + V_side;
t_dc = (p.T/2:p.T:p.t_end - p.T/2).';
avg = period_average(sps.t, [sps.IL(:, 1), sps.(V)], p.T, t_dc + p.T/2);
sps_g = struct('order', NaN, 'n_states', NaN, 'sim_time', sps.sim_time, 'init_time', sps.init_time, ...
    'exec_time', sps.exec_time, 't_dc', t_dc, 'IL_avg', avg(:, 1), char(V + "_avg"), avg(:, 2), ...
    'win', struct('t', sps.t, 'IL', sps.IL, char(V), sps.(V)));
avg = period_average(pwl.t, [pwl.IL(:, 1), pwl.(V)], p.T, t_dc + p.T/2);
pwl_g = struct('order', NaN, 'n_states', NaN, 'sim_time', pwl.sim_time, 'init_time', pwl.init_time, ...
    'exec_time', pwl.exec_time, 't_dc', t_dc, 'IL_avg', avg(:, 1), char(V + "_avg"), avg(:, 2), ...
    'win', struct('t', pwl.t, 'IL', pwl.IL, char(V), pwl.(V)));
m = compare_gssam([{sps_g}, {pwl_g}, runs], sw, p);
plant = ["SPS"; "PWL"; labels(:)];
T = [table(plant), m(:, ["n_states", "init_time", "exec_time", "sim_time", "dc_err_IL", "dc_err_V", ...
    "ripple_init_err_IL", "ripple_init_err_V", "ripple_final_err_IL", "ripple_final_err_V"])];
ref = table("Simscape (reference)", NaN, sw.init_time, sw.exec_time, sw.sim_time, 0, 0, 0, 0, 0, 0, ...
    'VariableNames', T.Properties.VariableNames);
T = [ref; T];
T.Properties.VariableUnits = [{'', '', 's', 's', 's', 'A', 'V'}, repmat({'% ripple'}, 1, 4)];
disp(T);
fprintf("Simulated %.3f s of the converter (SPS from t = %.3f s); total %.1f min\n", p.t_end, sps.t(1), toc(t_all)/60);
writetable(T, fullfile(out_dir, "benchmark.csv"));
save(fullfile(out_dir, "benchmark.mat"), 'T', 'p', 'orders', '-v7.3');

%% Figures
f = figure('Position', [100 100 1100 450]);
tiledlayout(1, 2);
nexttile
barh(categorical(T.plant, T.plant), [T.init_time, T.exec_time], 'stacked');
legend("compile", "execution", 'Location', 'southeast'); xlabel("Time [s]"); grid on;
title(sprintf("Run time, %.2f s simulated", p.t_end));
nexttile
names = T.plant(2:end);
bar(categorical(names, names), [T.ripple_final_err_IL(2:end), T.ripple_final_err_V(2:end)]);
legend("I_{L,U}", "V_{" + V_side + "}", 'Location', 'northeast'); ylabel("RMS ripple error, final window [% of p-p]"); grid on;
title("Accuracy against Simscape");
saveas(f, fullfile(out_dir, "benchmark.png"));
fprintf("Results saved to %s\n", out_dir);
