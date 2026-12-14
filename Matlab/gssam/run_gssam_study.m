%% GSSAM study: how many harmonics does the averaged model need?
% Simulates the GSSAM of the interleaved converter for the chosen approximation
% orders, simulates the same converter with Simscape switching
% components and compares them. Both run on simulink/interleaved_3ph_converter.slx
% (same Controller, Sensors and Logging), with its Plant variant chosen by the
% workspace string plant. The duty is updated at p.f_ctrl in every run.
%
% GSSAM plant (A(d), B(d) from gssam_matrices), chosen by `method` below:
%   "expint": plant GSSAM_expint, exact discrete step (exponential integrator), or
%   "ode45":  plant GSSAM, continuous, integrated by ode45.
% Switching model: simulate_converter loads it from Matlab/reference_runs/ when a run with the same
% parameters was saved (run_cache, through switching_reference), simulated otherwise.
%
% Edit converter_params.m to change the converter or the test.
% Results (data and figures) are saved to gssam/results/studies/<config>/<date_time>/
% (config = run_name(p): converter and side circuits, then _iload, inductor, _R<R_load>, method
% if not expint).

clear; clc; close all;

converter = "Bidirectional";   % "Boost" | "Buck" | "Bidirectional" (complementary gates: current
                        % in both directions, IGBT + diode legs)
lv_circuit = "Resistor"; % circuit on each side: one source ("DC"), one load ("Resistor");
hv_circuit = "DC";      % the source side sets the power flow (here HV -> LV)
load_model = "current"; % GSSAM load: "resistor" (p.R_load inside A(d)) or "current" (R_load
                        % removed; the load current measured in the switching model is an
                        % input of the GSSAM). The switching model always has the resistor.
inductor_dict = "inductor_80uH"; % component data dictionary (components/): "inductor_80uH"
                        % (80 uH, 0.1 Ohm: the test inductor)
p = converter_params(converter, LV=lv_circuit, HV=hv_circuit, Inductor=inductor_dict);
p.duty_profile = duty_profiles(p, "step");   % the test: duty step at 20 ms
if load_model == "current"
    p.gssam_load = "current";   % only then, so saved resistor runs still match
end
orders = [0 1 3 6 9 12];  % approximation orders to compare
method = "expint";      % "expint": exact discrete step T/p.expint_spp (plant GSSAM_expint)
                        % "ode45":  continuous model integrated by ode45 (plant GSSAM)
rerun_switching = false;% true: simulate the switching model again even if a run with the same
                        % parameters is saved (Refresh; e.g. after changing the Simulink model)
reuse_runs = true;      % true: load an order already simulated with the same parameters from
                        % results/runs/ instead of simulating it again (set false after
                        % changing the Simulink model)
timing_runs = 0;        % extra runs of each order only to time its execution (simulate_converter
                        % TimingRuns; exec_time = their mean). 0: each order runs once; the order
                        % choice uses the operation count (gssam_ops), not the time
save_raw = true;        % save the simulated signals too, so replot_gssam_study can redo the
                        % figures without simulating
order_gain_min = 0.05;  % [%-points of ripple error per Gflop] choice of the order: the
                        % highest order whose step still gains this much (gssam_ops,
                        % gssam_order_gain; figure order_choice)

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
if ~isfolder(results_dir)
    mkdir(results_dir);
end

t_study = tic;
n_steps = 3;

%% 1. Simulate
n_runs = 1 + numel(orders);
fprintf("[1/%d] Simulating (%d runs)\n", n_steps, n_runs);
fprintf(" run 1/%d:", n_runs);
sw = switching_reference(p, Force=rerun_switching);
if load_model == "current" && ~isfield(sw, 'I_load')
    fprintf("  saved switching run has no I_load: simulating again\n");
    sw = switching_reference(p, Force=true);
end
load_current = struct();             % resistor load (simulate_converter default)
if load_model == "current"
    load_current = struct('t', sw.t, 'I', sw.I_load);
end

% Each finished run is saved to results/runs/ at once, so a crash only loses the
% run in progress, and a new study reuses the saved ones (reuse_runs).
% A run longer than p.max_run_time is stopped and left out of the comparison.
runs_dir = fullfile(results_dir, "runs");
not_in_result = ["max_run_time", "sw_rel_tol", "sw_abs_tol", "t_dead", ...  % parameters that don't change a finished GSSAM run
                 "adc_noise_counts", "var_IL", "var_LV", "var_HV"];         % (sw_*: switching-model solver only; ADC noise:
                                                                            % the controller's view only, open loop)
if method == "ode45"
    not_in_result = [not_in_result, "expint_spp", "expint_dense_pts"];
end
% With the measured load current as input, a GSSAM run depends on the switching run it was
% fed from, not only on p: it is saved and looked up with the name of that switching run too,
% so a new switching run (e.g. after changing the Simulink model) never reuses GSSAM runs
% driven by another one's load current.
p_runs = p;
if load_model == "current"
    p_runs.switching_reference = sw.reference;
end
plant = "GSSAM";            % ode45
if method == "expint"
    plant = "GSSAM_expint";
end
gssam = cell(numel(orders), 1);
for k = 1:numel(orders)
    fprintf(" run %d/%d:", k + 1, n_runs);
    prefix = run_name(p) + "_gssam_order" + orders(k);
    if method ~= "ode45"
        prefix = run_name(p) + "_gssam_" + method + "_order" + orders(k);
    end
    if reuse_runs
        [gssam{k}, file] = saved_runs("load", runs_dir, prefix, p_runs, Ignore=not_in_result);
        if ~isempty(gssam{k})
            [~, name] = fileparts(file);
            fprintf("  GSSAM order %d: loading saved run %s\n", orders(k), name);
            continue
        end
    end
    try
        gssam{k} = simulate_converter(p, Plant=plant, Order=orders(k), LoadCurrent=load_current, TimingRuns=timing_runs);
    catch err
        if err.identifier ~= "simulate_converter:timeout"
            rethrow(err);
        end
        fprintf("    SKIPPED: %s\n", err.message);
        continue
    end
    file = saved_runs("save", runs_dir, prefix, p_runs, gssam{k});
    fprintf("    saved to %s\n", file);
end
gssam = gssam(~cellfun(@isempty, gssam));
if isempty(gssam)
    fprintf("No GSSAM run finished: nothing to compare.\n");
    return
end

%% 2. Compare
fprintf("[2/%d] Comparing with the switching model\n", n_steps);
metrics = compare_gssam(gssam, sw, p);
metrics = gssam_ops(metrics, p);           % operation count of each run (order choice)
fprintf("\nSwitching ripple (p-p, final steady state): IL1 = %.3g A, V_%s = %.3g V\n", ...
        metrics.Properties.UserData.ripple_IL, metrics.Properties.UserData.V_side, metrics.Properties.UserData.ripple_V);
disp(metrics);
fprintf("Switching model: %.1f s\n", metrics.Properties.UserData.switching_time);
metrics.Properties.UserData.order_gain_min = order_gain_min;
[order_gain, best] = gssam_order_gain(metrics, GainMin=order_gain_min);
disp(order_gain);
fprintf("Suggested order (gain >= %g %%-points/Gflop): %d (V: %d, IL: %d)%s\n", order_gain_min, best.order, ...
        best.V, best.IL, repmat(" - highest order tested, gains continue", 1, ~best.converged));

%% 3. Save, then plot
fprintf("[3/%d] Saving data and plotting\n", n_steps);
config = run_name(p);           % study folder: results/studies/<config>/<date_time>/
if load_model == "current", config = config + "_iload"; end
config = config + "_" + extractAfter(inductor_dict, "inductor_") + "_R" + string(sprintf("%g", p.R_load));
if method ~= "expint", config = config + "_" + method; end
study_dir = fullfile(results_dir, "studies", config, string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(study_dir);
writetable(metrics, fullfile(study_dir, "metrics.csv"));
writetable(order_gain, fullfile(study_dir, "order_gain.csv"));
data_file = fullfile(study_dir, "study.mat");
if save_raw
    save(data_file, 'p', 'orders', 'method', 'metrics', 'gssam', 'sw', '-v7.3');
else
    save(data_file, 'p', 'orders', 'method', 'metrics');
end
fprintf("  data saved to %s\n", data_file);

bdclose('all');                % free the compiled models (Simscape) before plotting
if save_raw
    replot_gssam_study(study_dir, struct('gssam', {gssam}, 'sw', sw, 'p', p, 'metrics', metrics));
else
    figs = plot_gssam_comparison([], [], p, metrics);   % metric figures only
    names = ["error_vs_order", "time_total", "time_by_part", "order_choice", "order_cost"];
    for i = 1:numel(figs)
        save_figure_fullscreen(figs(i), fullfile(study_dir, names(i) + ".png"));
    end
    fprintf("  (waveform figures need save_raw = true)\n");
end
fprintf("Results saved to %s\nTotal time: %.1f min\n", study_dir, toc(t_study)/60);
