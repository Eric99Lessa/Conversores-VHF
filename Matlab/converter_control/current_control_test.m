%% Current-control test: the firmware controller (control_task) in closed loop, any plant
% Every run goes through simulate_converter (Plant = plant, below): each converter in convs,
% at the operating point of current_test_point (source V_LV or V_HV, load resistor that gives
% the other voltage at IL_ref per phase), starts in the open-loop steady state of p.d0 (the
% controller holds that current: bumpless start) and the reference steps to IL_ref per phase at
% 20 ms (ctrl.IL_ref_profile, controller_settings). Controllers (setting test):
%   "Laws"             PI, feedback linearization (control_design: controlLawPICurrentExpr,
%                      controlLawFeedbackLinearizationExpr), feedback linearization with the
%                      discrete-time inversion over the hold (simulation only) and model-free
%                      (algebraic, alpha measured, window 2*mf_window), each with every observer
%                      in observers
%   "ModelFree"        the feedback linearization and the four model-free variants (F estimator
%                      algebraic / Savitzky-Golay x alpha measured / fixed at the design V_HV;
%                      window of 2*mf_window control periods, the FL's gains)
%   "ModelFreeWindow"  window sweep of both model-free estimators (alpha measured, windows
%                      2*mf_windows periods)
% Gains: current_control_gains (design below; "FrequencyResponse": crossover + phase margin on
% each law's own plant, see README.md). Metrics: tools/step_metrics (the plant's true current and
% what the controller used). Saves runs.mat (switching plants resampled to 20 points per PWM
% period), metrics.csv and the figures to results/<run names>_<stamp>/ (not tracked); with
% docs = true the figures of plot_control_results go to docs/img/<src>_* instead, the figures
% of docs/index.html (DC test: Boost, V_LV 12 V, 2.5 ohm, d0 0.58, IL_ref 16 A, GSSAM_expint;
% variac test: the same with sides.LV = "Variac").
% To add a controller: a law in control_task (duty_* functions), a mode in controller_settings, its gains
% in current_control_gains and its runs below.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
t_total = tic;

%% Settings
test = "Laws";              % "Laws" | "ModelFree" | "ModelFreeWindow"
plant = "GSSAM_expint";     % simulate_converter Plant: "Simscape" | "SPS" | "GSSAM" | "GSSAM_expint" | "CasADi"
convs = "Boost";            % "Boost" | "Buck" | "Bidirectional", several: one run set each
sides = struct('LV', "", 'HV', "");   % side circuits of every converter (converter_params LV=, HV=;
                            %   "": the converter's default; e.g. LV = "Variac", or the Bidirectional
                            %   with the source on HV: LV = "Resistor", HV = "DC")
V_LV = 12;                  % [V] LV side (source, or the nominal load side)
IL_ref = 16;                % [A] reference per phase after the step
V_HV = sqrt(3*IL_ref*V_LV*2.5);   % [V] HV side (source, or the nominal load side: 2.5 ohm here)
d0 = 0.58;                  % switched IGBT's duty of the initial state (NaN: converter_params' p.d0)
f_ctrl = 1e3;               % [Hz] control and ADC rate (must divide f_sw): the firmware's CONTROL_RATE_HZ
t_end = 0.3;                % [s]
% Observers (each run with each): name, ObserverMethod of controller_settings ("None": the ADC
% samples), process noise scale of the "Kalman" one (KalmanQScale, 1: calibration.h) and plant
% identification (R_L, VD, firmware observer.c). The ADC samples only by default; all rows: the
% filter comparison of compare_filters in closed loop (window estimators dropped there, 2026-12-05).
observers = table( ...
    ["ADC"; "Kalman"; "Model Kalman"; "Model Kalman + plant ID"], ...
    ["None"; "Kalman"; "ModelKalman"; "ModelKalman"], [1; 100; 1; 1], [false; false; false; true], ...
    'VariableNames', ["name", "method", "q_scale", "plant_id"]);
observers = observers(1, :);
load_id = false;            % load identification (G, IDC)
adc_noise = true;           % ADC noise (p.var_*/p.adc_samples); false: none
mf_window = 25;             % model-free: m, window of 2m control periods (2m + 1 IL samples)
mf_windows = [1 2 3 5 8 12 18 25];   % "ModelFreeWindow": the m swept (windows 2 ... 50 periods)
docs = false;               % true: figures to docs/img (the control page)
% PI: "FrequencyResponse" (crossover fc_pi, PI phase pi_phase) or "PolePlacement" (ts, zeta).
% Feedback linearization (and model-free): always pole placement, zeta and the 2 % settling time
% ts (30 ms: the settling of the 100 Hz / 60 deg frequency-response design used until 2026-12-05,
% 27 ms), with the reference prefilter (controller_settings RefPrefilter) cancelling the PI's zero.
design = struct('method', "FrequencyResponse", ...
                'pi_discrete', true, 'fc_pi', 100, 'pi_phase', -88, ...   % PI: discrete design, [Hz], [deg]
                'ts', 0.03, 'zeta', sqrt(2)/2, 'IL_ref', IL_ref);

%% Runs of the test: law, label and extra controller_settings options of each
if test == "Laws"
    laws = ["PI", "FeedbackLinearization", "FeedbackLinearizationDiscrete", "ModelFree"];
    names = ["PI", "Feedback linearization", "Feedback linearization (discrete)", "Model-free"];
    opts = {{}, {}, {}, {"ModelFreeWindow", mf_window}};
elseif test == "ModelFreeWindow"
    [E, M] = ndgrid(["Algebraic", "SavitzkyGolay"], mf_windows);
    laws = repmat("ModelFree", 1, numel(E));
    names = replace(E(:).', ["Algebraic", "SavitzkyGolay"], ["algebraic", "SG"]) + ", " + 2*M(:).' + " periods";
    opts = arrayfun(@(k) {"ModelFreeEstimator", E(k), "ModelFreeWindow", M(k)}, 1:numel(E), 'UniformOutput', false);
else
    laws = ["FeedbackLinearization", repmat("ModelFree", 1, 4)];
    names = ["Feedback linearization", "MF algebraic, \alpha measured", "MF algebraic, \alpha fixed", ...
             "MF Savitzky-Golay, \alpha measured", "MF Savitzky-Golay, \alpha fixed"];
    mf = @(est, al) {"ModelFreeEstimator", est, "ModelFreeAlpha", al, "ModelFreeVHV", V_HV, ...
                     "ModelFreeWindow", mf_window};
    opts = {{}, mf("Algebraic", "Measured"), mf("Algebraic", "Fixed"), ...
            mf("SavitzkyGolay", "Measured"), mf("SavitzkyGolay", "Fixed")};
end
[O, J] = ndgrid(1:height(observers), 1:numel(laws));   % every run with every observer
O = O(:).';  J = J(:).';
labels = names(J);
if height(observers) > 1
    labels = labels + " (" + observers.name(O).' + ")";
end
obs_tag = "_" + regexprep(lower(observers.name(O)), "[^a-z0-9]+", "_").';   % figure file names
obs_tag(observers.method(O) == "None") = "";

%% Simulations
log = {};
if startsWith(plant, "GSSAM") && test ~= "ModelFreeWindow"
    log = {"LogWindows", [0 t_end]};          % the ripple over the whole run (plant figures)
end
n_c = numel(convs);  n_r = numel(J);
runs = cell(n_c, n_r);  P = cell(n_c, 1);  rows = table();
for c = 1:n_c
    p = current_test_point(convs(c), V_LV, V_HV, IL_ref, f_ctrl, LV=sides.LV, HV=sides.HV);
    if ~isnan(d0), p.d0 = d0; end
    p.t_end = t_end;
    p.expint_dense_pts = 30;                  % ripple rebuilt over the whole run: 30 points per period
    [p.var_IL, p.var_LV, p.var_HV] = deal(adc_noise*p.var_IL, adc_noise*p.var_LV, adc_noise*p.var_HV);
    P{c} = p;
    for r = 1:n_r
        j = J(r);
        [Kp, Ki, note] = current_control_gains(laws(j), p, V_HV, design);
        fprintf("[%d/%d] %s, %s: Kp_i = %.4g, Ki_i = %.4g (%s)\n", (c - 1)*n_r + r, n_c*n_r, ...
                run_name(p), labels(r), Kp, Ki, note);
        ctrl = controller_settings(p, "Mode", laws(j), "Kp_i", Kp, "Ki_i", Ki, "IL_ref", IL_ref, ...
                                   "Observer", observers.method(O(r)) ~= "None", ...
                                   "ObserverMethod", replace(observers.method(O(r)), "None", "Kalman"), ...
                                   "KalmanQScale", observers.q_scale(O(r)), "PlantID", observers.plant_id(O(r)), ...
                                   "LoadID", load_id, "RefPrefilter", laws(j) ~= "PI", opts{j}{:});
        res = simulate_converter(p, "Plant", plant, "Controller", ctrl, log{:});
        if ismember(plant, ["Simscape", "SPS"])
            res = compact_result(res, p);
        end
        runs{c, r} = res;
        % metrics on the PWM-period average (y_dc); with a variac source also on the average over
        % one rectifier ripple period 1/(6 f) (the controller does not act on that ripple)
        refs = "PWM period";  T_avg = p.T;
        if ismember("Variac", [p.lv_circuit, p.hv_circuit])
            refs = [refs, "360 Hz ripple"];  T_avg = [T_avg, 1/(6*p.components.variac.f)]; %#ok<AGROW>
        end
        for k = 1:numel(refs)
            rows = [rows; [table(run_name(p), labels(r), observers.name(O(r)), refs(k), Kp, Ki, ...
                                 'VariableNames', ["converter", "controller", "observer", "average_over", "Kp_i", "Ki_i"]), ...
                           step_metrics(res, p, T_avg(k))]]; %#ok<AGROW>
        end
    end
end
if test == "ModelFreeWindow"
    n_ref = height(rows)/(n_c*n_r);           % metric rows per run (2 with a variac)
    rows.estimator = repmat(repelem(E(J(:)), n_ref, 1), n_c, 1);
    rows.window = repmat(repelem(2*M(J(:)), n_ref, 1), n_c, 1);
end
disp(rows);

%% Save
run_names = string(cellfun(@run_name, P, "UniformOutput", false));
out_dir = fullfile(here, "results", strjoin(run_names, "+") + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
writetable(rows, fullfile(out_dir, "metrics.csv"));
settings = struct('test', test, 'plant', plant, 'convs', convs, 'sides', sides, 'V_LV', V_LV, 'V_HV', V_HV, ...
                  'IL_ref', IL_ref, 'd0', d0, 'f_ctrl', f_ctrl, 'observers', observers,  ...
                  'load_id', load_id, 'adc_noise', adc_noise, 'design', design);
save(fullfile(out_dir, "runs.mat"), "runs", "P", "rows", "settings", "-v7.3");

%% Figures
for c = 1:n_c
    p = P{c};
    src = run_name(p);  fig_dir = out_dir;
    if docs
        src = lower(p.lv_circuit);  fig_dir = fullfile(here, "docs", "img");   % dc | variac
    end
    ttl = sprintf("%s, R_{load} = %.3g \\Omega, f_{ctrl} = %g kHz (%s)", replace(run_name(p), "_", " "), ...
                  p.R_load, f_ctrl/1e3, plant);
    pre = fullfile(fig_dir, src);
    if test == "Laws"
        t_range = [0.01 0.1];   % [s] around the reference step (20 ms)
        for r = 1:n_r
            plot_control_results(runs(c, r), labels(r), pre + "_" + laws(J(r)) + obs_tag(r), ...
                                 Title=ttl, TimeRange=t_range);
        end
        plot_control_results(runs(c, :), labels, pre, Title=ttl, TimeRange=t_range);
    elseif test == "ModelFreeWindow"
        plot_window_sweep(rows(rows.converter == run_name(p) & rows.average_over == "PWM period", :), ttl, pre + "_modelfree_window_metrics.png");
        show = find(E(J(:)) == "SavitzkyGolay" & ismember(2*M(J(:)), [4 10 24 50]));
        plot_control_results(runs(c, show), labels(show), pre + "_modelfree_window", ...
                             Title=ttl + ", model-free (SG, \alpha measured)", TimeRange=[0.01 t_end]);
    else
        plot_control_results(runs(c, :), labels, pre + "_modelfree", ...
                             Title=ttl + sprintf(", window %d periods", 2*mf_window), TimeRange=[0.01 t_end]);
        ia = [2 3];   % alpha measured against fixed (algebraic estimator; Savitzky-Golay gives the same)
        plot_control_results(runs(c, ia), ["\alpha measured", "\alpha fixed"], pre + "_modelfree_alpha", ...
                             Title=ttl + sprintf(", model-free (algebraic, window %d periods)", 2*mf_window), ...
                             TimeRange=[0.01 t_end]);
    end
end
for f = plot_comparison(runs, P, labels, IL_ref)   % true plant signals of every run
    save_figure_fullscreen(f, fullfile(out_dir, string(f.UserData) + ".png"));
end
bdclose('all');
fprintf("Results saved to %s\nTotal time: %.1f min\n", out_dir, toc(t_total)/60);

%% Local functions
function r = compact_result(r, p)
%COMPACT_RESULT Resample a switching run to 20 points per PWM period (memory, file size).
    t = (0:p.T/20:r.t(end)).';
    [tu, iu] = unique(r.t, 'last');
    for f = ["IL", "V_LV", "V_HV", "I_load"]
        x = r.(f);
        r.(f) = interp1(tu, x(iu, :), t);
    end
    r.t = t;
end

function figs = plot_comparison(runs, P, labels, IL_ref)
%PLOT_COMPARISON Phase-averaged current and load-side voltage (true, PWM-period averages) of every run.
    colors = lines(numel(labels));
    figs = gobjects(1, 2);
    names = ["current", "voltage"];
    for s = 1:2
        figs(s) = figure('Name', "Current control - " + names(s), 'UserData', names(s));
        tl = tiledlayout(numel(P), 1, 'TileSpacing', 'compact');
        title(tl, sprintf("Current reference step to %g A per phase (PWM-period averages)", IL_ref));
        for c = 1:numel(P)
            p = P{c};
            [~, load_side] = bus_sides(p);
            ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
            t = (p.T:p.T/4:p.t_end - p.T).';
            for l = 1:numel(labels)
                r = runs{c, l};
                if s == 1
                    y = mean(period_average(r.t, r.IL, p.T, t + p.T/2), 2);
                else
                    y = period_average(r.t, r.("V_" + load_side), p.T, t + p.T/2);
                end
                plot(ax, 1e3*t, y, 'Color', colors(l, :), 'LineWidth', 1.5, 'DisplayName', labels(l));
            end
            if s == 1
                e = runs{c, 1}.est;
                ref = interp1(e.t, e.IL_ref(:, 1), t, 'previous', 'extrap');   % as the controller held it
                plot(ax, 1e3*t, ref, 'k--', 'LineWidth', 1, 'DisplayName', 'Reference');
                ylabel(ax, "I_L (phase mean) [A]");
            else
                ylabel(ax, "V_{" + load_side + "} [V]");
            end
            title(ax, replace(run_name(p), "_", " "));
            legend(ax, 'Location', 'southeast');
        end
        xlabel(ax, 't [ms]');
    end
end

function plot_window_sweep(m, ttl, file)
%PLOT_WINDOW_SWEEP Controller-side step metrics against the window length, one line per estimator.
    f = figure('Position', [100 100 1100 700]);
    tl = tiledlayout(f, 2, 3, 'TileSpacing', 'compact');
    title(tl, ttl + ", model-free (\alpha measured): window sweep");
    vars = ["est_rise_ms", "est_overshoot_pct", "est_settling_ms", "est_final_error_A", "est_current_var_A2", "est_duty_var"];
    labels = ["10-90 % rise [ms]", "overshoot [%]", "2 % settling [ms]", "error, last 50 ms [A]", ...
              "I_{L,U} variance, last 50 ms [A^2]", "duty U variance, last 50 ms"];
    for v = 1:numel(vars)
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        for est = unique(m.estimator).'
            k = m.estimator == est;
            plot(ax, m.window(k), m.(vars(v))(k), '-o', 'LineWidth', 1.3, 'DisplayName', est);
        end
        xlabel(ax, "window [control periods]"); ylabel(ax, labels(v));
        if v == 1, legend(ax, 'Location', 'best'); end
    end
    exportgraphics(f, file, 'Resolution', 110);
end
