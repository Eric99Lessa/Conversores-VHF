%% Compare the measurement filters (observers) of the controller, without closing the loop
% One open-loop switching run per converter (simulink/interleaved_3ph_converter.slx, Simscape
% plant, simulate_switching) with a duty step p.d0 -> p.d1 and the ADC noise on. The ADC
% samples the controller sees (sensor RC + noise, every p.T_ctrl) and the true PWM-period
% averages are saved; then every filter runs offline on the same samples, through the
% controller's own code (control_task, open loop: the filters do not change the duty).
% So the comparison shows the filters' efficiency only (noise left, lag after the step), not
% their effect on a control loop (that is compare_current_control).
% Metrics per signal (IL1, V_LV, V_HV), error = estimate - true PWM-period average at the
% sample instants:
%   noise_std     std of the error in steady state (last 30 ms)
%   step_rmse     RMS of the error in the 10 ms after the duty step (lag + noise)
%   delay_ms      time for the estimate to cover 63 % of the step of the true average
% Saves data.mat (samples and true averages, reusable with load_data = true), metrics.csv
% and figures to converter_control/results/filters_<stamp>/.

clear; clc; close all;

%% Settings
convs = ["Boost", "Buck"];
V_LV = 24;  V_HV = 48;  IL_ref = 5;   % operating point (current_test_point): load resistor
f_ctrl = 2e3;                         % [Hz] control and ADC rate
t_end = 0.1;                          % [s] duty step at p.t_step (20 ms)
load_data = "";                       % "" simulates; or a data.mat of an earlier run
% Filters: name, ObserverMethod ("None" = the ADC sample), cutoff of the currents and of
% the voltages (LowPass)
% ModelKalman: model-based Kalman filter (controller_settings ModelKalmanQ: std per update
% of [IL, source voltage, load-side voltage]; load from the Adam load identification)
filters = table( ...
    ["ADC"; "Kalman"; "Kalman + plant ID"], ...
    ["None"; "ModelKalman"; "ModelKalman"], ...
    [NaN; NaN; NaN], [NaN; NaN; NaN], ...
    [nan(1, 3); 0.05, 0.0005, 0.01; 0.05, 0.0005, 0.01], ...
    [0; 0; 1], ...
    'VariableNames', ["name", "method", "fc_I", "fc_V", "mkf_q", "plant_x"]);
% plant_x: plant identification (R_L, VD, Adam) off (0) or on with the firmware rates
% (controller_settings plant_alpha) times plant_x
% Other filters of controller_settings can be added as rows, e.g. the per-signal Kalman
% ("Kalman") or a low-pass ("LowPass", fc_I, fc_V).

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "filters_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);

%% Switching runs: ADC samples and true averages
if load_data == ""
    data = struct();
    for c = convs
        p = current_test_point(c, V_LV, V_HV, IL_ref, f_ctrl);
        p.t_end = t_end;
        data.(c) = adc_run(p);
    end
    save(fullfile(results_dir, "data.mat"), 'data', 'convs', 'V_LV', 'V_HV', 'IL_ref', 'f_ctrl', 't_end');
else
    load(load_data, 'data');
end

%% Filters, offline on the same samples
rows = table();
est = struct();
for c = convs
    d = data.(c);  p = d.p;  n = p.n_phases;
    pwm_mode = double(c ~= "Boost");                % 0 boost, 1 buck (config.h)
    for f = 1:height(filters)
        if filters.method(f) == "None"
            ctrl = controller_settings(p);
        elseif filters.method(f) == "ModelKalman"
            ctrl = controller_settings(p, Observer=true, ObserverMethod="ModelKalman", ...
                                       ModelKalmanQ=filters.mkf_q(f, :), PlantID=filters.plant_x(f) > 0);
            ctrl.plant_alpha = ctrl.plant_alpha*max(filters.plant_x(f), 1);
        elseif filters.method(f) == "LowPass"
            ctrl = controller_settings(p, Observer=true, ObserverMethod="LowPass", ...
                                       LowPassCutoff=filters.fc_I(f), LowPassCutoffV=filters.fc_V(f));
        else
            ctrl = controller_settings(p, Observer=true, ObserverMethod=filters.method(f));
        end
        clear control_task
        X = zeros(numel(d.tk), n + 3);
        for k = 1:numel(d.tk)
            [~, ~, x_est] = control_task(d.d_cmd(k)*ones(n, 1), zeros(n, 1), d.LV(k), d.HV(k), ...
                                         d.IL(k, :).', pwm_mode, 0, p.T, ctrl);
            X(k, :) = x_est.';
        end
        % currents in the control direction, as the logged IL (boost LV -> switch node, buck
        % toward the load)
        e.IL1 = X(:, 1);  e.V_LV = X(:, n + 1);  e.V_HV = X(:, n + 2);
        est.(c){f} = e;
        for sig = ["IL1", "V_LV", "V_HV"]
            rows = [rows; [table(c, filters.name(f), sig, 'VariableNames', ["converter", "filter", "signal"]), ...
                           filter_metrics(d.tk, e.(sig), d.true.(sig), d.t_step_k, p)]]; %#ok<AGROW>
        end
    end
end
disp(rows);
writetable(rows, fullfile(results_dir, "metrics.csv"));

%% Plots: step and steady state, per converter and signal
colors = lines(height(filters));
for c = convs
    d = data.(c);  p = d.p;
    fig = figure('Name', "Filters - " + c, 'Position', [50 50 1400 900]);
    tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact');
    title(tl, sprintf("%s, open loop, duty %.2f \\rightarrow %.2f at %.1f ms, f_{ctrl} = %g kHz, ADC noise %g counts (mean of %d)", ...
          c, p.d0, p.d1, 1e3*p.t_step, p.f_ctrl/1e3, p.adc_noise_counts, p.adc_samples));
    wins = {[p.t_step - 3e-3, p.t_step + 15e-3], [p.t_end - 15e-3, p.t_end]};
    labels = ["IL1 [A]", "V_{LV} [V]", "V_{HV} [V]"];
    sigs = ["IL1", "V_LV", "V_HV"];
    for r = 1:3
        for w = 1:2
            ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
            plot(ax, 1e3*d.tk, d.true.(sigs(r)), 'k', 'LineWidth', 1.5, 'DisplayName', 'true (PWM-period average)');
            for f = 1:height(filters)
                stairs(ax, 1e3*d.tk, est.(c){f}.(sigs(r)), 'Color', colors(f, :), 'LineWidth', 1 + (f > 2)*0.3, ...
                       'DisplayName', filters.name(f));
            end
            xlim(ax, 1e3*wins{w}); ylabel(ax, labels(r));
            if r == 1 && w == 1, title(ax, 'Duty step'); legend(ax, 'Location', 'southeast'); end
            if r == 1 && w == 2, title(ax, 'Steady state'); end
        end
    end
    xlabel(tl, 't [ms]');
    exportgraphics(fig, fullfile(results_dir, "filters_" + lower(c) + ".png"), 'Resolution', 110);
end
fprintf("Results saved to %s\n", results_dir);

%% Local functions
function d = adc_run(p)
%ADC_RUN Open-loop switching run logging the ADC outputs (the controller's inputs).
    mdl = 'interleaved_3ph_converter';
    simIn = simulate_switching(p, SimulationInputOnly=true);
    load_system(mdl);
    names = ["LV", "HV", "IL"];
    for k = 1:3
        ph = get_param([mdl '/Sensors/ADC ' char(names(k))], 'PortHandles');
        set_param(ph.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
                  'DataLoggingName', char(names(k) + "_adc"));
    end
    simIn = simIn.setModelParameter('SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    out = sim(simIn);
    close_system(mdl, 0);                           % logging was only for this run
    Ts = p.T_ctrl;
    tk = (0:Ts:p.t_end - Ts).';
    held = @(name) hold_value(out.logsout.get(name).Values, tk + Ts/2);   % value held over [tk, tk + Ts)
    d.p = p;  d.tk = tk;
    d.LV = held("LV_adc");  d.HV = held("HV_adc");  d.IL = held("IL_adc");
    d.d_cmd = p.d0 + (tk > p.t_step)*(p.d1 - p.d0); % duty latched at the first update after t_step
    d.t_step_k = tk(find(tk > p.t_step, 1));
    % true PWM-period averages (centred) at the sample instants
    t = out.IL.Time;  IL = squeeze(out.IL.Data);
    if size(IL, 1) ~= numel(t), IL = IL.'; end
    V_LV = interp1(out.V_LV.Time, squeeze(out.V_LV.Data), t);
    V_HV = interp1(out.V_HV.Time, squeeze(out.V_HV.Data), t);
    tc = tk + p.T/2;                                % window [tk - T/2, tk + T/2]
    d.true.IL1 = period_average(t, IL(:, 1), p.T, tc);
    d.true.V_LV = period_average(t, V_LV, p.T, tc);
    d.true.V_HV = period_average(t, V_HV, p.T, tc);
end

function y = hold_value(ts, tq)
    v = squeeze(ts.Data);
    if size(v, 1) ~= numel(ts.Time), v = v.'; end
    y = interp1(ts.Time, v, tq, 'previous', 'extrap');
end

function m = filter_metrics(tk, x, x_true, t_step, p)
%FILTER_METRICS Noise in steady state, error after the step and delay of the estimate.
    e = x - x_true;
    ss = tk >= p.t_end - 0.03;
    stp = tk >= t_step & tk < t_step + 0.01;
    noise_std = std(e(ss));
    step_rmse = sqrt(mean(e(stp).^2));
    % delay: time to cover 63 % of the step of the true average (from before the step to
    % the end), estimate minus true
    before = mean(x_true(tk > t_step - 0.005 & tk < t_step));
    after = mean(x_true(ss));
    lvl = before + 0.63*(after - before);
    cross = @(y) tk(find(tk >= t_step & sign(after - before)*(y - lvl) >= 0, 1));
    tt = cross(x_true);  te = cross(x);
    delay_ms = NaN;
    if ~isempty(tt) && ~isempty(te) && abs(after - before) > 10*noise_std
        delay_ms = 1e3*(te - tt);
    end
    m = table(noise_std, step_rmse, delay_ms);
end
