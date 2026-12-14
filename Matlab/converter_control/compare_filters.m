%% Compare the measurement filters (observers) of the controller, without closing the loop
% Observer study (remade 2026-12-08, user; task_plan Phase 11). One open-loop run per source on LV
% (generator, variac; Boost, resistor on HV) and control rate of simulink/interleaved_3ph_converter.slx
% through simulate_converter (GSSAM_expint, order 12), with the duty staircase of
% common/test_profiles.sldd (duty_profiles(p, "dictionary"): 0.3 for 150 ms (the AC sources settle
% from their no-load voltage), then 0.3 -> 0.7 -> 0.3 in changes of 0.1, each a 20 ms ramp held
% 50 ms; the ramp is a staircase of one step per control update, so each rate is its own run) and
% the ADC noise on. The instantaneous waveforms (switching ripple included: LogWindows) and the
% true PWM-period averages (the GSSAM's averaged states) are saved; the ADC samples are made from
% them offline, one set per ADC sampling (the firmware's burst, or a continuous DMA conversion
% reduced per control period to its mean), and every filter runs offline on each set through the
% controller's own code (control_task, open loop: the filters do not change the duty). So the
% comparison shows the filters' efficiency only (noise left, lag after the steps), not their
% effect on a control loop (that is current_control_test).
% DC source left out (user, 2026-12-08): what works with the generator works with DC (the 1 kHz
% sensor RC); the variac is a bench-only case and may get its own observer.
% Every source runs at the same no-load V_LV (43.9 V; generator at 3464 rpm, converter_params V_src=).
%
% Signals: IL1, V_LV, V_HV and the load current I_load (resistor on HV: V_HV/R_load), each as a
% value and as a derivative (the load identification and the feedback-linearization laws use the
% derivatives). References at the control instants tk:
%   value       the PWM-period average over [tk - T/2, tk + T/2] (the GSSAM's y_dc); with the
%               variac (bench case) also y_dc averaged again over one rectifier ripple period
%               1/(6 f), centred (the controller does not act on the 360 Hz ripple; column average_over)
%   derivative  of the same average: the waveform averaged over one PWM period, m(t), then the
%               centred difference (m(tk + Ts/2) - m(tk - Ts/2))/Ts over one control period Ts
%               (variac: y_dc averaged over 1/(6 f), its centred difference over 1/(6 f)). Not the
%               exact (x(t + T/2) - x(t - T/2))/T: the difference of two points on a ripple of
%               several A, for a change of ~0.04 A per period, cancelled to noise (2026-12-08)
% Metrics per source, rate, sampling, filter, signal and quantity (error = estimate - reference),
% mean over the duty changes:
%   bias          mean of the error in the 10 ms before each change
%   noise_std     std of the error in the 10 ms before each change
%   step_rmse     RMS of the error during each ramp and the 10 ms after it (lag + noise)
%   delay_ms      time for the estimate to cover 63 % of the change of the reference, later than
%                 the reference (value: level before -> level before the next change; derivative:
%                 0 -> the plateau of the ramp, the mean over its second half); changes smaller
%                 than 10 noise_std left out
% and over the whole run (start-up included):
%   ise_norm      (1/T) integral of the squared error over the run, T its duration (the estimate is
%                 held over each control period: the mean of e^2 at the control instants)
%   rms_run       sqrt(ise_norm), in the signal's unit
% Saves data.mat (waveforms and true averages, reusable with load_data), metrics.csv (means) and
% metrics_steps.csv (per step) to converter_control/results/filters_<stamp>/, and figures
% <rate>/filters_<run_name(p)>_<signal>[_dot]_<sampling tag>.png (estimates, error, the ramp
% 0.6 -> 0.7; every filter but "KF + balance") and load_current_<rate>_<sampling tag>.png (the load current of the KF: option 1, the
% capacitor balance as a known input, against option 2, the load current as a state; both sources).

clear; clc; close all;

%% Settings
conv = "Boost";
sources = ["Generator", "Variac"];   % LV circuit (converter_params LV=)
V_LV = 43.9;                % [V] no-load source voltage of every source (generator at ~3464 rpm, converter_params)
R_load = 5;                 % [Ohm] HV load resistor (the largest available)
plant = "GSSAM_expint";     % simulate_converter Plant (order 12, its default)
rates = [1e3, 2e3];         % [Hz] control rates (1 kHz: the firmware's). Must divide f_sw
load_data = "";             % "" simulates; or a data.mat of an earlier run (2026-12-08 and later)

% Filters: name, ObserverMethod ("None" = the ADC sample, derivative by backward difference) and,
% for the model-based Kalman filter (control_task mkf_update, "KF"), its load current
% (controller_settings ModelKalmanLoad: "RandomWalk" = one more state, no load identification;
% "LoadId" = G V_HV + IDC from the Kalman load identification; "Balance" = sum(a IL) - C V_HV' of
% the last estimates, a known input) and its source side (ModelKalmanSource: a random walk, or the
% rectifier's average model, "Rectifier"); load_q: the load-current state's process noise
% (ModelKalmanLoadQ [A/sqrt(s)], used by "RandomWalk" only). The per-signal Kalman (the firmware's) and the window
% estimators were dropped (user, 2026-12-08; window estimators 2026-12-05); the plant
% identification is evaluated on its own.
filters = table( ...
    ["ADC"; "KF"; "KF + load ID"; "KF + source model + load ID"; "KF + balance"], ...
    ["None"; repmat("ModelKalman", 4, 1)], ...
    ["LoadId"; "RandomWalk"; "LoadId"; "LoadId"; "Balance"], ...
    ["RandomWalk"; "RandomWalk"; "RandomWalk"; "Rectifier"; "RandomWalk"], ...
    [3; 3; 3; 3; 3], ...
    'VariableNames', ["name", "method", "load", "source_model", "load_q"]);

% ADC sampling (simulation only, the firmware reads the burst): rate 0 = "Burst", the firmware's
% p.adc_samples back-to-back readings at the control instant (adc.c); rate > 0 = DMA, IL1..ILn,
% V_LV and V_HV converted in turn at `rate` per channel, the control period's block reduced to its
% mean (as the model: controller_settings adc_block_coeffs, sensor_noise; tools/filter_adc_sample). 40 kHz: 2 readings per
% PWM period (20 kHz kept the ripple as a bias; 60 kHz gained little, filters_20261207_150544).
samplings = table(["burst"; "DMA 40 kHz mean"], [0; 40e3], ["burst"; "dma"], ...
                  'VariableNames', ["name", "rate", "tag"]);

sigs = ["IL1", "V_LV", "V_HV", "I_load"];
labels = ["I_{L1} [A]", "V_{LV} [V]", "V_{HV} [V]", "I_{load} [A]"];
dlabels = ["dI_{L1}/dt [A/s]", "dV_{LV}/dt [V/s]", "dV_{HV}/dt [V/s]", "dI_{load}/dt [A/s]"];
rate_tag = @(f) "r" + f/1e3 + "kHz";

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "filters_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);

%% Runs: waveforms and true averages, one per rate and source
if load_data == ""
    data = struct();
    for f_ctrl = rates
        for src = sources
            p = converter_params(conv, LV=src, HV="Resistor", V_src=V_LV);
            p.R_load = R_load;
            assert(abs(p.f_sw/f_ctrl - round(p.f_sw/f_ctrl)) < 1e-9, "f_ctrl must divide f_sw.");
            p.f_ctrl = f_ctrl;  p.T_ctrl = 1/f_ctrl;
            p.duty_profile = duty_profiles(p, "dictionary");
            p.d0 = p.duty_profile.d(1);                    % start in the steady state of the first duty
            tc = p.duty_profile.t_changes;                 % one level more after the last change
            p.t_end = round((2*tc(end) - tc(end - 1) - p.T/2)/p.T)*p.T;   % on the PWM grid (changes are T/2 off it)
            data.(rate_tag(f_ctrl)).(src) = adc_run(p, plant);
        end
    end
    save(fullfile(results_dir, "data.mat"), 'data', 'sources', 'rates', 'conv', 'V_LV', 'R_load', 'plant');
else
    load(load_data, 'data', 'sources', 'rates');
    assert(isfield(data.(rate_tag(rates(1))).(sources(1)), 'wave'), "compare_filters: %s has no waveforms.", load_data);
    for f_ctrl = rates                                  % references rebuilt from the waveform (#61, 2026-12-14)
        for src = sources
            data.(rate_tag(f_ctrl)).(src) = period_references(data.(rate_tag(f_ctrl)).(src));
        end
    end
end

%% Filters, offline on the samples of each ADC sampling
rows = table();
steps = table();
est = struct();
for f_ctrl = rates
    rt = rate_tag(f_ctrl);
    for src = sources
        d = data.(rt).(src);  p = d.p;  n = p.n_phases;
        pwm_mode = converter_mode(p).pwm_mode;          % 0 boost, 1 buck, 2 complementary (config.h)
        meas = filter_adc_sample(d, samplings);
        for s = 1:height(samplings)
            z = meas(s);
            for f = 1:height(filters)
                if filters.method(f) == "None"
                    ctrl = controller_settings(p);
                else
                    ctrl = controller_settings(p, Observer=true, ObserverMethod=filters.method(f), ...
                                               ModelKalmanLoad=filters.load(f), ModelKalmanSource=filters.source_model(f), ...
                                               LoadIdMethod="Kalman", ModelKalmanLoadQ=filters.load_q(f));
                end
                % measurement noise of the filters scaled by the sampling's (z.g: variance over the burst's)
                ctrl.R_meas(1:n + 2) = ctrl.R_meas(1:n + 2).*z.g(:);
                ctrl.mkf_r = ctrl.mkf_r.*sqrt(z.g(:));
                clear control_task
                N = numel(d.tk);
                X = zeros(N, n + 3);  Xd = X;  TH = zeros(N, 2);
                for k = 1:N
                    [~, ~, x_est, x_dot, th] = control_task(d.d_cmd(k)*ones(n, 1), zeros(n, 1), z.LV(k), z.HV(k), ...
                                                            z.IL(k, :).', pwm_mode, 0, p.T, ctrl);
                    X(k, :) = x_est.';  Xd(k, :) = x_dot.';  TH(k, :) = th.';
                end
                % currents in the control direction, as the logged IL (boost: LV -> switch node);
                % load current: the identified G V_HV + IDC with "LoadId" (the KF's model uses it),
                % else I_HIGH (the state, or the capacitor balance); its derivative by difference
                e.IL1 = X(:, 1);  e.V_LV = X(:, n + 1);  e.V_HV = X(:, n + 2);
                e.IL1_dot = Xd(:, 1);  e.V_LV_dot = Xd(:, n + 1);  e.V_HV_dot = Xd(:, n + 2);
                e.I_load = X(:, n + 3);
                if filters.method(f) ~= "None" && filters.load(f) == "LoadId"
                    e.I_load = TH(:, 1).*X(:, n + 2) + TH(:, 2);
                end
                e.I_load_dot = [0; diff(e.I_load)]/p.T_ctrl;
                est.(rt).(src){s, f} = e;
                refs = "PWM period";                    % references: d.true, and d.true_rf (variac)
                if isfield(d, 'true_rf'), refs = [refs, "360 Hz ripple"]; end %#ok<AGROW>
                for ref = refs
                    [x_true, dx_true] = deal(d.true, d.dtrue);
                    if ref ~= "PWM period", [x_true, dx_true] = deal(d.true_rf, d.dtrue_rf); end
                    for sig = sigs
                        for der = [false, true]
                            if der
                                m = filter_metrics(d.tk, e.(sig + "_dot"), dx_true.(sig), d.t_steps, p.duty_profile.t_ramp, true);
                            else
                                m = filter_metrics(d.tk, e.(sig), x_true.(sig), d.t_steps, p.duty_profile.t_ramp, false);
                            end
                            key = table(f_ctrl/1e3, src, samplings.name(s), filters.name(f), sig, ...
                                        string(ifelse(der, "derivative", "value")), ref, 'VariableNames', ...
                                        ["f_ctrl_kHz", "source", "sampling", "filter", "signal", "quantity", "average_over"]);
                            steps = [steps; [repmat(key, height(m), 1), m]]; %#ok<AGROW>
                            if der, x_e = e.(sig + "_dot");  x_r = dx_true.(sig); else, x_e = e.(sig);  x_r = x_true.(sig); end
                            ise_norm = mean((x_e - x_r).^2, 'omitnan');   % (1/T) integral of e^2 dt (estimate held over Ts)
                            rows = [rows; [key, varfun(@(x) mean(x, 'omitnan'), m(:, 2:end), 'OutputFormat', 'table'), ...
                                           table(ise_norm, sqrt(ise_norm))]]; %#ok<AGROW>
                        end
                    end
                end
            end
        end
    end
end
rows.Properties.VariableNames(8:end) = ["bias", "noise_std", "step_rmse", "delay_ms", "ise_norm", "rms_run"];
disp(rows(rows.signal == "IL1" & rows.average_over == "PWM period", :));
writetable(rows, fullfile(results_dir, "metrics.csv"));
writetable(steps, fullfile(results_dir, "metrics_steps.csv"));

%% Plots: per rate, source, signal (value and derivative) and sampling (3x1): the estimates over the
% staircase, their error against the reference (with the variac only its 360 Hz average, the
% quantity the filters should give) and the ramp 0.6 -> 0.7
% colors: MATLAB's default order, in turn for the plotted series; black only for the reference (user)
colors = get(groot, 'defaultAxesColorOrder');
shown = filters.name ~= "KF + balance";        % option 1 only in its own figure (load_current_*, user 2026-12-08)
for f_ctrl = rates
    rt = rate_tag(f_ctrl);
    mkdir(fullfile(results_dir, rt));
    for src = sources
        d = data.(rt).(src);  p = d.p;
        [x_ref, dx_ref] = deal(d.true, d.dtrue);  ref_name = "true (PWM-period average, y_{dc})";
        if isfield(d, 'true_rf')
            [x_ref, dx_ref] = deal(d.true_rf, d.dtrue_rf);  ref_name = "true (y_{dc} averaged over the 360 Hz ripple)";
        end
        for s = 1:height(samplings)
            for r = 1:numel(sigs)
                for der = [false, true]
                    sig = sigs(r);  fld = sig + ifelse(der, "_dot", "");
                    ref = x_ref.(sig);  lab = labels(r);
                    if der, ref = dx_ref.(sig);  lab = dlabels(r); end
                    fig = figure('Name', "Filters - " + src + " - " + fld + " - " + samplings.name(s), 'Position', [50 50 1100 950], 'Visible', 'off');
                    tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact');
                    title(tl, {sprintf("%s, source %s (V_{LV} %.1f V), R_{load} %g \\Omega, open loop, %s", conv, src, ...
                               p.V_LV, p.R_load, strrep(d.plant, "_", "\_")), ...
                               sprintf("f_{ctrl} = %g kHz, ADC noise %g counts per reading, sampling: %s", ...
                               p.f_ctrl/1e3, p.adc_noise_counts, samplings.name(s))});
                    plot_estimates(tl, d, p, est.(rt).(src)(s, shown), fld, ref, ref_name, lab, filters.name(shown), colors(1:nnz(shown), :));
                    exportgraphics(fig, fullfile(results_dir, rt, "filters_" + run_name(p) + "_" + fld + "_" + samplings.tag(s) + ".png"), ...
                                   'Resolution', 110);
                    close(fig);
                end
            end
        end
    end
    % The load current of the KF: option 1, the capacitor balance as a known input (drawn first,
    % behind), against option 2, one more state (random walk), both sources, per sampling;
    opts = ["KF + balance", "KF"];
    opt_names = ["Option 1: capacitor balance", "Option 2: load current as a KF state"];
    pick = arrayfun(@(o) find(filters.name == o), opts);
    for s = 1:height(samplings)
        fig = figure('Name', "Load current - " + rt + " - " + samplings.name(s), 'Position', [50 50 1500 950], 'Visible', 'off');
        tl = tiledlayout(fig, 3, numel(sources), 'TileSpacing', 'compact', 'TileIndexing', 'columnmajor');
        title(tl, {"Load current of the KF: option 1, the capacitor balance \Sigma a I_L - C dV_{HV}/dt, vs option 2, a state (random walk)", ...
                   sprintf("%s, R_{load} %g \\Omega, open loop, f_{ctrl} = %g kHz, sampling: %s", conv, R_load, f_ctrl/1e3, samplings.name(s))});
        for src = sources
            d = data.(rt).(src);  p = d.p;
            ref = d.true.I_load;  ref_name = "true (V_{HV}/R_{load}, PWM-period average)";
            if isfield(d, 'true_rf'), ref = d.true_rf.I_load;  ref_name = "true (averaged over the 360 Hz ripple)"; end
            ax = plot_estimates(tl, d, p, est.(rt).(src)(s, pick), "I_load", ref, ref_name, labels(4), opt_names, colors(1:2, :));
            title(ax(1), src + ": " + ax(1).Title.String);
            % metrics in the error tile: noise before the changes / RMS during the ramps
            over = "PWM period";
            if isfield(d, 'true_rf'), over = "360 Hz ripple"; end
            k = rows.f_ctrl_kHz == f_ctrl/1e3 & rows.source == src & rows.sampling == samplings.name(s) & ...
                rows.signal == "I_load" & rows.quantity == "value" & rows.average_over == over;
            txt = strings(numel(opts), 1);
            for j = 1:numel(opts)
                r = rows(k & rows.filter == opts(j), :);
                txt(j) = sprintf("%s: noise %.2f A, ramp RMS %.2f A", opt_names(j), r.noise_std, r.step_rmse);
            end
            text(ax(2), 0.01, 0.97, txt, 'Units', 'normalized', 'VerticalAlignment', 'top', 'FontSize', 9, 'BackgroundColor', 'w');
        end
        exportgraphics(fig, fullfile(results_dir, "load_current_" + rt + "_" + samplings.tag(s) + ".png"), 'Resolution', 110);
        close(fig);
    end
end
fprintf("Results saved to %s\n", results_dir);

%% Local functions
function d = adc_run(p, plant)
%ADC_RUN Open-loop run: the instantaneous waveforms (the ADC samples are made from them,
%   filter_adc_sample), the true averages and their derivatives at the control instants.
    p.expint_dense_pts = 30;                       % ripple rebuilt over the whole run: 30 points per period
    res = simulate_converter(p, Plant=plant, LogWindows=[0 p.t_end]);
    Ts = p.T_ctrl;
    tk = (0:Ts:p.t_end - Ts).';
    d.p = p;  d.plant = plant;  d.tk = tk;
    d.wave = struct('t', res.win.t, 'IL', res.win.IL, 'V_LV', res.win.V_LV, 'V_HV', res.win.V_HV);
    % duty the plant applies over [tk, tk + T_ctrl): the profile as the Controller reads it at tk (the
    % profile changes T/2 after the control instants; checked 2026-12-08: the level one period later
    % made the filters' ramp errors worse)
    d.d_cmd = p.duty_profile.d(discretize(tk, [p.duty_profile.t; Inf]), 1);

    d.t_steps = arrayfun(@(t) tk(find(tk > t, 1)), p.duty_profile.t_changes);  % first update after each change start
    d = period_references(d);                      % the true averages and their derivatives at tk
end

function d = period_references(d)
%PERIOD_REFERENCES True PWM-period averages at the control instants tk, centred (window
%   [tk - T/2, tk + T/2]), from the instantaneous waveform d.wave (saved over the whole run, T/30), and
%   their derivatives (period_derivative). The GSSAM's y_dc is the same centred average within 0.5 mA
%   (#61: reading y_dc at tk + T/2 made the reference T/2 late; from the waveform, the saved runs of
%   2026-12-08, made before #57, get the same reference). Variac (bench case): the rectifier's 6*f ripple
%   is in the averages too, and the controller does not act on it: a second reference, the averages
%   averaged again over one ripple period, centred on the sample (d.true_rf; the metrics are given
%   against both references), and its derivative.
    p = d.p;  tk = d.tk;
    [wt, iu] = unique(d.wave.t, 'last');
    W = [d.wave.IL(iu, 1), d.wave.V_LV(iu), d.wave.V_HV(iu)];
    Y = period_average(wt, W, p.T, max(tk + p.T/2, wt(1) + p.T));   % over [tk - T/2, tk + T/2]; at tk = 0
                                                   % the first period (the run starts in periodic steady state)
    d.true = struct('IL1', Y(:, 1), 'V_LV', Y(:, 2), 'V_HV', Y(:, 3), 'I_load', Y(:, 3)/p.R_load);   % resistor on HV
    d.dtrue = period_derivative(d);
    if p.lv_circuit == "Variac"
        T_r = 1/(6*p.components.variac.f);
        k = wt >= wt(1) + p.T/2 & wt <= wt(end) - p.T/2;
        tm = wt(k);
        M = period_average(wt, W, p.T, tm + p.T/2);   % the centred period average at every sample
        Yr = period_average(tm, M, T_r, tk + T_r/2);
        dY = (interp1(tm, M, tk + T_r/2) - interp1(tm, M, tk - T_r/2))/T_r;
        d.true_rf = struct('IL1', Yr(:, 1), 'V_LV', Yr(:, 2), 'V_HV', Yr(:, 3), 'I_load', Yr(:, 3)/p.R_load);
        d.dtrue_rf = struct('IL1', dY(:, 1), 'V_LV', dY(:, 2), 'V_HV', dY(:, 3), 'I_load', dY(:, 3)/p.R_load);
    end
end

function dtrue = period_derivative(d)
%PERIOD_DERIVATIVE Derivative of the PWM-period averages at the control instants: the waveform
%   averaged over one period T (cumulative integral), m(t), and its centred difference over one
%   control period, (m(tk + Ts/2) - m(tk - Ts/2))/Ts.
    p = d.p;  Ts = p.T_ctrl;  tk = d.tk;
    [wt, iu] = unique(d.wave.t, 'last');
    W = [d.wave.IL(iu, 1), d.wave.V_LV(iu), d.wave.V_HV(iu)];
    m = @(t) period_average(wt, W, p.T, t + p.T/2);     % average over [t - T/2, t + T/2]
    dW = (m(tk + Ts/2) - m(tk - Ts/2))/Ts;
    dtrue = struct('IL1', dW(:, 1), 'V_LV', dW(:, 2), 'V_HV', dW(:, 3), 'I_load', dW(:, 3)/p.R_load);
end

function ax = plot_estimates(tl, d, p, e, fld, ref, ref_name, lab, names, colors)
%PLOT_ESTIMATES Three tiles of tl: the estimates e{f}.(fld) with the reference over the staircase,
%   their error, and the ramp 0.6 -> 0.7. Returns the axes.
    t_s = d.t_steps(4);                             % the change 0.6 -> 0.7
    zoom = [t_s - 5e-3, t_s + p.duty_profile.t_ramp + 20e-3];
    ax = gobjects(3, 1);
    for w = 1:3                                     % top: staircase; middle: error; bottom: the ramp
        ax(w) = nexttile(tl); hold(ax(w), 'on'); grid(ax(w), 'on');
        err = w == 2;
        if ~err
            plot(ax(w), 1e3*d.tk, ref, 'k', 'LineWidth', 1.5, 'DisplayName', ref_name);
        end
        for f = 1:numel(e)
            stairs(ax(w), 1e3*d.tk, e{f}.(fld) - err*ref, 'Color', colors(f, :), 'LineWidth', 1, 'DisplayName', names(f));
        end
        ylabel(ax(w), lab);
        switch w
            case 1
                xlim(ax(w), [0, 1e3*p.t_end]);
                title(ax(w), sprintf("Duty %.1f \\rightarrow %.1f \\rightarrow %.1f, ramps of %g ms", p.duty_profile.d(1), ...
                      max(p.duty_profile.d), p.duty_profile.d(end), 1e3*p.duty_profile.t_ramp));
                legend(ax(w), 'Location', 'northwest', 'FontSize', 8);
            case 2
                xlim(ax(w), [0, 1e3*p.t_end]);  ylabel(ax(w), "error [" + extractBetween(lab, "[", "]") + "]");
                title(ax(w), "Estimate - " + extractBetween(ref_name, "(", ")"));
                lim = max(abs(ylim(ax(w))));
                yr = prctile(abs(cell2mat(cellfun(@(x) x.(fld) - ref, e, 'UniformOutput', false))), 99, 'all');
                if isfinite(yr) && yr > 0, ylim(ax(w), [-1, 1]*min(lim, 1.5*yr)); end
            case 3
                xlim(ax(w), 1e3*zoom);  title(ax(w), 'Ramp 0.6 \rightarrow 0.7');
        end
        xlabel(ax(w), 't [ms]');
    end
end

function y = ifelse(c, a, b)
    if c, y = a; else, y = b; end
end
