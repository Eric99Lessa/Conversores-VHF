%% Compare the measurement filters (observers) of the controller, without closing the loop
% One open-loop run per source on LV (DC, generator, variac; Boost, resistor on HV) of
% simulink/interleaved_3ph_converter.slx through simulate_converter (GSSAM_expint, order 12),
% with the duty staircase of common/test_profiles.sldd (duty_profiles(p, "dictionary"):
% 0.3 for 150 ms (the AC sources settle from their no-load voltage), then 0.3 -> 0.7 -> 0.3 in
% changes of 0.1, each a 20 ms ramp held 50 ms: steps of 0.1 drove the current negative) and the
% ADC noise on. The instantaneous waveforms (switching ripple included, rebuilt over the whole
% run: LogWindows) and the true PWM-period averages (the GSSAM's averaged states) are saved; the
% ADC samples are made from them offline, one set per ADC sampling (samplings below: the
% firmware's burst, or a continuous DMA conversion reduced per control period), and every
% filter runs offline on each set, through the controller's own code (control_task, open loop:
% the filters do not change the duty). So the comparison shows the filters' efficiency only
% (noise left, lag after the steps), not their effect on a control loop (that is
% current_control_test).
% Every source runs at the same no-load V_LV (43.9 V; the generator's speed follows: 3464 rpm since the
% EMF fix of 2026-12-07, 6000 rpm before, when K_e was read as line-line)
% (converter_params V_src=; the variac's position follows it).
% Metrics per source, filter and signal (IL1, V_LV, V_HV), error = estimate - true PWM-period
% average at the sample instants (the GSSAM's y_dc; with the variac, a bench case, also against y_dc
% averaged again over one rectifier ripple period 1/(6 f), centred: the 360 Hz ripple is in y_dc and
% the controller does not act on it; column average_over), mean over the duty steps:
%   bias          mean of the error in the 10 ms before each change (e.g. the ripple a fixed
%                 sampling phase leaves)
%   noise_std     std of the error in the 10 ms before each change
%   step_rmse     RMS of the error during each ramp and the 10 ms after it (lag + noise)
%   delay_ms      time for the estimate to cover 63 % of the change of the true average, later
%                 than the true average (changes smaller than 10 noise_std left out)
% The study is open loop only: it looks for the best estimate of the states (2026-12-06; the
% closed-loop runs of the same filters in current_control_test are kept as data, not as the study).
% Saves data.mat (waveforms and true averages, reusable with load_data), metrics.csv (means) and
% metrics_steps.csv (per step), per source and signal to converter_control/results/filters_<stamp>/:
% filters_<run_name(p)>_<signal>_<sampling tag>.png (the filters on one sampling: estimates, error
% against the reference, the ramp 0.6 -> 0.7; the variac against its 360 Hz average only).

clear; clc; close all;

%% Settings
conv = "Boost";
sources = ["DC", "Generator", "Variac"];   % LV circuit (converter_params LV=)
V_LV = 43.9;                % [V] no-load source voltage of every source (generator at ~3464 rpm, converter_params)
R_load = 5;                 % [Ohm] HV load resistor (the largest available)
plant = "GSSAM_expint";     % simulate_converter Plant (order 12, its default)
f_ctrl = 1e3;               % [Hz] control rate (the firmware's; 2 kHz tested 2026-12-07). Must divide f_sw
load_data = "";             % "" simulates; or a data.mat of an earlier run

% Filters: name, ObserverMethod ("None" = the ADC sample) and the
% Kalman's process noise scale (KalmanQScale: 1 = calibration.h; the firmware's values lagged 3-4 ms
% here, 2026-12-05: the per-signal Kalman runs at 100x, labelled just "Kalman").
% ModelKalman: model-based Kalman filter (controller_settings ModelKalmanQ default: the source
% voltage's noise larger for AC sources; load from the Adam load identification).
% The window estimators (SavitzkyGolay, AlgebraicEstimator, linear or quadratic) were dropped on
% 2026-12-05: at 1 kHz their 12 ms window lags ~3 ms at 100 Hz, unstable in closed loop (filter study,
% observers/docs). Still available in controller_settings (ObserverMethod, ObserverOrder).
% The plant identification (R_L, VD) is a separate algorithm, evaluated on its own (2026-12-06): off here.
% source_model: the model-based filter's source side (controller_settings ModelKalmanSource): a random
% walk, or the rectifier's average model ("Rectifier", 2026-12-07: generator and variac, skipped with a DC source).
% load_id: the load identification's method with the model-based filter (LoadIdMethod: "Adam", the firmware, or "Kalman").
filters = table( ...
    ["ADC"; "Kalman"; "Model Kalman"; "Model Kalman + load KF"; "Model Kalman + rectifier"; "Model Kalman + rectifier + load KF"], ...
    ["None"; "Kalman"; repmat("ModelKalman", 4, 1)], [1; 100; ones(4, 1)], ...
    ["RandomWalk"; "RandomWalk"; "RandomWalk"; "RandomWalk"; "Rectifier"; "Rectifier"], ["Adam"; "Adam"; "Adam"; "Kalman"; "Adam"; "Kalman"], ...
    'VariableNames', ["name", "method", "q_scale", "source_model", "load_id"]);
has_model = @(p, f) filters.source_model(f) ~= "Rectifier" || ismember(p.lv_circuit, ["Generator", "Variac"]);

% ADC sampling (2026-12-06; simulation only, the firmware reads the burst): rate 0 = "Burst", the
% firmware's p.adc_samples back-to-back readings at the control instant (adc.c); rate > 0 = DMA,
% IL1..ILn, V_LV and V_HV converted in turn at `rate` per channel over the control period before
% the instant, the block reduced to its mean (the quantity wanted is the average; a line fitted to
% the block, SG or algebraic, overshot on the ramps at its end value and equals the mean at its
% centre: runs filters_20261206_124433 / 132835, dropped 2026-12-07). Rates: multiples of f_PWM
% (20 kHz, one reading per period, keeps the ripple as a bias; 100 kHz is at the ESP32's quality
% limit; 60 kHz gained little over 40 kHz, run filters_20261207_150544). Details: adc_sample below.
samplings = table(["burst"; "DMA 40 kHz mean"], [0; 40e3], ["burst"; "dma"], ...
                  'VariableNames', ["name", "rate", "tag"]);

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "filters_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + "_" + f_ctrl/1e3 + "kHz");
mkdir(results_dir);

%% Runs: ADC samples and true averages
if load_data == ""
    data = struct();
    for src = sources
        p = converter_params(conv, LV=src, HV="Resistor", V_src=V_LV);
        p.R_load = R_load;
        assert(abs(p.f_sw/f_ctrl - round(p.f_sw/f_ctrl)) < 1e-9, "f_ctrl must divide f_sw.");
        p.f_ctrl = f_ctrl;  p.T_ctrl = 1/f_ctrl;
        p.duty_profile = duty_profiles(p, "dictionary");
        p.d0 = p.duty_profile.d(1);                    % start in the steady state of the first duty
        tc = p.duty_profile.t_changes;                 % one level more after the last change
        p.t_end = round((2*tc(end) - tc(end - 1) - p.T/2)/p.T)*p.T;   % on the PWM grid (changes are T/2 off it)
        data.(src) = adc_run(p, plant);
    end
    save(fullfile(results_dir, "data.mat"), 'data', 'sources', 'conv', 'V_LV', 'R_load', 'plant', 'f_ctrl');
else
    load(load_data, 'data', 'sources');
    assert(isfield(data.(sources(1)), 'wave'), "compare_filters: %s has no waveforms (runs before 2026-12-06).", load_data);
end

%% Filters, offline on the samples of each ADC sampling
rows = table();
steps = table();
est = struct();
for src = sources
    d = data.(src);  p = d.p;  n = p.n_phases;
    pwm_mode = converter_mode(p).pwm_mode;          % 0 boost, 1 buck, 2 complementary (config.h)
    meas = adc_sample(d, samplings);
    for s = 1:height(samplings)
        z = meas(s);
        for f = 1:height(filters)
            if ~has_model(p, f)
                continue
            end
            if filters.method(f) == "None"
                ctrl = controller_settings(p);
            else
                ctrl = controller_settings(p, Observer=true, ObserverMethod=filters.method(f), ...
                                           KalmanQScale=filters.q_scale(f), ModelKalmanSource=filters.source_model(f), ...
                                           LoadIdMethod=filters.load_id(f));
            end
            % measurement noise of the filters scaled by the sampling's (z.g: variance over the burst's)
            ctrl.R_meas(1:n + 2) = ctrl.R_meas(1:n + 2).*z.g(:);
            ctrl.mkf_r = ctrl.mkf_r.*sqrt(z.g(:));
            clear control_task
            X = zeros(numel(d.tk), n + 3);
            for k = 1:numel(d.tk)
                [~, ~, x_est] = control_task(d.d_cmd(k)*ones(n, 1), zeros(n, 1), z.LV(k), z.HV(k), ...
                                             z.IL(k, :).', pwm_mode, 0, p.T, ctrl);
                X(k, :) = x_est.';
            end
            % currents in the control direction, as the logged IL (boost: LV -> switch node)
            e.IL1 = X(:, 1);  e.V_LV = X(:, n + 1);  e.V_HV = X(:, n + 2);
            est.(src){s, f} = e;
            refs = "PWM period";                    % references: d.true, and d.true_rf (variac)
            if isfield(d, 'true_rf'), refs = [refs, "360 Hz ripple"]; end %#ok<AGROW>
            for ref = refs
                x_true = d.true;
                if ref ~= "PWM period", x_true = d.true_rf; end
                for sig = ["IL1", "V_LV", "V_HV"]
                    m = filter_metrics(d.tk, e.(sig), x_true.(sig), d.t_steps, p.duty_profile.t_ramp);
                    key = table(src, samplings.name(s), filters.name(f), sig, ref, ...
                                'VariableNames', ["source", "sampling", "filter", "signal", "average_over"]);
                    steps = [steps; [repmat(key, height(m), 1), m]]; %#ok<AGROW>
                    rows = [rows; [key, varfun(@(x) mean(x, 'omitnan'), m(:, 2:end), 'OutputFormat', 'table')]]; %#ok<AGROW>
                end
            end
        end
    end
end
rows.Properties.VariableNames(6:end) = ["bias", "noise_std", "step_rmse", "delay_ms"];
disp(rows(rows.signal == "IL1", :));
writetable(rows, fullfile(results_dir, "metrics.csv"));
writetable(steps, fullfile(results_dir, "metrics_steps.csv"));

%% Plots: one figure per source, signal and sampling (3x1): the estimates over the staircase, their
% error against the reference (y_dc; with the variac only its 360 Hz average, the quantity the
% filters should give) and the ramp 0.6 -> 0.7
colors = lines(height(filters));
sigs = ["IL1", "V_LV", "V_HV"];
labels = ["I_{L1} [A]", "V_{LV} [V]", "V_{HV} [V]"];
for src = sources
    d = data.(src);  p = d.p;
    x_ref = d.true;  ref_name = "true (PWM-period average, y_{dc})";
    if isfield(d, 'true_rf'), x_ref = d.true_rf;  ref_name = "true (y_{dc} averaged over the 360 Hz ripple)"; end
    t_s = d.t_steps(4);                             % the change 0.6 -> 0.7
    zoom = [t_s - 5e-3, t_s + p.duty_profile.t_ramp + 20e-3];
    for s = 1:height(samplings)
        for r = 1:numel(sigs)
            sig = sigs(r);
            fig = figure('Name', "Filters - " + src + " - " + sig + " - " + samplings.name(s), 'Position', [50 50 1100 950]);
            tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact');
            title(tl, {sprintf("%s, source %s (V_{LV} %.1f V), R_{load} %g \\Omega, open loop, %s", conv, src, ...
                       p.V_LV, p.R_load, strrep(d.plant, "_", "\_")), ...
                       sprintf("f_{ctrl} = %g kHz, ADC noise %g counts per reading, sampling: %s", ...
                       p.f_ctrl/1e3, p.adc_noise_counts, samplings.name(s))});
            for w = 1:3                             % top: staircase; middle: error; bottom: the ramp
                ax = nexttile(tl, w); hold(ax, 'on'); grid(ax, 'on');
                err = w == 2;
                if ~err
                    plot(ax, 1e3*d.tk, x_ref.(sig), 'k', 'LineWidth', 1.5, 'DisplayName', ref_name);
                end
                for f = find(arrayfun(@(f) has_model(p, f), 1:height(filters)))
                    stairs(ax, 1e3*d.tk, est.(src){s, f}.(sig) - err*x_ref.(sig), 'Color', colors(f, :), ...
                           'LineWidth', 1, 'DisplayName', filters.name(f));
                end
                ylabel(ax, labels(r));
                switch w
                    case 1
                        xlim(ax, [0, 1e3*p.t_end]);
                        title(ax, sprintf("Duty %.1f \\rightarrow %.1f \\rightarrow %.1f, ramps of %g ms", p.duty_profile.d(1), ...
                              max(p.duty_profile.d), p.duty_profile.d(end), 1e3*p.duty_profile.t_ramp));
                        lg = legend(ax, 'Orientation', 'horizontal');  lg.Layout.Tile = 'south';
                    case 2
                        xlim(ax, [0, 1e3*p.t_end]);  ylabel(ax, "error [" + extractBetween(labels(r), "[", "]") + "]");
                        title(ax, "Estimate - " + extractBetween(ref_name, "(", ")"));
                    case 3
                        xlim(ax, 1e3*zoom);  title(ax, 'Ramp 0.6 \rightarrow 0.7');
                end
            end
            xlabel(tl, 't [ms]');
            exportgraphics(fig, fullfile(results_dir, "filters_" + run_name(p) + "_" + sig + "_" + samplings.tag(s) + ".png"), 'Resolution', 110);
            close(fig);
        end
    end
end
fprintf("Results saved to %s\n", results_dir);

%% Local functions
function d = adc_run(p, plant)
%ADC_RUN Open-loop run: the instantaneous waveforms (the ADC samples are made from them,
%   adc_sample) and the true averages at the control instants.
    p.expint_dense_pts = 30;                       % ripple rebuilt over the whole run: 30 points per period
    res = simulate_converter(p, Plant=plant, LogWindows=[0 p.t_end]);
    Ts = p.T_ctrl;
    tk = (0:Ts:p.t_end - Ts).';
    d.p = p;  d.plant = plant;  d.tk = tk;
    d.wave = struct('t', res.win.t, 'IL', res.win.IL, 'V_LV', res.win.V_LV, 'V_HV', res.win.V_HV);
    d.d_cmd = p.duty_profile.d(discretize(tk, [p.duty_profile.t; Inf]), 1);   % duty latched at each update
    d.t_steps = arrayfun(@(t) tk(find(tk > t, 1)), p.duty_profile.t_changes);  % first update after each change start
    % true PWM-period averages (centred: window [tk - T/2, tk + T/2]) at the sample instants:
    % the GSSAM's averaged states (order 0: the average over the last period); the source-side
    % voltage of a side circuit is logged per GSSAM step, averaged over the period here
    tc = tk + p.T/2;
    d.true.IL1 = interp1(res.t_dc, res.IL_avg(:, 1), tc);
    d.true.V_HV = interp1(res.t_dc, res.V_HV_avg, tc);
    d.true.V_LV = period_average(res.t_dc, res.V_LV_avg, p.T, tc);
    if p.lv_circuit == "Variac"
        % variac (bench case): the rectifier's 6*f ripple is in the averaged model too, and the
        % controller does not act on it: a second reference, the averaged model averaged again
        % over one ripple period, centred on the sample (the filter's job is to remove that ripple)
        % (d.true_rf; the metrics are given against both references)
        T_r = 1/(6*p.components.variac.f);
        d.true_rf.IL1 = period_average(res.t_dc, res.IL_avg(:, 1), T_r, tc + T_r/2);
        d.true_rf.V_HV = period_average(res.t_dc, res.V_HV_avg, T_r, tc + T_r/2);
        d.true_rf.V_LV = period_average(res.t_dc, res.V_LV_avg, T_r, tc + T_r/2);
    end
end

function meas = adc_sample(d, samplings)
%ADC_SAMPLE The controller's measurements at the control instants d.tk, one set per ADC sampling.
%   The instantaneous waveforms d.wave (switching ripple included) go through the sensor RC
%   (cutoff p.f_sensor, discrete at the waveform's step T/30, as sensor_noise) and each ADC
%   reading adds the noise of one reading (p.var_*; readings independent, fixed seed per source;
%   noise drawn once per rate). Rate 0, burst: p.adc_samples readings at the
%   control instant, averaged (adc.c adc_read_avg; back-to-back, much shorter than a PWM period).
%   Rate > 0, DMA: IL1..ILn, V_LV and V_HV converted in turn, channel c at (c - 1)/(n_ch rate) after
%   the PWM period start (the scan assumed started with phase U's period), every 1/rate, over the
%   control period before the instant (M = rate*T_ctrl readings per channel), reduced to their mean.
%   meas(s).IL (N x n, as measured), .LV, .HV, and .g = the variance of [IL (n); V_LV; V_HV]
%   over the burst's (the filters' measurement noise is scaled by it).
    p = d.p;  n = p.n_phases;  Ts = p.T_ctrl;  tk = d.tk;  N = numel(tk);
    w = d.wave;
    U = [w.IL, w.V_LV(:), w.V_HV(:)];                  % [IL (n), V_LV, V_HV]
    sd = sqrt([p.var_IL*ones(1, n), p.var_LV, p.var_HV]);   % noise of one reading
    % sensor RC; the run starts in the periodic steady state: its first period, repeated
    % before t = 0 (K periods, > the first block + 5 time constants), sets the filter's state
    dt = w.t(2) - w.t(1);
    first = w.t < p.T - dt/2;
    K = ceil((Ts + 5/(2*pi*p.f_sensor))/p.T);
    t_ext = [reshape(w.t(first) + p.T*(-K:-1), [], 1); w.t];
    a = exp(-2*pi*p.f_sensor*dt);
    Y = filter(1 - a, [1, -a], [repmat(U(first, :), K, 1); U], a*U(1, :));
    rng(0, 'twister');
    burst = interp1(t_ext, Y, tk) + sd.*squeeze(mean(randn(N, n + 2, p.adc_samples), 3));
    chans = 1:n + 2;                                    % DMA: IL1..ILn, V_LV, V_HV
    rates = unique(samplings.rate(samplings.rate > 0)).';
    S = cell(numel(rates), numel(chans));               % readings (N x M)
    for i = 1:numel(rates)
        M = round(rates(i)*Ts);
        for c = 1:numel(chans)
            t_rel = -Ts + (0:M - 1)/rates(i) + (c - 1)/(numel(chans)*rates(i));   % reading times - tk
            S{i, c} = interp1(t_ext, Y(:, chans(c)), tk + t_rel) + sd(chans(c))*randn(N, M);
        end
    end
    meas = struct('IL', {}, 'LV', {}, 'HV', {}, 'g', {});
    for s = 1:height(samplings)
        z = burst;  g = ones(1, n + 2);
        if samplings.rate(s) > 0
            i = find(rates == samplings.rate(s));
            for c = 1:numel(chans)
                z(:, chans(c)) = mean(S{i, c}, 2);
                g(chans(c)) = p.adc_samples/size(S{i, c}, 2);   % variance of the mean of M readings over the burst's
            end
        end
        meas(s) = struct('IL', z(:, 1:n), 'LV', z(:, n + 1), 'HV', z(:, n + 2), 'g', g);
    end
end

function m = filter_metrics(tk, x, x_true, t_steps, t_ramp)
%FILTER_METRICS Per duty change: noise before it, error during and after it, delay of the estimate.
    e = x - x_true;
    k = numel(t_steps);
    t_step = t_steps(:);  bias = nan(k, 1);  noise_std = nan(k, 1);  step_rmse = nan(k, 1);  delay_ms = nan(k, 1);
    for j = 1:k
        ts = t_steps(j);
        pre = tk >= ts - 0.01 & tk < ts;
        stp = tk >= ts & tk < ts + t_ramp + 0.01;
        bias(j) = mean(e(pre), 'omitnan');
        noise_std(j) = std(e(pre), 'omitnan');
        step_rmse(j) = sqrt(mean(e(stp).^2, 'omitnan'));
        % delay: 63 % of the step of the true average (5 ms before the step -> 5 ms before the next)
        nxt = tk(end) + tk(2) - tk(1);
        if j < k, nxt = t_steps(j + 1); end
        before = mean(x_true(tk >= ts - 0.005 & tk < ts));
        after = mean(x_true(tk >= nxt - 0.005 & tk < nxt));
        lvl = before + 0.63*(after - before);
        cross = @(y) tk(find(tk >= ts & tk < nxt & sign(after - before)*(y - lvl) >= 0, 1));
        tt = cross(x_true);  te = cross(x);
        if ~isempty(tt) && ~isempty(te) && abs(after - before) > 10*noise_std(j)
            delay_ms(j) = 1e3*(te - tt);
        end
    end
    m = table(t_step, bias, noise_std, step_rmse, delay_ms);
end
