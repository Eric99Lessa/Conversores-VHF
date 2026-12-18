%% Burst vs DMA against the ADC noise level, over several noise seeds (user, 2026-12-08)
% Is the burst's lead over the DMA block (filters_20261208_231744) real and does it hold at other noise
% levels? (p.adc_noise_counts = 12 is a placeholder.) DMA: the block mean only (user, 2026-12-08: at
% 40 kHz the DMA reads each channel twice per PWM period, always at the same phases, too few points
% to fit a line or parabola to the block meaningfully). One case: generator, KF + load ID, 1 kHz (the
% firmware's rate), offline on the observer study's data.mat. Per noise level (std of one reading,
% in ADC counts) and seed, the burst and the DMA mean; the KF's measurement noise follows the level (p.var_*).
% Output (results/dma_noise_<timestamp>/): metrics.csv (per counts, seed, sampling, signal) and
% dma_noise.png: mean +- std over the seeds of the IL1 step error, the IL1 and V_HV whole-run RMS.

clear; clc; close all;

%% Settings
load_data = fullfile(fileparts(mfilename('fullpath')), "results", "filters_20261208_231744", "data.mat");
src = "Generator";
f_ctrl = 1e3;
counts = [3, 12, 24];       % [counts] std of one ADC reading
seeds = 0:4;
samplings = table(["burst"; "DMA mean"], [0; 40e3], ["burst"; "mean"], 'VariableNames', ["name", "rate", "tag"]);
sigs = ["IL1", "V_LV", "V_HV", "I_load"];

docs = false;               % true: copy the figure to the observers page (obs_dma_noise.png)

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "dma_noise_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);
S = load(load_data, 'data');
d0 = S.data.("r" + f_ctrl/1e3 + "kHz").(src);
% runs saved before the controller's model had the IGBT / diode drops (p.VI, 2026-12-15): without them, as published
if ~isfield(d0.p, 'VI'), [d0.p.VI, d0.p.R_closed, d0.p.R_open] = deal(0); end

%% Runs
rows = table();
for c = counts
    d = d0;  p = d.p;  n = p.n_phases;
    k2 = (c/p.adc_noise_counts)^2;                  % variances scale with the counts squared
    p.var_IL = p.var_IL*k2;  p.var_LV = p.var_LV*k2;  p.var_HV = p.var_HV*k2;  p.adc_noise_counts = c;
    d.p = p;
    pwm_mode = converter_mode(p).pwm_mode;
    for seed = seeds
        meas = filter_adc_sample(d, samplings, seed);
        for s = 1:height(samplings)
            z = meas(s);
            ctrl = controller_settings(p, Observer=true, ObserverMethod="ModelKalman", ModelKalmanLoad="LoadId", ...
                                       ModelKalmanSource="RandomWalk", LoadIdMethod="Kalman");
            ctrl.R_meas(1:n + 2) = ctrl.R_meas(1:n + 2).*z.g(:);
            ctrl.mkf_r = ctrl.mkf_r.*sqrt(z.g(:));
            clear control_task
            N = numel(d.tk);
            X = zeros(N, n + 3);  TH = zeros(N, 2);
            for k = 1:N
                [~, ~, x_est, ~, th] = control_task(d.d_cmd(k)*ones(n, 1), zeros(n, 1), z.LV(k), z.HV(k), ...
                                                    z.IL(k, :).', pwm_mode, ctrl);
                X(k, :) = x_est.';  TH(k, :) = th.';
            end
            e = struct('IL1', X(:, 1), 'V_LV', X(:, n + 1), 'V_HV', X(:, n + 2), 'I_load', TH(:, 1).*X(:, n + 2) + TH(:, 2));
            for sig = sigs
                m = filter_metrics(d.tk, e.(sig), d.true.(sig), d.t_steps, p.duty_profile.t_ramp, false);
                ise_norm = mean((e.(sig) - d.true.(sig)).^2, 'omitnan');
                key = table(c, seed, samplings.name(s), sig, 'VariableNames', ["counts", "seed", "sampling", "signal"]);
                rows = [rows; [key, varfun(@(x) mean(x, 'omitnan'), m(:, 2:end), 'OutputFormat', 'table'), ...
                               table(ise_norm, sqrt(ise_norm))]]; %#ok<AGROW>
            end
        end
        fprintf("counts %d, seed %d done\n", c, seed);
    end
end
rows.Properties.VariableNames(5:end) = ["bias", "noise_std", "step_rmse", "delay_ms", "ise_norm", "rms_run"];
writetable(rows, fullfile(results_dir, "metrics.csv"));

%% Summary: mean and std over the seeds
G = groupsummary(rows, ["counts", "sampling", "signal"], ["mean", "std"], ["step_rmse", "rms_run", "noise_std"]);
disp(G(G.signal == "IL1" | G.signal == "V_HV", ["counts", "sampling", "signal", "mean_step_rmse", "std_step_rmse", "mean_rms_run", "std_rms_run"]));

[f, tl] = new_figure(1, 3, Size=[1300 420], Title=sprintf("%s, KF + load ID, f_{ctrl} = %g kHz: mean \\pm std over %d noise seeds", ...
                                                          src, f_ctrl/1e3, numel(seeds)));
panels = ["IL1", "step_rmse", "i_{L1} step error (A)"; "IL1", "rms_run", "i_{L1} RMS error, whole run (A)"; ...
          "V_HV", "rms_run", "V_{HV} RMS error, whole run (V)"];
for j = 1:size(panels, 1)
    L = cell(0, 6);
    for s = 1:height(samplings)
        g = sortrows(G(G.signal == panels(j, 1) & G.sampling == samplings.name(s), :), "counts");
        L(s, :) = {g.counts, g.("mean_" + panels(j, 2)), samplings.name(s), "", "o-", g.("std_" + panels(j, 2))};
    end
    leg = "none";
    if j == 1, leg = "northwest"; end
    ax = nexttile(tl);
    plot_signals(ax, L, XLabel="ADC noise of one reading (counts)", YLabel=panels(j, 3), XLim=[0, max(counts) + 3], Legend=leg);
    xticks(ax, counts);
end
img = "";
if docs, img = fullfile(fileparts(mfilename('fullpath')), "..", "observers", "docs", "img", "obs_dma_noise.png"); end
save_figure(f, fullfile(results_dir, "dma_noise.png"), Copy=img);
fprintf("Results: %s\n", results_dir);
