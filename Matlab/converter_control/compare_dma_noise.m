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

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "dma_noise_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);
S = load(load_data, 'data');
d0 = S.data.("r" + f_ctrl/1e3 + "kHz").(src);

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
                                                    z.IL(k, :).', pwm_mode, 0, p.T, ctrl);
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

colors = get(groot, 'defaultAxesColorOrder');
fig = figure('Name', "Burst vs DMA vs ADC noise", 'Position', [50 50 1500 450], 'Visible', 'off');
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
title(tl, sprintf("%s, KF + load ID, f_{ctrl} = %g kHz: mean \\pm std over %d noise seeds", src, f_ctrl/1e3, numel(seeds)));
panels = ["IL1", "step_rmse", "I_{L1} step error [A]"; "IL1", "rms_run", "I_{L1} RMS error over the run [A]"; ...
          "V_HV", "rms_run", "V_{HV} RMS error over the run [V]"];
for j = 1:size(panels, 1)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for s = 1:height(samplings)
        g = G(G.signal == panels(j, 1) & G.sampling == samplings.name(s), :);
        g = sortrows(g, "counts");
        dx = (s - 1.5)*0.25;                        % side by side, so the error bars do not overlap
        errorbar(ax, g.counts + dx, g.("mean_" + panels(j, 2)), g.("std_" + panels(j, 2)), '-o', ...
                 'Color', colors(s, :), 'LineWidth', 1.2, 'DisplayName', samplings.name(s));
    end
    xticks(ax, counts);  xlabel(ax, "ADC noise of one reading [counts]");  ylabel(ax, panels(j, 3));
    if j == 1, legend(ax, 'Location', 'northwest'); end
end
exportgraphics(fig, fullfile(results_dir, "dma_noise.png"), 'Resolution', 110);
close(fig);
fprintf("Results: %s\n", results_dir);
