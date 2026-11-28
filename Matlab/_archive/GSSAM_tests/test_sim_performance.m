%% GSSAM simulation performance: simulation mode x matrices x solver
% Compares, for one GSSAM order, the wall time of simulink/GSSAM_sim.slx with
%   - simulation mode: normal / accelerator / rapid-accelerator
%   - matrices:        exact (gssam_ss evaluated) / lut (interpolated tables)
%   - solver:          ode45 variable step / ode4 fixed step T/N
% Each case runs twice: the first run includes compiling/building, the
% second shows the cost once the model is built. Accuracy is measured against
% the exact solution of the GSSAM (gssam_exact_response, no ODE solver).

clear; clc; close all;
setup_paths;

p = gssam_params();
p.t_end = 0.5;                  % shorter test is enough to compare speed
p.t_step = 0.05 + p.T/2;        % mid-period (see gssam_params)
order = 3;
modes = ["normal", "accelerator", "rapid-accelerator"];
variants = ["exact", "lut"];
steps_per_period = [0, 50, 100];     % 0 = variable step (ode45)

build_gssam(order, p);

% Reference: exact solution of the GSSAM in the final 5 periods
fprintf("Reference: exact solution (matrix exponential)\n");
t_cmp = linspace(p.t_end - 5*p.T, p.t_end, 2000).';
ref = gssam_exact_response(order, p, t_cmp);
[IL_ref, Vout_ref] = gssam_waveforms(ref, p, t_cmp);
ripple_ref = max(IL_ref(:, 1)) - min(IL_ref(:, 1));

cases = combinations(modes, variants, steps_per_period);
n_cases = height(cases);
rows = cell(n_cases, 1);
for c = 1:n_cases
    m = cases.modes(c); v = cases.variants(c); N = cases.steps_per_period(c);
    fprintf("\n[%d/%d] %s, %s matrices, %s\n", c, n_cases, m, v, ...
            string(ifelse(N == 0, "variable step", sprintf("fixed step T/%d", N))));
    try
        r1 = simulate_gssam(order, p, Matrices=v, SimulationMode=m, StepsPerPeriod=N);   % includes build
        r2 = simulate_gssam(order, p, Matrices=v, SimulationMode=m, StepsPerPeriod=N);   % already built
        [IL, Vout] = gssam_waveforms(r2, p, t_cmp);
        err_IL = 100*max(abs(IL(:, 1) - IL_ref(:, 1)))/ripple_ref;
        err_Vout = 1e3*max(abs(Vout - Vout_ref));
        rows{c} = {m, v, N, r1.sim_time, r2.init_time, r2.exec_time, r2.sim_time, numel(r2.t), err_IL, err_Vout, ""};
    catch e
        msg = regexprep(extractBefore(string(e.message) + newline, newline), '<[^>]*>', '');
        fprintf("    FAILED: %s\n", msg);
        rows{c} = {m, v, N, NaN, NaN, NaN, NaN, NaN, NaN, NaN, msg};
    end
end

perf = cell2table(vertcat(rows{:}), 'VariableNames', ...
    ["mode", "matrices", "steps_per_T", "first_run_s", "init_s", "exec_s", "total_s", ...
     "n_samples", "max_err_IL_pct_ripple", "max_err_Vout_mV", "error"]);
fprintf("\nOrder %d, %.2f s simulated. steps_per_T = 0 -> ode45 variable step.\n", order, p.t_end);
fprintf("first_run_s includes compile/build; init/exec/total are from the second run.\n");
fprintf("Errors vs the exact solution of the GSSAM, final %d periods.\n\n", 5);
disp(perf(:, 1:end-1));

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
if ~isfolder(results_dir), mkdir(results_dir); end
save(fullfile(results_dir, "sim_performance_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat"), 'perf', 'p', 'order');

function out = ifelse(cond, a, b)
    if cond, out = a; else, out = b; end
end
