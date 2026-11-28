%% Discrete GSSAM with one step per duty update and decimated logging
% Checks, for one order:
%   - speed of the exact and lut_matlab variants (two runs each)
%   - accuracy of gssam_discrete_states (values between saved samples) against
%     the exact solution gssam_exact_response, at random instants after the
%     duty step and in the waveform windows used by the study
%   - before the duty step the states must stay at the initial steady state
% Only the GSSAM is simulated (no switching model).

clear; clc;
setup_paths;

order = 5;
p = gssam_params();
t_upd = ceil(p.t_step/p.T_ctrl)*p.T_ctrl;           % instant the new duty is applied

rng(2);
t_rand = sort(t_upd + (p.t_end - t_upd)*rand(300, 1));        % between saved samples
t_win = [linspace(t_upd, t_upd + p.T, 200), linspace(p.t_end - p.T, p.t_end, 200)].';
t_before = linspace(0, t_upd - 1e-6, 100).';

fprintf("Exact solution (reference), order %d\n", order);
ref_rand = gssam_exact_response(order, p, t_rand);
ref_win = gssam_exact_response(order, p, t_win);
[A0, B0] = gssam_matrices(p.d0*ones(p.n_phases, 1), order, p);
x0 = -A0\(B0*[p.Vin; p.VD; 0]);

variants = ["exact", "lut_matlab"];
rows = cell(numel(variants), 1);
for v = 1:numel(variants)
    fprintf("\n[%d/%d] %s\n", v, numel(variants), variants(v));
    r1 = simulate_gssam_discrete(order, p, Matrices=variants(v));
    r = simulate_gssam_discrete(order, p, Matrices=variants(v));
    tic;
    X_rand = gssam_discrete_states(r, p, t_rand);
    X_win = gssam_discrete_states(r, p, t_win);
    X_before = gssam_discrete_states(r, p, t_before);
    t_rebuild = toc;
    scale = max(abs(ref_rand.X), [], 'all');
    err_rand = max(abs(X_rand - ref_rand.X), [], 'all')/scale;
    err_win = max(abs(X_win - ref_win.X), [], 'all')/scale;
    err_before = max(abs(X_before - x0.'), [], 'all')/scale;
    fprintf("  saved samples: %d (every %g ms) | rebuilding %d instants: %.2f s\n", numel(r.t), ...
            1e3*(r.t(2) - r.t(1)), numel(t_rand) + numel(t_win) + numel(t_before), t_rebuild);
    fprintf("  max error vs exact solution (relative to max state): random %.1e, windows %.1e, before step %.1e\n", ...
            err_rand, err_win, err_before);
    rows{v} = {variants(v), r1.prep_time + r1.sim_time, r.prep_time, r.init_time, r.exec_time, ...
               r.prep_time + r.sim_time, numel(r.t), err_rand, err_win, err_before};
end

res = cell2table(vertcat(rows{:}), 'VariableNames', ["matrices", "first_run_total_s", "table_s", ...
    "compile_s", "exec_s", "total_s", "saved_samples", "err_random", "err_windows", "err_before_step"]);
fprintf("\nOrder %d, %.2f s simulated, step T_ctrl = %g ms, states saved every %d steps.\n\n", ...
        order, p.t_end, 1e3*p.T_ctrl, p.log_decimation);
disp(res);

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
save(fullfile(results_dir, "discrete_step_order" + order + "_" + ...
     string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat"), 'res', 'p', 'order');
