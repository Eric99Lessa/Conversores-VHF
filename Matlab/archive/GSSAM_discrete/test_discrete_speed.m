%% Where does the discrete GSSAM spend its time? (one order)
% 1. MATLAB timings (timeit) of the pieces of one duty update:
%    A(d) symbolic (gssam_ss) vs numeric (gssam_matrices), zoh_discretize
%    (expm), the full update, the lookup-table interpolation, and building
%    the table with each source.
% 2. simulink/GSSAM_sim_discrete.slx with {symbolic, numeric} x {exact, lut},
%    each run twice (the second run shows the cost without first compile).
%    Per-update cost inside Simulink is compared with the same work in MATLAB,
%    the difference being the Simulink <-> MATLAB (extrinsic) overhead.
% 3. Agreement between the runs (max difference of the states).
% Only the GSSAM is simulated (no switching model).

clear; clc;
setup_paths;

order = 5;                      % order to measure (3 and 5 measured so far)
p = gssam_params();

%% 1. MATLAB timings
fprintf("[1/3] MATLAB timings, order %d\n", order);
build_gssam(order, p, Verbose=false);
use_gssam_order(order, p);
d = 0.5*ones(p.n_phases, 1);
gp_num = gssam_block_params(p, order, "numeric");
gp_sym = gssam_block_params(p, order, "symbolic");
[A, B] = gssam_matrices(d, order, p);
dlut_tmp = build_gssam_dlut(order, p);                     % for the interpolation timing

t.A_symbolic   = timeit(@() gssam_ss(d, p.L, p.C, p.R_L, p.R_load, p.T), 2);
t.A_numeric    = timeit(@() gssam_matrices(d, order, p), 2);
t.expm         = timeit(@() zoh_discretize(A, B, p.T), 2);
t.update_sym   = timeit(@() gssam_discrete_matrices(d, gp_sym), 2);
t.update_num   = timeit(@() gssam_discrete_matrices(d, gp_num), 2);
t.lut_interp   = timeit(@() gssam_dlut_eval(d, dlut_tmp), 2);
tic; build_gssam_dlut(order, p, Source="symbolic"); t.table_sym = toc;
tic; build_gssam_dlut(order, p, Source="numeric");  t.table_num = toc;
fprintf("  A(d) symbolic %.3f ms | A(d) numeric %.3f ms | expm (zoh) %.3f ms\n", 1e3*[t.A_symbolic, t.A_numeric, t.expm]);
fprintf("  full update: symbolic %.3f ms, numeric %.3f ms | table interpolation %.3f ms\n", 1e3*[t.update_sym, t.update_num, t.lut_interp]);
fprintf("  build table (%d points): symbolic %.2f s, numeric %.2f s\n", numel(dlut_tmp.d_grid), t.table_sym, t.table_num);

%% 2. Simulink runs
fprintf("\n[2/3] Simulink runs (%.2f s simulated, duty updated at %.0f Hz)\n", p.t_end, p.f_ctrl);
n_updates = round(p.t_end/p.T_ctrl);
cases = combinations(["symbolic", "numeric"], ["exact", "lut"]);
cases.Properties.VariableNames = ["source", "matrices"];
runs = cell(height(cases), 1);
rows = cell(height(cases), 1);
for c = 1:height(cases)
    fprintf(" case %d/%d: %s A(d), %s matrices\n", c, height(cases), cases.source(c), cases.matrices(c));
    r1 = simulate_gssam_discrete(order, p, Matrices=cases.matrices(c), Source=cases.source(c));
    r2 = simulate_gssam_discrete(order, p, Matrices=cases.matrices(c), Source=cases.source(c));
    runs{c} = r2;
    if cases.matrices(c) == "exact"
        t_matlab = n_updates*ifelse(cases.source(c) == "numeric", t.update_num, t.update_sym);
    else
        t_matlab = n_updates*t.lut_interp;
    end
    rows{c} = {cases.source(c), cases.matrices(c), r1.sim_time + r1.prep_time, r2.prep_time, r2.init_time, ...
               r2.exec_time, r2.prep_time + r2.sim_time, 1e3*r2.exec_time/n_updates, t_matlab};
end
perf = cell2table(vertcat(rows{:}), 'VariableNames', ["source", "matrices", "first_run_total_s", ...
    "table_s", "compile_s", "exec_s", "total_s", "exec_per_update_ms", "same_work_in_matlab_s"]);

%% 3. Agreement
fprintf("\n[3/3] Agreement between runs\n");
ref = runs{1};
for c = 2:height(cases)
    dX = max(abs(runs{c}.X - ref.X), [], 'all')/max(abs(ref.X), [], 'all');
    fprintf("  %s/%s vs %s/%s: max state difference %.1e (relative to max state)\n", ...
            cases.source(c), cases.matrices(c), cases.source(1), cases.matrices(1), dX);
end

fprintf("\nOrder %d, %d duty updates. Times of the second run (model already compiled once).\n", order, n_updates);
fprintf("same_work_in_matlab_s: time of the matrix work alone in MATLAB; exec_s minus that is Simulink/extrinsic overhead.\n\n");
disp(perf);

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
save(fullfile(results_dir, sprintf("discrete_speed_order%d_%s.mat", order, ...
     string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')))), 'perf', 't', 'p', 'order');

function out = ifelse(cond, a, b)
    if cond, out = a; else, out = b; end
end
