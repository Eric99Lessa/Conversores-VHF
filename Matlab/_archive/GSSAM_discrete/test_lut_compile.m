%% Does the compile time of the lookup-table variant grow with the table size?
% Same GSSAM order, same model, only the duty grid of the table changes.
% If compile time grows with the number of grid points (table size) alone,
% the table passed as a block parameter is what makes the compile slow.
% Each size runs twice: the second run shows the compile once the model
% has already been compiled with a table of that size.

clear; clc;
setup_paths;

order = 5;
grid_points = [102 400 800];    % 102 = default for order 5; 800 ~ size of the order-10 table
p = gssam_params();

rows = cell(numel(grid_points), 1);
for g = 1:numel(grid_points)
    q = p;
    q.lut_min_points = grid_points(g);          % gssam_lut_grid uses max(min_points, 20*order + 2)
    n = (2*order + 1)*(q.n_phases + 1);
    table_mb = 8*n*(n + 3)*grid_points(g)/1e6;  % A_d (n x n) + B_d (n x 3) per point, doubles
    fprintf("[%d/%d] order %d, %d grid points, table %.1f MB\n", g, numel(grid_points), order, grid_points(g), table_mb);
    r1 = simulate_gssam_discrete(order, q, Matrices="lut");
    r2 = simulate_gssam_discrete(order, q, Matrices="lut");
    rows{g} = {grid_points(g), table_mb, r1.prep_time, r1.init_time, r2.init_time, r1.exec_time, r2.exec_time};
end

res = cell2table(vertcat(rows{:}), 'VariableNames', ["grid_points", "table_MB", "table_build_s", ...
    "compile_run1_s", "compile_run2_s", "exec_run1_s", "exec_run2_s"]);
fprintf("\nOrder %d, lookup-table variant, numeric A(d). Compile = Simulink initialization time.\n\n", order);
disp(res);

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
save(fullfile(results_dir, "lut_compile_order" + order + "_" + ...
     string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat"), 'res', 'p', 'order');
