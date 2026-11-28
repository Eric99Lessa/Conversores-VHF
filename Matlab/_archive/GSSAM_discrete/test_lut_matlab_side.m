%% Lookup table inside Simulink (block parameter) vs kept on the MATLAB side
% For each variant, runs order 5 -> order 1 -> order 5 (order 5 with a large
% table, about the size of the order-10 one). Switching to order 1 changes
% every matrix size, so the second order-5 run shows whether the
% first-run compile cost comes back. Both variants use the same table and
% interpolation, so their results must match.

clear; clc;
setup_paths;

big_grid = 800;                 % order-5 table of 13 MB (~ order-10 size)
p = gssam_params();
sequence = [5 1 5];
variants = ["lut", "lut_matlab"];

rows = {};
runs = struct();
k = 0;
for v = variants
    for s = 1:numel(sequence)
        order = sequence(s);
        q = p;
        if order == 5, q.lut_min_points = big_grid; end
        k = k + 1;
        fprintf("[%d/%d] %s, order %d\n", k, numel(variants)*numel(sequence), v, order);
        r = simulate_gssam_discrete(order, q, Matrices=v);
        rows(end + 1, :) = {v, s, order, numel(gssam_lut_grid(order, q)), r.prep_time, ...
                            r.init_time, r.exec_time, r.prep_time + r.sim_time}; %#ok<SAGROW>
        if s == numel(sequence), runs.(v) = r; end
    end
end

res = cell2table(rows, 'VariableNames', ["matrices", "run", "order", "grid_points", ...
    "table_build_s", "compile_s", "exec_s", "total_s"]);
fprintf("\nlut: table as Simulink block parameter | lut_matlab: table kept in MATLAB, block calls it\n\n");
disp(res);

dX = max(abs(runs.lut_matlab.X - runs.lut.X), [], 'all')/max(abs(runs.lut.X), [], 'all');
fprintf("Order 5, lut_matlab vs lut: max state difference %.1e (relative)\n", dX);

results_dir = fullfile(fileparts(mfilename('fullpath')), "results");
save(fullfile(results_dir, "lut_matlab_side_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + ".mat"), 'res', 'p');
