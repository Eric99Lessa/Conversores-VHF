%% Validate gssam_matrices (numeric construction) against the symbolic GSSAM
% 1. Boost, 3 phases, NO: against the symbolic gssam_ss files of every
%    order already built (build_symbolic_gssam; order 1 is built if missing),
%    plus time per evaluation.
% 2. Every converter and switch mode, 2 and 3 phases, orders 1 and 2:
%    against interleavedConverterModel derived on the spot.
% Comparison at random duties, different in each phase. Error = relative
% Frobenius norm of the difference, max over the duties.

clear; clc;
rng(1);
n_duties = 20;
tol = 1e-10;

%% 1. Against the symbolic gssam_ss files
p = converter_params();
p.ESR = p.components.capacitor.ESR_nominal;   % the models run with ESR = 0; the ESR terms are checked at the
                                              %   nominal 21 mOhm (the references have it too)
fprintf("[1/2] Boost, %d phases, NO: numeric vs symbolic gssam_ss (build_symbolic_gssam)\n", p.n_phases);
gen_dir = fileparts(fileparts(build_symbolic_gssam(1, p)));   % builds order 1 if missing
listing = dir(fullfile(gen_dir, "order_*", "gssam_ss.m"));
res1 = table();
for f = listing.'
    N = sscanf(f.folder(find(f.folder == filesep, 1, 'last') + 1:end), 'order_%d');
    addpath(f.folder);                              % every order defines gssam_ss
    cleanup = onCleanup(@() rmpath(f.folder));
    errA = 0; errB = 0;
    for r = 1:n_duties
        d = 0.05 + 0.9*rand(p.n_phases, 1);
        [A_sym, B_sym] = gssam_ss(d, p.L, load_capacitance(p), p.R_L, p.R_load, p.T, 0, p.ESR);
        [A_num, B_num] = gssam_matrices(d, N, p);
        errA = max(errA, norm(A_num - A_sym, 'fro')/norm(A_sym, 'fro'));
        errB = max(errB, norm(B_num - B_sym, 'fro')/norm(B_sym, 'fro'));
    end
    d = 0.5*ones(p.n_phases, 1);
    t_sym = timeit(@() gssam_ss(d, p.L, load_capacitance(p), p.R_L, p.R_load, p.T, 0, p.ESR), 2);
    t_num = timeit(@() gssam_matrices(d, N, p), 2);
    clear cleanup
    ok = errA < tol && errB < tol;
    fprintf("  order %2d (%2d states): max rel. error A %.1e, B %.1e | %s | gssam_ss %8.2f ms, numeric %6.3f ms (%5.0fx)\n", ...
            N, size(A_sym, 1), errA, errB, string(ifelse(ok, "OK", "MISMATCH")), 1e3*t_sym, 1e3*t_num, t_sym/t_num);
    res1 = [res1; table(N, size(A_sym, 1), errA, errB, ok, 1e3*t_sym, 1e3*t_num, ...
        'VariableNames', ["order", "n_states", "err_A", "err_B", "ok", "t_gssam_ss_ms", "t_numeric_ms"])]; %#ok<AGROW>
end

%% 2. Against interleavedConverterModel (all converters and switch modes)
fprintf("\n[2/2] Other converters / switch modes: numeric vs interleavedConverterModel\n");
cases = combinations(["Boost", "Buck"], [0 1], [2 3], [1 2]);
cases.Properties.VariableNames = ["converter", "switch_mode", "n_phases", "order"];
res2 = cases;
res2.err_A = nan(height(cases), 1); res2.err_B = res2.err_A; res2.ok = false(height(cases), 1);
syms VD I_load L R_L R_load T R_ESR real
for c = 1:height(cases)
    q = p;
    q.converter = cases.converter(c); q.switch_mode = cases.switch_mode(c);   % the model's flow
    sides = ["DC", "Resistor"];                       % source on LV (Boost flow) or on HV
    [q.lv_circuit, q.hv_circuit] = deal(sides(1 + (q.converter == "Buck")), sides(2 - (q.converter == "Buck")));
    [source_side, load_side] = bus_sides(q);          % symbols of interleavedConverterModel
    q.("V_" + source_side) = 12;
    V_src = sym("V_" + source_side, 'real');  C = sym("C_" + load_side, 'real');
    q.n_phases = cases.n_phases(c);   N = cases.order(c);
    X_dot = interleavedConverterModel(q.n_phases, N, q.converter, q.switch_mode, true, true);
    n_states = (2*N + 1)*(q.n_phases + 1);
    X = sym('X', [n_states 1]);  dsym = sym('d', [q.n_phases 1]);
    A_s = jacobian(X_dot, X);  B_s = jacobian(X_dot, [V_src; VD; I_load]);
    errA = 0; errB = 0;
    for r = 1:5
        d = 0.05 + 0.9*rand(q.n_phases, 1);
        vals = [d; q.L; load_capacitance(q); q.R_L; q.R_load; q.T; q.ESR];
        A_sym = double(subs(A_s, [dsym; L; C; R_L; R_load; T; R_ESR], vals));
        B_sym = double(subs(B_s, [dsym; L; C; R_L; R_load; T; R_ESR], vals));
        [A_num, B_num] = gssam_matrices(d, N, q);
        errA = max(errA, norm(A_num - A_sym, 'fro')/norm(A_sym, 'fro'));
        errB = max(errB, norm(B_num - B_sym, 'fro')/norm(B_sym, 'fro'));
    end
    res2.err_A(c) = errA; res2.err_B(c) = errB; res2.ok(c) = errA < tol && errB < tol;
    fprintf("  [%2d/%d] %-9s %s, %d phases, order %d: error A %.1e, B %.1e | %s\n", c, height(cases), ...
            q.converter, string(ifelse(q.switch_mode == 0, "NO", "NC")), q.n_phases, N, errA, errB, ...
            string(ifelse(res2.ok(c), "OK", "MISMATCH")));
end

fprintf("\nSummary: %d/%d symbolic orders match, %d/%d other cases match (tolerance %.0e)\n", ...
        sum(res1.ok), height(res1), sum(res2.ok), height(res2), tol);

function out = ifelse(cond, a, b)
    if cond, out = a; else, out = b; end
end
