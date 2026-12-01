function info = build_gssam(order, p, options)
%BUILD_GSSAM Derive the GSSAM of a given approximation order and generate gssam_ss.m.
%   info = BUILD_GSSAM(order, p) derives the symbolic GSSAM with
%   interleavedConverterModel and writes it as a numeric function
%
%       [A, B] = gssam_ss(d, L, C, R_L, R_load, T, t_delay)   x_dot = A*x + B*[V_src; VD; I_load]
%
%   C is the load-side bus capacitance (load_capacitance(p): C_HV in the boost,
%   C_LV in the buck) and V_src the source-side bus voltage (source_voltage(p):
%   V_LV in the boost, V_HV in the buck), see bus_sides.
%   R_L may be [R_L, R_closed, R_open] (inductor + device on-resistances, numeric files only).
%   t_delay [s]: gate-driver delay, every pulse starts t_delay later (numeric files only; the
%   symbolic file accepts it and ignores it). A file written before t_delay existed is rebuilt.
%
%   to gssam/generated/<circuit>/order_<order>/gssam_ss.m. The file is reused
%   if it already exists (Force=true rebuilds it; Verbose=false hides the
%   "using existing model" message).
%
%   Source="numeric" (default) writes a short gssam_ss.m that calls
%   gssam_matrices (numerical harmonic balance, equal to the symbolic model to
%   rounding error, see test_gssam_matrices): built instantly at any order.
%   Source="symbolic" derives the model with interleavedConverterModel and
%   writes the expressions (minutes at order 10, much longer above).
%   Either way the existing file of an order is reused unless Force=true.
%
%   info has fields: order, n_states, n_basis, file, X_dot (symbolic, only when built).

    arguments
        order (1,1) double {mustBeInteger, mustBeNonnegative}
        p (1,1) struct
        options.Force (1,1) logical = false
        options.Verbose (1,1) logical = true    % print "using existing model"
        options.Source (1,1) string {mustBeMember(options.Source, ["numeric", "symbolic"])} = "numeric"
    end

    out_dir = use_gssam_order(order, p, AddToPath=false);
    file = fullfile(out_dir, "gssam_ss.m");

    info.order = order;
    info.n_basis = 1 + 2*order;
    info.n_states = info.n_basis*(p.n_phases + 1);
    info.file = file;

    if isfile(file) && ~options.Force && contains(fileread(file), "t_delay")
        if options.Verbose
            fprintf("  GSSAM order %d (%d states): using existing model\n", order, info.n_states);
        end
        return
    end
    if ~isfolder(out_dir)
        mkdir(out_dir);
    end

    if options.Source == "numeric"
        write_numeric(file, order, p);
        fprintf("  GSSAM order %d (%d states): wrote %s (numeric, gssam_matrices)\n", order, info.n_states, file);
        return
    end

    fprintf("  GSSAM order %d (%d states): deriving symbolic model (%s, %d phases)...\n", ...
            order, info.n_states, p.converter, p.n_phases);
    t_build = tic;
    X_dot = interleavedConverterModel(p.n_phases, order, p.converter, p.switch_mode, true);

    X = sym('X', [info.n_states 1]);
    d = sym('d', [p.n_phases 1]);
    [source_side, load_side] = bus_sides(p);
    syms VD I_load L R_L R_load T t_delay real
    V_src = sym("V_" + source_side, 'real');       % symbols of interleavedConverterModel
    C = sym("C_" + load_side, 'real');
    u = [V_src; VD; I_load];

    A = jacobian(X_dot, X);
    B = jacobian(X_dot, u);

    % The GSSAM must be affine in states and inputs: X_dot = A*X + B*u
    residual = simplify(X_dot - A*X - B*u);
    if any(residual ~= 0)
        error("build_gssam:notAffine", "GSSAM of order %d is not affine in X and u.", order);
    end

    fprintf("    writing gssam_ss.m...\n");
    matlabFunction(A, B, 'File', file, ...
        'Vars', {d, L, C, R_L, R_load, T, t_delay}, ...
        'Outputs', {'A', 'B'}, 'Optimize', true);
    info.X_dot = X_dot;
    fprintf("    done in %.1f s\n", toc(t_build));
end

function write_numeric(file, order, p)
%WRITE_NUMERIC gssam_ss.m of one order that calls gssam_matrices (same interface
%   as the symbolic file; the circuit topology is fixed in the file).
    [~, load_side] = bus_sides(p);
    C_field = "C_" + load_side;
    lines = [
        "function [A, B] = gssam_ss(d, L, C, R_L, R_load, T, t_delay)"
        "%GSSAM_SS A(d), B(d) of the GSSAM, order " + order + ", " + p.converter + ", " + ...
            p.n_phases + " phases, switch mode " + p.switch_mode + "."
        "%   Written by gssam/build_gssam.m (Source=""numeric""): evaluates"
        "%   gssam/gssam_matrices.m (numerical harmonic balance)."
        "p = struct('converter', """ + p.converter + """, 'switch_mode', " + p.switch_mode + ...
            ", 'n_phases', " + p.n_phases + ", ..."
        "           'L', L, '" + C_field + "', C, 'R_L', R_L, 'R_load', R_load, 'T', T, 't_delay', t_delay);   % C: load-side bus"
        "[A, B] = gssam_matrices(d, " + order + ", p);"
        "end"
        ];
    writelines(lines, file);
end
