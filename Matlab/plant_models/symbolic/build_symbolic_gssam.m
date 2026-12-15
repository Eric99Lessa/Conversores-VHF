function file = build_symbolic_gssam(order, p, options)
%BUILD_SYMBOLIC_GSSAM Derive the GSSAM of one order symbolically and write it as gssam_ss.m.
%   file = BUILD_SYMBOLIC_GSSAM(order, p) derives the model with interleavedConverterModel
%   (minutes at order 10, much longer above) and writes
%
%       [A, B] = gssam_ss(d, L, C, R_L, R_load, T, t_delay, R_ESR)   x_dot = A*x + B*[V_src; VD; I_load]
%
%   to gssam/symbolic/generated/<flow>_<n>ph_sw<mode>/order_<order>/gssam_ss.m (not
%   tracked by git). C is the load-side bus capacitance (load_capacitance(p)), V_src the
%   source-side voltage (source_voltage(p)), R_ESR the load-side capacitor's ESR (the last state
%   is the capacitor's own voltage; interleavedConverterModel). t_delay is accepted and ignored, and R_L is the
%   inductor resistance only: the symbolic model has no gate delay and no device resistances.
%   The simulations use gssam_matrices (numeric, same matrices to rounding error); these files
%   are the reference tools/test_gssam_matrices checks it against. An existing file is
%   reused unless Force=true.

    arguments
        order (1,1) double {mustBeInteger, mustBeNonnegative}
        p (1,1) struct
        options.Force (1,1) logical = false
    end

    flow = converter_mode(p).flow;      % model orientation: "Boost" (source on LV) | "Buck"
    tag = sprintf("%s_%dph_sw%d_esr", flow, p.n_phases, p.switch_mode);
    out_dir = fullfile(fileparts(mfilename('fullpath')), "generated", tag, "order_" + order);
    file = fullfile(out_dir, "gssam_ss.m");
    if isfile(file) && ~options.Force
        return
    end
    if ~isfolder(out_dir)
        mkdir(out_dir);
    end

    n_states = (1 + 2*order)*(p.n_phases + 1);
    fprintf("  GSSAM order %d (%d states): deriving symbolic model (%s, %d phases)...\n", ...
            order, n_states, flow, p.n_phases);
    t_build = tic;
    X_dot = interleavedConverterModel(p.n_phases, order, flow, p.switch_mode, true, true);

    X = sym('X', [n_states 1]);
    d = sym('d', [p.n_phases 1]);
    [source_side, load_side] = bus_sides(p);
    syms VD I_load L R_L R_load T t_delay R_ESR real
    V_src = sym("V_" + source_side, 'real');       % symbols of interleavedConverterModel
    C = sym("C_" + load_side, 'real');
    u = [V_src; VD; I_load];

    A = jacobian(X_dot, X);
    B = jacobian(X_dot, u);
    % The GSSAM must be affine in states and inputs: X_dot = A*X + B*u
    if any(simplify(X_dot - A*X - B*u) ~= 0)
        error("build_symbolic_gssam:notAffine", "GSSAM of order %d is not affine in X and u.", order);
    end

    matlabFunction(A, B, 'File', file, 'Vars', {d, L, C, R_L, R_load, T, t_delay, R_ESR}, ...
        'Outputs', {'A', 'B'}, 'Optimize', true);
    fprintf("    wrote %s in %.1f s\n", file, toc(t_build));
end
