function dlut = build_gssam_dlut(order, p, options)
%BUILD_GSSAM_DLUT Tabulate the discrete matrices A_d(d), B_d(d) on a duty grid.
%   dlut = BUILD_GSSAM_DLUT(order, p) evaluates A_d, B_d (one model step
%   T_ctrl, zero-order hold) for a duty common to all phases (d1 = d2 = ... = d) on
%   the grid gssam_lut_grid(order, p), for the "Lookup table" variant of
%   simulink/GSSAM_sim_discrete.slx.
%
%   Source="numeric" (default): A(d), B(d) from gssam_matrices (no symbolic model).
%   Source="symbolic": from the generated gssam_ss (built if needed).
%
%   Unlike A(d), A_d(d) = expm(A(d)*T) is NOT separable per phase, so a table
%   for independent phase duties would need n_phases dimensions (about
%   200 MB for order 3 and 32 points). This table covers equal duties only;
%   gssam_dlut_eval uses the mean duty of the phases.
%
%   dlut fields: d_grid (uniform), Ad (n x n x n_grid), Bd (n x 3 x n_grid).

    arguments
        order (1,1) double {mustBeInteger, mustBeNonnegative}
        p (1,1) struct
        options.Source (1,1) string {mustBeMember(options.Source, ["numeric", "symbolic"])} = "numeric"
    end

    gssam_p = gssam_block_params(p, order, options.Source);
    if options.Source == "symbolic"
        build_gssam(order, p, Verbose=false);
        use_gssam_order(order, p);
    end

    d_grid = gssam_lut_grid(order, p);
    if any(abs(diff(d_grid, 2)) > 1e-12)
        error("build_gssam_dlut:grid", "the duty grid must be uniformly spaced.");
    end
    n_grid = numel(d_grid);
    n = gssam_p.n;

    fprintf("  GSSAM order %d: tabulating A_d(d), B_d(d) on %d duty points (equal phase duties, %s)...\n", ...
            order, n_grid, options.Source);
    Ad = zeros(n, n, n_grid);
    Bd = zeros(n, 3, n_grid);
    for k = 1:n_grid
        [Ad(:, :, k), Bd(:, :, k)] = gssam_discrete_matrices(d_grid(k)*ones(p.n_phases, 1), gssam_p);
    end
    dlut = struct('d_grid', d_grid, 'Ad', Ad, 'Bd', Bd);
end
