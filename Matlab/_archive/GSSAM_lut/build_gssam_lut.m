function lut = build_gssam_lut(order, p)
%BUILD_GSSAM_LUT Tabulate A(d) and B(d) of the GSSAM on a duty grid.
%   lut = BUILD_GSSAM_LUT(order, p) evaluates gssam_ss of the given order on
%   the grid gssam_lut_grid(order, p) and returns the tables used by the "Lookup table"
%   variant of simulink/GSSAM_sim.slx.
%
%   Each phase duty d_i only enters its own inductor equation and its own
%   share of the capacitor current, so the matrices are separable:
%       A(d) = A(0) + sum_i dA_i(d_i),   dA_i(d_i) = A(d_i*e_i) - A(0)
%   (same for B). One 1-D table per phase is therefore enough, instead of an
%   n_phases-dimensional table. The separability is checked on random duties.
%
%   lut fields: d_grid (uniform), A0, B0, dA (n x n x n_grid x n_phases),
%   dB (n x 3 x n_grid x n_phases), sep_err (separability check).

    info = build_gssam(order, p, Verbose=false);
    use_gssam_order(order, p);

    d_grid = gssam_lut_grid(order, p);
    if any(abs(diff(d_grid, 2)) > 1e-12)
        error("build_gssam_lut:grid", "the duty grid must be uniformly spaced.");
    end
    n_grid = numel(d_grid);
    n = info.n_states;
    nph = p.n_phases;
    ss = @(d) gssam_ss(d, p.L, p.C, p.R_L, p.R_load, p.T);

    fprintf("  GSSAM order %d: tabulating A(d), B(d) on %d duty points x %d phases...\n", ...
            order, n_grid, nph);
    [A0, B0] = ss(zeros(nph, 1));
    dA = zeros(n, n, n_grid, nph);
    dB = zeros(n, size(B0, 2), n_grid, nph);
    for i = 1:nph
        for k = 1:n_grid
            d = zeros(nph, 1);
            d(i) = d_grid(k);
            [A, B] = ss(d);
            dA(:, :, k, i) = A - A0;
            dB(:, :, k, i) = B - B0;
        end
    end

    % Separability check at random duties on the grid points
    rng(0);
    sep_err = 0;
    for trial = 1:5
        idx = randi(n_grid, nph, 1);
        [A, B] = ss(d_grid(idx));
        A_sep = A0;
        B_sep = B0;
        for i = 1:nph
            A_sep = A_sep + dA(:, :, idx(i), i);
            B_sep = B_sep + dB(:, :, idx(i), i);
        end
        sep_err = max([sep_err, norm(A - A_sep, 'fro')/norm(A, 'fro'), ...
                       norm(B - B_sep, 'fro')/norm(B, 'fro')]);
    end
    if sep_err > 1e-9
        error("build_gssam_lut:notSeparable", ...
              "A(d) is not separable per phase (relative error %.2g).", sep_err);
    end

    lut = struct('d_grid', d_grid, 'A0', A0, 'B0', B0, 'dA', dA, 'dB', dB, 'sep_err', sep_err);
end
