function metrics = gssam_ops(metrics, p)
%GSSAM_OPS Floating-point operations of each exact-step GSSAM run of a study.
%   metrics = GSSAM_OPS(metrics, p) adds to the compare_gssam table (one row per order)
%   the columns step_ops, update_ops and ops [flop]: a cost of the run that does not depend
%   on the machine, counted from the block Exact step of interleaved_3ph_converter:
%     step_ops    n_steps*(2n^2 + 12n): x = Phi*x + G0*u + G1*du at every step of
%                 h = T/p.expint_spp, n states, 3 inputs; n_steps = p.t_end/h
%     update_ops  n_updates*expm: when a phase latches a new duty the block recomputes
%                 Phi, G0, G1 with one expm of the (n + 6)x(n + 6) Van Loan matrix,
%                 counted as MATLAB's expm (scaling and squaring, Pade degree m by the
%                 1-norm, Higham 2005): (products(m) + s squarings) products of 2N^3 and
%                 one solve of 8/3 N^3; the norm is that of A(p.d1) on all phases.
%                 n_updates = n_phases per duty value of the run (p.d0 and p.d1, or
%                 p.duty_profile.d): open loop only (in closed loop the duty changes at
%                 every control update).
%   Not counted: gssam_matrices itself and the per-step overhead of Simulink (the same at
%   every order; on this PC ~0.14 s per 0.1 s run).
%   metrics.Properties.UserData gets n_steps and n_updates.

    arguments
        metrics table
        p (1,1) struct
    end

    h = p.T/p.expint_spp;
    n_steps = round(p.t_end/h);
    if isfield(p, 'duty_profile') && ~isempty(p.duty_profile)
        n_duties = numel(p.duty_profile.d);
    else
        n_duties = 1 + (p.d1 ~= p.d0);
    end
    n_updates = p.n_phases*n_duties;

    % expm (Higham 2005): largest 1-norm for Pade degree 3, 5, 7, 9, 13, and its products
    theta = [1.495585217958292e-2, 2.539398330063230e-1, 9.504178996162932e-1, ...
             2.097847961257068, 5.371920351148152];
    products = [2 3 4 5 6];
    m_in = 3;

    k_rows = height(metrics);
    [step_ops, update_ops] = deal(zeros(k_rows, 1));
    for k = 1:k_rows
        n = metrics.n_states(k);
        [A, B] = gssam_matrices(repmat(p.d1, 1, p.n_phases), metrics.order(k), p);
        M = zeros(n + 2*m_in);
        M(1:n, 1:n) = A*h;
        M(1:n, n + (1:m_in)) = B*h;
        M(n + (1:m_in), n + m_in + (1:m_in)) = eye(m_in);
        N = n + 2*m_in;
        j = find(norm(M, 1) <= theta, 1);
        if isempty(j)
            s = ceil(log2(norm(M, 1)/theta(end)));
            j = numel(theta);
        else
            s = 0;
        end
        step_ops(k) = n_steps*(2*n^2 + 12*n);
        update_ops(k) = n_updates*((products(j) + s)*2*N^3 + 8/3*N^3);
    end
    metrics.step_ops = step_ops;
    metrics.update_ops = update_ops;
    metrics.ops = step_ops + update_ops;
    metrics.Properties.UserData.n_steps = n_steps;
    metrics.Properties.UserData.n_updates = n_updates;
end
