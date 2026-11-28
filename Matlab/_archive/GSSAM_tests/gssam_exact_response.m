function res = gssam_exact_response(order, p, t)
%GSSAM_EXACT_RESPONSE Exact solution of the GSSAM for the duty-step test.
%   res = GSSAM_EXACT_RESPONSE(order, p, t) returns the harmonic states at
%   the times t (after the step) without any ODE solver. The GSSAM is linear
%   with constant matrices between duty changes, so
%       x(t) = x_ss1 + expm(A1*(t - t_s))*(x0 - x_ss1),   t >= t_s
%   with x0 the steady state at d0 and t_s the first duty update instant
%   (multiple of p.T_ctrl) after p.t_step, when the models pick up the new duty.
%   Used as the reference to judge solver accuracy. res has the fields of
%   simulate_gssam needed by gssam_waveforms (t, X, n_basis).

    info.n_states = (2*order + 1)*(p.n_phases + 1);
    info.n_basis = 2*order + 1;
    u = [p.Vin; p.VD; 0];
    [A0, B0] = gssam_matrices(p.d0*ones(p.n_phases, 1), order, p);
    [A1, B1] = gssam_matrices(p.d1*ones(p.n_phases, 1), order, p);
    x0 = -A0\(B0*u);
    xs1 = -A1\(B1*u);

    t = t(:);
    t_s = ceil(p.t_step/p.T_ctrl)*p.T_ctrl;     % duty applied at the next update instant
    if any(t < t_s) || any(diff(t) <= 0)
        error("gssam_exact_response:time", "t must be increasing and after the duty step (t >= %.6g).", t_s);
    end

    X = zeros(numel(t), info.n_states);
    x = xs1 + expm(A1*(t(1) - t_s))*(x0 - xs1);
    X(1, :) = x.';
    for k = 2:numel(t)
        x = xs1 + expm(A1*(t(k) - t(k - 1)))*(x - xs1);
        X(k, :) = x.';
    end
    res = struct('t', t, 'X', X, 'n_basis', info.n_basis, 'order', order);
end
