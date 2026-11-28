function win = expint_dense_output(t_k, x_k, d_k, u_k, du_k, p, gssam_p, pts_per_T)
%EXPINT_DENSE_OUTPUT Exact waveforms between the steps of GSSAM_expint.slx.
%   win = EXPINT_DENSE_OUTPUT(t_k, x_k, d_k, u_k, du_k, p, gssam_p, pts_per_T) takes
%   the states x_k (n_k x n), latched duties d_k (n_k x n_phases), inputs u_k and
%   input changes du_k = u[k] - u[k-1] (n_k x 3) saved at the step instants t_k
%   inside the comparison windows and evaluates, inside every step (0 <= tau < h),
%
%       x(t_k + tau) = Phi(tau)*x_k + G0(tau)*u_k + G1(tau)*du_k
%
%   with the input the model assumes over the step, u(t_k + s) = u_k + (s/h)*du_k:
%   the same Van Loan formula as the model's step, at tau instead of h
%   (A, B = gssam_ss(d_k)). Then y = C(t)*x as in the block "GSSAM outputs".
%   About pts_per_T points per PWM period. Returns win.t, win.IL, win.Vout.

    h = gssam_p.h;
    n = gssam_p.n;
    m = size(u_k, 2);
    n_sub = max(1, ceil(pts_per_T*h/p.T));
    tau = (0:n_sub - 1)*h/n_sub;

    t_k = t_k(:);
    n_k = numel(t_k);
    [d_u, ~, which] = unique(d_k, 'rows');

    X = zeros(n_k*n_sub, n);
    t = reshape(t_k.' + tau.', [], 1);              % step by step, n_sub points each
    for i = 1:size(d_u, 1)
        [A, B] = gssam_ss(d_u(i, :).', gssam_p.L, gssam_p.C, gssam_p.R_L, gssam_p.R_load, gssam_p.T);
        steps = find(which == i);
        for j = 1:n_sub
            M = zeros(n + 2*m);
            M(1:n, 1:n) = A*tau(j);
            M(1:n, n+1:n+m) = B*tau(j);
            M(n+1:n+m, n+m+1:end) = tau(j)/h*eye(m);
            E = expm(M);
            rows = (steps - 1)*n_sub + j;
            X(rows, :) = x_k(steps, :)*E(1:n, 1:n).' + u_k(steps, :)*E(1:n, n+1:n+m).' ...
                         + du_k(steps, :)*E(1:n, n+m+1:end).';
        end
    end

    nb = gssam_p.n_basis;
    w = 2*pi/p.T;
    basis = ones(numel(t), nb);
    for k = 1:(nb - 1)/2
        basis(:, 2*k) = cos(k*w*t);
        basis(:, 2*k + 1) = sin(k*w*t);
    end
    y = zeros(numel(t), p.n_phases + 1);
    for i = 1:p.n_phases + 1
        y(:, i) = sum(X(:, (1:nb) + nb*(i - 1)).*basis, 2);
    end
    win.t = t;
    win.IL = y(:, 1:p.n_phases);
    win.Vout = y(:, end);
end
