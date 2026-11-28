function X = gssam_discrete_states(res, p, t)
%GSSAM_DISCRETE_STATES Exact GSSAM states at any instant from a discrete run.
%   X = GSSAM_DISCRETE_STATES(res, p, t) returns the harmonic states at the
%   times t (n_t x n_states) from a simulate_gssam_discrete result, whose
%   states are saved only every p.log_decimation steps of res.Ts (T_ctrl).
%
%   From the last saved sample before t, the skipped steps are re-run with
%   the duty logged at each step, x <- A_d(d_j)*x + B_d(d_j)*u, and the
%   remaining fraction tau of a step is propagated exactly:
%       x(t) = xs + expm(A*tau)*(x - xs),   xs = -A\(B*u)
%   This is exact even if the duty changed between two saved samples.
%
%   Speed: for each distinct duty, A = V*diag(lambda)/V is computed once, so
%   expm(A*tau) for many instants costs only V*(exp(lambda*tau).*(V\x)).
%   If V is badly conditioned, expm is used instead.

    t = t(:);
    u = [p.Vin; p.VD; 0];
    Ts = res.Ts;
    n = size(res.X, 2);
    X = zeros(numel(t), n);

    k = discretize(t, [res.t; inf]);                 % last saved sample at or before t
    if any(isnan(k))
        error("gssam_discrete_states:time", "t must be within the simulated time.");
    end

    % Duty of each step (rows of res.d_full) -> distinct duties, cached matrices
    [duties, ~, duty_id] = unique(res.d_full, 'rows');
    cache = cell(size(duties, 1), 1);

    % 1. Re-run the skipped whole steps: state at the start of the step containing t
    step_of = @(time) min(max(floor(time/Ts + 1e-9) + 1, 1), numel(duty_id));   % row in res.d_full
    x_start = zeros(n, numel(t));
    step_id = zeros(numel(t), 1);
    tau = zeros(numel(t), 1);
    for j = 1:numel(t)
        x = res.X(k(j), :).';
        tc = res.t(k(j));
        n_full = floor((t(j) - tc)/Ts + 1e-9);
        for s = 1:n_full
            m = mats(duty_id(step_of(tc)));
            x = m.Ad*x + m.Bdu;
            tc = tc + Ts;
        end
        x_start(:, j) = x;
        step_id(j) = duty_id(step_of(tc));
        tau(j) = max(t(j) - tc, 0);
    end

    % 2. Exact propagation inside the step, grouped by duty
    for id = unique(step_id).'
        cols = find(step_id == id);
        m = mats(id);
        dx = x_start(:, cols) - m.xs;
        if m.use_eig
            X(cols, :) = (m.xs + real(m.V*(exp(m.lambda*tau(cols).').*(m.Vinv*dx)))).';
        else
            for c = 1:numel(cols)
                X(cols(c), :) = (m.xs + expm(m.A*tau(cols(c)))*dx(:, c)).';
            end
        end
    end

    function m = mats(id)
        if isempty(cache{id})
            [A, B] = gssam_matrices(duties(id, :).', res.order, p);
            [Ad, Bd] = zoh_discretize(A, B, Ts);
            [V, D] = eig(A);
            use_eig = cond(V) < 1e8;
            cache{id} = struct('A', A, 'xs', -A\(B*u), 'Ad', Ad, 'Bdu', Bd*u, ...
                               'V', V, 'Vinv', inv(V), 'lambda', diag(D), 'use_eig', use_eig);
        end
        m = cache{id};
    end
end
