function s = tri_state(tp, d0)
%TRI_STATE State of the Triangle plant (tri_step) at t = 0: x = tp.x0 (tri_steady_state), every
%   phase with duty d0 (n x 1) and its mode (tri_mode), or with the dead time its effective duty and
%   pulse shift (tri_dead_time); phase 1 latches first, at t = 0.
%   Fixed sizes (code generation: the block keeps it in a persistent variable).
    n = tp.n_phases;
    x = tp.x0(:);
    u = [tp.V_src; tp.VD; tp.I_load0*tp.current_load];
    mode = ones(n, 1);
    g = zeros(n, 1);
    kappa = ones(n, 1);
    d = d0(:);
    sh = zeros(n, 1);
    for k = 1:n                                    % from the CCM waveform at each pulse start
        [z_r, ~] = tri_ripple(tp, tp.t0(k), d0, ones(n, 1), ones(n, 1), zeros(n, 1), x, u);
        [mode(k), g(k), kappa(k)] = tri_mode(tp, d0(k), x(k) + z_r(k), x(k), x(n + 1), u(1));
        [d(k), sh(k)] = tri_dead_time(tp, d0(k), x(k) + z_r(k), x([k, n + 1]), u, mode(k));
    end
    s = struct('t', 0, 'x', x, 'u', u, 'd', d, 'sh', sh, 'mode', mode, 'g', g, 'kappa', kappa, 't_latch', 0, 'k_latch', 1, ...
               'dt', tp.T_sensor, 'Phi', eye(n + 1), 'Gam', zeros(n + 1, 3));
end
