function [s, Y] = tri_step(s, t, D_bot, D_top, V_src, I_load, tp)
%TRI_STEP The Triangle plant (block Plant / Sampled / Converter / Triangle converter) at the sample t.
%   [s, Y] = TRI_STEP(s, t, D_bot, D_top, V_src, I_load, tp) moves the state s exactly from the last
%   sample to t (averaged model tri_matrices, with V_src and I_load, the inputs over that interval), latches the
%   duty of the phase whose turn it is (one every h = T/n, at t = 0, h, 2h, ...: the GSSAM_expint
%   instants), and returns the meas bus of half_bridge_3ph at t, [IL; V_LV; V_HV; I_LV; I_HV]: the
%   means plus the ripple of the known period shapes (tri_ripple). The switched duty is D_bot
%   (tp.u_low) or D_top. V_src: the source bus; I_load: the current drawn from the load-side bus
%   besides tp.R_load (tp.current_load). t <= 0 starts a new run at tp.x0 with this duty (tri_state).
%   At a latch: the phase's mode (tri_mode: CCM / DCM, from its current at the pulse start) for its
%   next period, and with tp.jump the jump map: on a duty change or a DCM -> CCM change, the phase's
%   mean current and the bus mean move so that the rebuilt current and voltage stay continuous. With the
%   dead time (tp.t_dead > 0, complementary gates) the latched duty is the effective one and the pulse may
%   start t_dead late (tri_dead_time, from the current at the pulse start); s.d holds it. Code-generation compatible.

    n = tp.n_phases;
    d_in = D_top(:);
    if tp.u_low
        d_in = D_bot(:);
    end
    d_in = min(d_in + tp.d_ext*(d_in > 0), 1);     % the IGBT's turn-off delay lengthens its pulse (igbt_timing)
    u = [V_src; tp.VD; 0];
    if tp.current_load
        u(3) = I_load;
    end
    tol = 1e-9*tp.T;
    if t <= 0
        s = tri_state(tp, d_in);
        u = s.u;
    else
        s.u = u;                                   % the input over (s.t, t]
        dt = t - s.t;
        if abs(dt - s.dt) > tol
            s = propagator(s, tp, dt);
        end
        s.x = s.Phi*s.x + s.Gam*s.u;
    end
    s.t = t;

    changed = false;
    while t >= s.t_latch - tol
        k = s.k_latch;
        x = s.x;
        [z_old, v_old] = tri_ripple(tp, t, s.d, s.mode, s.kappa, s.sh, x, u);
        z_start = x(k) + z_old(k);                 % the current at the pulse start
        dk = s.d;  shk = s.sh;
        [mk, gk, kk] = tri_mode(tp, d_in(k), z_start, x(k), x(n + 1), u(1));
        [dk(k), shk(k)] = tri_dead_time(tp, d_in(k), z_start, x([k, n + 1]), u, mk);   % effective duty (dead time)
        mode = s.mode;  mode(k) = mk;
        kappa = s.kappa;  kappa(k) = kk;
        % jump map: a new (effective) duty or pulse shift, or DCM -> CCM (the CCM triangle starts where
        % the idle current is, at 0)
        if tp.jump && (dk(k) ~= s.d(k) || shk(k) ~= s.sh(k) || (s.mode(k) == 2 && mk == 1) || s.mode(k) + mk == 4)
            [z_new, ~] = tri_ripple(tp, t, dk, mode, kappa, shk, x, u);
            x(k) = x(k) + z_old(k) - z_new(k);
            [~, v_new] = tri_ripple(tp, t, dk, mode, kappa, shk, x, u);
            x(n + 1) = x(n + 1) + (v_old - v_new)/(1 + tp.ESR/tp.R_load);   % v_C's ripple: g*v_r
        end
        s.x = x;  s.d = dk;  s.sh = shk;  s.mode = mode;  s.g(k) = gk;  s.kappa = kappa;
        s.t_latch = s.t_latch + tp.h;
        s.k_latch = mod(k, n) + 1;
        changed = true;
    end
    if changed
        s = propagator(s, tp, tp.T_sensor);
    end

    % bus voltage with the capacitor's ESR: mean v_C + ESR*i_C (i_C = C dv_C/dt of the averaged model), the
    % ripple shapes from that mean, the ripple g*(g*v_r + ESR*i_r) (v_r: the capacitor's, i_r its current's)
    [A, B] = tri_matrices(tp, s.d, s.mode, s.g);
    dx = A*s.x + B*u;
    xb = s.x;
    xb(n + 1) = s.x(n + 1) + tp.ESR*tp.C*dx(n + 1);
    [z_r, v_r, i_r] = tri_ripple(tp, t, s.d, s.mode, s.kappa, s.sh, xb, u);
    gb = 1/(1 + tp.ESR/tp.R_load);
    IL = tp.i_dir*(s.x(1:n) + z_r);
    V_load = xb(n + 1) + gb*(gb*v_r + tp.ESR*i_r);
    I_out = V_load/tp.R_load + u(3);
    if tp.src_lv
        Y = [IL; V_src; V_load; -sum(IL); I_out];
    else
        on_hv = zeros(n, 1);                       % switch node on HV: high IGBT or high diode
        for k = 1:n
            on = mod(t - tp.t0(k) - s.sh(k), tp.T) < s.d(k)*tp.T;
            on_hv(k) = double(on ~= tp.u_low);
        end
        Y = [IL; V_load; V_src; I_out; sum(on_hv.*IL)];
    end
end

function s = propagator(s, tp, dt)
    n = tp.n_phases;
    [A, B] = tri_matrices(tp, s.d, s.mode, s.g);
    M = zeros(n + 4);
    M(1:n + 1, :) = [A, B]*dt;
    E = expm(M);
    s.Phi = E(1:n + 1, 1:n + 1);
    s.Gam = E(1:n + 1, n + 2:n + 4);
    s.dt = dt;
end
