function [z_r, v_r, i_r] = tri_ripple(tp, t, d, mode, kappa, sh, x, u)
%TRI_RIPPLE Switching ripple of the triangle model at the time t (scalar).
%   [z_r, v_r] = TRI_RIPPLE(tp, t, d, mode, kappa, sh, x, u), x = [z_1..z_n; V_load] (z = i_dir*IL), u = [V_src;
%   VD; I_load], per phase its latched duty d(k), mode(k) and kappa(k) (tri_mode), and sh(k), the pulse's
%   delay after its anchor tp.t0(k) (the dead time, tri_dead_time; 0 without). Returns z_r (n x 1), the
%   current ripple (z = z0 + z_r), and v_r, the load-side voltage ripple (V = V0 + v_r): the
%   zero-mean antiderivative of the capacitor current's ripple, (pC + u qC) z_r + qC (u - d) z0, over C,
%   and i_r, that current ripple itself (the ESR's part of the bus ripple: tri_step).
%   CCM: z_r = delta phi, delta = d (1 - d) T qL w / L (w = [z0, V_load, V_src, VD]), phi the unit
%        triangle (tri_shapes); v_r gets qC z0 d (1 - d) T phi + delta (pC P + qC G).
%   DCM: z = i_pk tau (tri_dcm_shape, straight segments), d2 = 2 L z0/(kappa v_on d T) - d in [0, 1 - d],
%        i_pk = 2 z0/(d + d2) (the mean of z is z0); v_r gets i_pk Z.

    n = tp.n_phases;  T = tp.T;  L = tp.L;
    z_r = zeros(n, 1);
    v_r = 0;
    i_r = 0;
    V = x(n + 1);
    w0 = [0; V; u(1); u(2)];
    for k = 1:n
        z0 = x(k);
        dk = d(k);
        s = t - tp.t0(k) - sh(k);
        if mode(k) == 2
            dk = max(dk, 1e-6);
            v_on = max((tp.pL + tp.qL)*w0, eps);
            d2 = min(max(2*L*z0/(kappa(k)*v_on*dk*T) - dk, 0), 1 - dk);
            i_pk = 2*z0/(dk + d2);
            [tau, Z, F] = tri_dcm_shape(s, dk, d2, T, tp.pC + tp.qC, tp.pC);
            z_r(k) = i_pk*tau - z0;
            v_r = v_r + i_pk*Z;
            i_r = i_r + i_pk*F;
        else
            w = [z0; V; u(1); u(2)];
            qk = tp.qL;
            if mode(k) == 3
                qk = tp.qLr;                       % current against the power flow (#68)
            end
            delta = dk*(1 - dk)*T*(qk*w)/L;
            [phi, P, G] = tri_shapes(s, dk, T);
            z_r(k) = delta*phi;
            v_r = v_r + tp.qC*z0*dk*(1 - dk)*T*phi + delta*(tp.pC*P + tp.qC*G);
            u_on = double(mod(s, T) < dk*T);
            i_r = i_r + (tp.pC + u_on*tp.qC)*z_r(k) + tp.qC*(u_on - dk)*z0;
        end
    end
    v_r = v_r/tp.C;
end

function [phi, P, G] = tri_shapes(s, d, T)
%TRI_SHAPES Unit triangle of one phase and its two zero-mean antiderivatives (CCM).
%   [phi, P, G] = TRI_SHAPES(s, d, T) at the local times s (time since the phase's pulse
%   start, wrapped into [0, T)), for the duty d of u (u = 1 on [0, d T)):
%     phi  zero mean, peak-to-peak 1: -1/2 at the pulse start, rising while u = 1, +1/2 at
%          the end of the pulse, falling back while u = 0. phi' = (u - d)/(d (1 - d) T)
%     P    zero-mean antiderivative of phi
%     G    zero-mean antiderivative of u*phi (<u phi> = 0, so it is periodic)
%   Closed form, piecewise quadratic (a = d T, b = (1 - d) T, r = s - a):
%     P = -s/2 + s^2/(2a) on the pulse, r/2 - r^2/(2b) after it, minus (b^2 - a^2)/(12 T)
%     G = -s/2 + s^2/(2a) on the pulse, 0 after it, plus a^2/(12 T)

    a = d*T;  b = (1 - d)*T;
    s = mod(s, T);
    on = s < a;
    r = s - a;
    phi = zeros(size(s));  P = phi;  G = phi;
    if a > 0
        phi(on) = -1/2 + s(on)/a;
        P(on) = -s(on)/2 + s(on).^2/(2*a);
        G(on) = P(on);
    end
    if b > 0
        phi(~on) = 1/2 - r(~on)/b;
        P(~on) = r(~on)/2 - r(~on).^2/(2*b);
    end
    P = P - (b^2 - a^2)/(12*T);
    G = G + a^2/(12*T);
end

function [tau, Z, F] = tri_dcm_shape(s, d, d2, T, c1, c0)
%TRI_DCM_SHAPE Unit-peak DCM current shape of one phase and its capacitor-current kernel.
%   [tau, Z, F] = TRI_DCM_SHAPE(s, d, d2, T, c1, c0) at the local time s (since the phase's pulse
%   start, wrapped into [0, T)): tau rises 0 -> 1 over the pulse a = d T, falls 1 -> 0 over
%   b = d2 T, then stays 0 (idle). Z is the zero-mean antiderivative of f - <f>, with
%   f = c1 tau on the pulse and c0 tau after it (the capacitor gets (pC + u qC) z: c1 = pC + qC,
%   c0 = pC), and F = f - <f> (the capacitor current's ripple per unit peak). Closed form: G(s) = integral of f from 0 to s minus <f> s, piecewise quadratic,
%   minus its mean.

    a = d*T;  b = d2*T;
    s = mod(s, T);
    m = (c1*a + c0*b)/(2*T);                      % <f>
    if s < a
        tau = s/a;
        G = c1*s^2/(2*a);
        F = c1*tau - m;
    elseif s < a + b
        r = s - a;
        tau = 1 - r/b;
        G = c1*a/2 + c0*(r - r^2/(2*b));
        F = c0*tau - m;
    else
        tau = 0;
        G = c1*a/2 + c0*b/2;
        F = -m;
    end
    G = G - m*s;
    % mean of G over the period (exact integrals of the pieces)
    I = c1*a^2/6 + c1*a*b/2 + c0*b^2/3 + (T - a - b)*(c1*a + c0*b)/2 - m*T^2/2;
    Z = G - I/T;
end
