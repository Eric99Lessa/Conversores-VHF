function [Aii, AiV, AVi, Bi] = dcm_phase_matrices(ivs, k, N, leg)
%DCM_PHASE_MATRICES Blocks of one phase in the harmonic (GSSAM) matrices with conduction intervals.
%   [Aii, AiV, AVi, Bi] = DCM_PHASE_MATRICES(ivs, k, N, leg) (leg from dcm_leg): the blocks of phase
%   k in x_dot = A x + B u (dcm_harmonic_matrices): its current from itself (Aii) and from the
%   load-side bus voltage (AiV), the bus voltage from this current (AVi), and its columns of B for
%   u(1:2) = [V_src; VD] (Bi). Real Fourier coefficients [DC, cos(w t), sin(w t), ...,
%   cos(N w t), sin(N w t)], physical current (LV -> switch node). Phase k's intervals: the first
%   ivs.n(k) entries of the rows k of ivs.t0 (absolute start: only the position in the period
%   matters), ivs.dt, ivs.s (dcm_intervals). Code-generation compatible.
%
%   The method of gssam_matrices, generalized from the two states of a PWM (u = 1 / 0) to one
%   indicator function per interval: q_j(t) = 1 on [a_j, a_j + dt_j) mod T, of complex Fourier
%   coefficients Q_0 = dt_j/T, Q_k = e^{-jkwa_j} (1 - e^{-jkw dt_j}) / (j 2 pi k). With the
%   coefficients of each state (dcm_leg),
%       L di/dt = sum_j q_j(t) VL(s_j, :) [i; V_load; V_src; VD],   C dV/dt = sum_k sum_j q_j IC(s_j) i_k - V/R_load
%   and every product q_j * x a Toeplitz (convolution) matrix of Q truncated at |m| <= N.
%   An idle interval (DCM) has VL = 0 and IC = 0: the current neither changes nor feeds the bus.
%   Order 0 (averaged model): the mean of a product q_j*i is not (dt_j/T)<i> when the current is
%   zero for part of the period: it is <i> dt_j/(T - t_idle), the conducting intervals sharing the
%   whole mean (exact for the DCM triangle: on and off intervals both average half the peak). This
%   is the correction matrix of the full-order averaged model (Sun et al. 2001); it multiplies the
%   terms of i (resistance and bus current), not the voltage terms.

    nh = 2*N + 1;
    T = leg.T;  w = 2*pi/T;  L = leg.L;  C = leg.C;
    m = (-N:N).';
    D = diag(1j*m*w);

    % complex -> real basis, as gssam_matrices: X_c = P1 X_r
    P1 = complex(zeros(nh));
    P1(N + 1, 1) = 1;
    for q = 1:N
        P1(N + 1 + q, 2*q) = 1/2;   P1(N + 1 + q, 2*q + 1) = -1j/2;
        P1(N + 1 - q, 2*q) = 1/2;   P1(N + 1 - q, 2*q + 1) =  1j/2;
    end
    P1i = inv(P1);

    Aii = -D;  AiV = complex(zeros(nh));  AVi = complex(zeros(nh));
    bs = complex(zeros(nh, 1));  bd = complex(zeros(nh, 1));
    nk = ivs.n(k);
    corr = 1;                                       % order 0: conducting share of the period
    if N == 0
        t_idle = 0;
        for j = 1:nk
            if ivs.s(k, j) == leg.IDLE, t_idle = t_idle + ivs.dt(k, j); end
        end
        if t_idle > 0 && t_idle < T, corr = T/(T - t_idle); end
    end
    for j = 1:nk
        s = ivs.s(k, j);
        if s == leg.IDLE || ivs.dt(k, j) <= 0, continue, end
        Q = indicator(ivs.t0(k, j), ivs.dt(k, j), N, T);    % k = -2N..2N
        Tq = toeplitz(Q(2*N + 1 + (0:2*N)), Q(2*N + 1 - (0:2*N)));
        Qm = Q(2*N + 1 + m);
        v = leg.VL(s, :);
        Aii = Aii + corr*v(1)*Tq/L;
        AiV = AiV + v(2)*Tq/L;
        bs = bs + v(3)*Qm/L;
        bd = bd + v(4)*Qm/L;
        AVi = AVi + corr*leg.IC(s)*Tq/C;
    end
    Aii = real(P1i*Aii*P1);
    AiV = real(P1i*AiV*P1);
    AVi = real(P1i*AVi*P1);
    Bi = [real(P1i*bs), real(P1i*bd)];
end

function Q = indicator(a, dt, N, T)
%INDICATOR Complex Fourier coefficients k = -2N..2N of the T-periodic indicator of [a, a + dt),
%   truncated at |k| <= N.
    k = (-2*N:2*N).';
    Q = complex(zeros(size(k)));
    for i = 1:numel(k)
        if k(i) == 0
            Q(i) = dt/T;
        elseif abs(k(i)) <= N
            Q(i) = exp(-1j*k(i)*2*pi*a/T)*(1 - exp(-1j*2*pi*k(i)*dt/T))/(1j*2*pi*k(i));
        end
    end
end
