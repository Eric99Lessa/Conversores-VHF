function [A, b] = dcm_harmonic_matrices(ivs, N, p, leg, t_start)
%DCM_HARMONIC_MATRICES Harmonic (GSSAM) matrices with any conduction intervals per phase.
%   [A, b] = DCM_HARMONIC_MATRICES(ivs, N, p, leg, t_start): x_dot = A x + b, x the real Fourier
%   coefficients [DC, cos(w t), sin(w t), ..., cos(N w t), sin(N w t)] of each phase current
%   (physical IL, LV -> switch node) and of the load-side bus voltage, with the source voltage
%   and the diode drop held (in b). ivs{k} are phase k's intervals (dcm_intervals) from its
%   period start t_start(k) (absolute time; only its position within the period matters).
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

    nph = p.n_phases;
    nh = 2*N + 1;
    n_eq = nph + 1;
    n = n_eq*nh;
    T = p.T;  w = 2*pi/T;
    m = (-N:N).';
    I = eye(nh);
    D = diag(1j*m*w);
    rows = @(e) (e - 1)*nh + (1:nh);
    iV = n_eq;
    V_src = p.("V_" + bus_sides(p));
    C = leg.C;

    % complex -> real basis per block, as gssam_matrices: X_c = P1 X_r (cached per order)
    persistent cache_N P1 P1i
    if isempty(cache_N) || cache_N ~= N
        P1 = zeros(nh);
        P1(N + 1, 1) = 1;
        for k = 1:N
            P1(N + 1 + k, 2*k) = 1/2;   P1(N + 1 + k, 2*k + 1) = -1j/2;
            P1(N + 1 - k, 2*k) = 1/2;   P1(N + 1 - k, 2*k + 1) =  1j/2;
        end
        P1i = inv(P1);
        cache_N = N;
    end
    re = @(Bc) real(P1i*Bc*P1);

    A = zeros(n);
    b = zeros(n, 1);
    for k = 1:nph
        iv = ivs{k};
        r = rows(k);
        Aii = -D;  AiV = zeros(nh);  bi = zeros(nh, 1);  AVi = zeros(nh);
        corr = 1;                                       % order 0: conducting share of the period
        if N == 0
            t_idle = sum(iv.dt(iv.s == leg.IDLE));
            if t_idle > 0 && t_idle < T, corr = T/(T - t_idle); end
        end
        for j = 1:numel(iv.s)
            s = iv.s(j);
            if s == leg.IDLE || iv.dt(j) <= 0, continue, end
            Q = indicator(t_start(k) + iv.t0(j), iv.dt(j), N, T);    % k = -2N..2N
            Tq = toeplitz(Q(2*N + 1 + (0:2*N)), Q(2*N + 1 - (0:2*N)));
            Qm = Q(2*N + 1 + m);
            v = leg.VL(s, :);
            Aii = Aii + corr*v(1)*Tq/p.L;
            AiV = AiV + v(2)*Tq/p.L;
            bi = bi + (v(3)*V_src + v(4)*p.VD)*Qm/p.L;
            AVi = AVi + corr*leg.IC(s)*Tq/C;
        end
        A(r, r) = re(Aii);
        A(r, rows(iV)) = re(AiV);
        b(r) = real(P1i*bi);
        A(rows(iV), r) = re(AVi);
    end
    A(rows(iV), rows(iV)) = re(-I/(C*p.R_load) - D);
end

function Q = indicator(a, dt, N, T)
%INDICATOR Complex Fourier coefficients k = -2N..2N of the T-periodic indicator of [a, a + dt),
%   truncated at |k| <= N.
    k = (-2*N:2*N).';
    Q = zeros(size(k));
    nz = k ~= 0 & abs(k) <= N;
    Q(nz) = exp(-1j*k(nz)*2*pi*a/T).*(1 - exp(-1j*2*pi*k(nz)*dt/T))./(1j*2*pi*k(nz));
    Q(k == 0) = dt/T;
end
