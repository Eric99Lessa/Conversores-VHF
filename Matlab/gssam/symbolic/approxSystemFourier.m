function [eqs] = approxSystemFourier(order_approx, LHS, RHS, basis)
%APPROXSYSTEMFOURIER Harmonic balance of LHS == RHS on a truncated Fourier basis.
%   eqs = APPROXSYSTEMFOURIER(order_approx, LHS, RHS, basis) projects every
%   equation LHS(i) == RHS(i), which is T-periodic in t, onto the basis
%   [1, cos(w*t), sin(w*t), ..., cos(N*w*t), sin(N*w*t)], w = 2*pi/T,
%   N = order_approx, and returns the (1 + 2N)*n_eq resulting equations.
%
%   The projection is exact: every trigonometric term is rewritten as a power
%   of z = exp(1i*w*t), so products of harmonics (e.g. PWM x state) and
%   phase-shifted terms are folded back onto the basis, and harmonics above
%   N are discarded. For r(t) = sum_n c_n z^n the basis coefficients are
%       DC: c_0,   cos(n w t): c_n + c_-n,   sin(n w t): 1i*(c_n - c_-n).
%
%   Output ordering (unchanged from the previous version): eqs = E(:), where
%   E(i, k) is the projection of equation i on basis(k).

    n_basis = 1 + 2*order_approx;
    n_eq = numel(LHS);
    residual = LHS(:) - RHS(:);

    if order_approx == 0
        % Basis is {1}: nothing depends on t, the equations are the model itself.
        eqs = LHS(:) == RHS(:);
        return
    end

    syms t T real
    syms z theta
    % t -> theta = w*t, then exp(1i*k*theta) -> z^k
    residual = subs(residual, t, T*theta/(2*sym(pi)));
    residual = expand(subs(rewrite(residual, 'exp'), theta, -1i*log(z)));

    % Highest |power of z| that can appear: products of two harmonics of order
    % <= N (PWM approximation x state) give at most 2N; keep a safe margin.
    K = 2*order_approx + 2;

    E = sym(zeros(n_eq, n_basis));
    for i = 1:n_eq
        poly_z = expand(residual(i)*z^K);
        c = coeffs(poly_z, z, 'All');          % highest power first
        c = fliplr(c);                         % c(m + 1) <-> z^m
        c(end+1:2*K + 1) = 0;
        coef = @(n) c(n + K + 1);              % coefficient of z^n

        E(i, 1) = coef(0);
        for n = 1:order_approx
            E(i, 2*n)     = coef(n) + coef(-n);
            E(i, 2*n + 1) = 1i*(coef(n) - coef(-n));
        end
    end

    % Back to real trigonometric form (imaginary parts cancel exactly)
    E = expand(rewrite(E, 'sincos'));

    eqs = E(:) == 0;
end
