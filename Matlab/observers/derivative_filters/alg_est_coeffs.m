function [c_val, c_der] = alg_est_coeffs(m, x_eval, dx, d)
%ALG_EST_COEFFS Algebraic estimator coefficients for the value and the first derivative.
%   [c_val, c_der] = ALG_EST_COEFFS(m, x_eval, dx): first-order algebraic (integral)
%   estimator on a window of 2m+1 samples (oldest first, spacing dx, length 2m*dx; m may be a
%   half-integer: an even number of samples, e.g. a DMA block),
%   integrals by the trapezoidal rule; the value is evaluated at time x_eval from the start
%   of the window (x_eval = 2m*dx: the newest sample).
%   ALG_EST_COEFFS(m, x_eval, dx, d): ultra-local model of degree d (default 1: y = a t + b;
%   2: y = a t^2 + b t + c, derivative 2 a t + b), value and derivative at x_eval.
%   value = c_val*y, derivative = c_der*y, y the column of the window samples.
%   The algebraic estimator of degree d is the continuous-time least-squares polynomial of the
%   window (its integrals); with the trapezoidal rule that is the least-squares fit weighted by
%   the trapezoid weights, exact on polynomials up to degree d. (The degree-1 formulas used
%   until 2026-12-05, 2(2T - 3tau)/T^2 and -6(T - 2tau)/T^3 rescaled to be exact on ramps, give
%   the same coefficients.) Used by the scripts of observers/derivative_filters, the
%   controller's "AlgebraicEstimator" and modelFreeEstimatorCoeffs.

    arguments
        m (1,1) double {mustBePositive, mustBeHalfInteger}
        x_eval (1,1) double
        dx (1,1) double {mustBePositive} = 1
        d (1,1) double {mustBeInteger, mustBePositive} = 1
    end
    assert(d < 2*m + 1, "alg_est_coeffs: the degree must be below the window length 2m + 1.");

    T = 2*m*dx;                                  % window length
    s = (0:2*m).'/(2*m);                         % sample times from the window start, / T (0..1:
                                                 %   powers of tau in seconds are ill-conditioned)
    sw = sqrt([1; 2*ones(2*m - 1, 1); 1]);       % trapezoidal rule (scale does not matter)
    A = s.^(0:d);                                % basis 1, s, ..., s^d
    B = (sw.*A) \ diag(sw);                      % weighted least squares (QR): coefficients = B*y
    se = x_eval/T;
    c_val = (se.^(0:d))*B;
    c_der = ((1:d).*se.^(0:d - 1))*B(2:end, :)/T;     % d/dtau = (1/T) d/ds
end

function mustBeHalfInteger(m)
    if m ~= round(2*m)/2
        error("alg_est_coeffs: 2m must be an integer (window of 2m + 1 samples).");
    end
end
