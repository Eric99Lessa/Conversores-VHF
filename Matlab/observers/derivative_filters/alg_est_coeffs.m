function [c_val, c_der] = alg_est_coeffs(m, x_eval, dx)
%ALG_EST_COEFFS Algebraic estimator coefficients for the value and the first derivative.
%   [c_val, c_der] = ALG_EST_COEFFS(m, x_eval, dx): first-order algebraic (integral)
%   estimator on a window of 2m+1 samples (oldest first, spacing dx, length 2m*dx),
%   integrals by the trapezoidal rule; the value is evaluated at time x_eval from the start
%   of the window (x_eval = 2m*dx: the newest sample).
%   value = c_val*y, derivative = c_der*y, y the column of the window samples.
%   (Same as the local copies in the scripts of observers/derivative_filters.)

    if nargin < 3
        dx = 1;
    end

    t_int = 2*m*dx;
    taus_int = 0:dx:t_int;
    w_int = [1 2*ones(1, 2*m - 1) 1];

    f_int = (2*t_int- 3.*taus_int);
    aux_int = w_int.*f_int;
    c_val = (2/(t_int^2))*(dx/2)*aux_int;

    f_int = (t_int - 2.*taus_int);
    aux_int = w_int.*f_int;
    c_der = (-6/(t_int^3))*(dx/2)*aux_int;

    c_val = c_val + c_der*x_eval;
end
