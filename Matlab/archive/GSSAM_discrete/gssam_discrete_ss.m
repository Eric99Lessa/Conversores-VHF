function [Ad, Bd] = gssam_discrete_ss(d, L, C, R_L, R_load, T)
%GSSAM_DISCRETE_SS Exact discretization over one PWM period, symbolic GSSAM.
%   [Ad, Bd] = GSSAM_DISCRETE_SS(d, L, C, R_L, R_load, T) returns
%       x[k+1] = Ad*x[k] + Bd*u[k],   u = [Vin; VD; I_load]
%   for one PWM period T with d and u held (zero-order hold), using the
%   generated gssam_ss of the order currently on the path.
%   See gssam_discrete_matrices for the same thing built numerically.

    [A, B] = gssam_ss(d, L, C, R_L, R_load, T);
    [Ad, Bd] = zoh_discretize(A, B, T);
end
