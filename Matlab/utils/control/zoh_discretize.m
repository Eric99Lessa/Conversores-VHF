function [Ad, Bd] = zoh_discretize(A, B, Ts)
%ZOH_DISCRETIZE Exact discretization of x_dot = A*x + B*u with zero-order hold.
%   [Ad, Bd] = ZOH_DISCRETIZE(A, B, Ts) returns x[k+1] = Ad*x[k] + Bd*u[k]
%   for a step Ts with u constant over the step:
%       expm([A B; 0 0]*Ts) = [Ad Bd; 0 I]
%   (same result as c2d(ss(A, B, [], []), Ts, 'zoh'), without the toolbox).
    n = size(A, 1);
    m = size(B, 2);
    M = expm([A, B; zeros(m, n + m)]*Ts);
    Ad = M(1:n, 1:n);
    Bd = M(1:n, n+1:end);
end
