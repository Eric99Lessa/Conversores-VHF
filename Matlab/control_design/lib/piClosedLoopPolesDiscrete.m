function [poles, rho] = piClosedLoopPolesDiscrete(Ad, Bd, Cd, Kp, Ki, Ts)
%PICLOSEDLOOPPOLESDISCRETE Closed-loop poles of a sampled plant with a Tustin PI.
%   [poles, rho] = PICLOSEDLOOPPOLESDISCRETE(Ad, Bd, Cd, Kp, Ki, Ts) for the plant
%   x[k+1] = Ad*x[k] + Bd*u[k], y[k] = Cd*x[k] and the controller (firmware form)
%       int[k] = int[k-1] + (Ts/2)*(e[k] + e[k-1]),  u[k] = Kp*e[k] + Ki*int[k],  e = r - y
%   written as C(z) = (Kp + Ki*Ts/2) + Ki*Ts/(z - 1): w[k+1] = w[k] + e[k],
%   u[k] = Ki*Ts*w[k] + (Kp + Ki*Ts/2)*e[k]. rho = max |pole|: stable when rho < 1.
    D = Kp + Ki*Ts/2;
    n = size(Ad, 1);
    Acl = [Ad - Bd*D*Cd, Bd*Ki*Ts;
           -Cd,          1];
    poles = eig(Acl);
    rho = max(abs(poles));
    assert(size(Acl, 1) == n + 1);
end
