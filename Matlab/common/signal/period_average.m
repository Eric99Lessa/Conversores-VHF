function [x_avg, t_c] = period_average(t, x, T, t_eval)
%PERIOD_AVERAGE Moving average of a signal over one period T.
%   x_avg = PERIOD_AVERAGE(t, x, T, t_eval) returns, for each time in t_eval,
%   the mean of x over [t_eval - T, t_eval]. Works with non-uniform samples
%   (variable-step solvers): the integral is computed with cumtrapz.
%   x can have several columns. Points with t_eval - T < t(1) are NaN.
%   [x_avg, t_c] = PERIOD_AVERAGE(t, x, T): the means over the consecutive whole periods
%   [t(1) + kT, t(1) + (k+1)T] that fit in [t(1), t(end)], and their centres t_c.

    t = t(:);
    if isrow(x)
        x = x(:);
    end
    if nargin < 4
        n = floor((t(end) - t(1))/T + 1e-9);
        t_eval = t(1) + (1:n).'*T;
    end
    t_eval = t_eval(:);
    t_c = t_eval - T/2;

    % Remove repeated time stamps (zero-crossing events) before interpolating
    [t, iu] = unique(t, 'last');
    x = x(iu, :);

    F = cumtrapz(t, x);
    F_end = interp1(t, F, t_eval, 'linear');
    F_start = interp1(t, F, t_eval - T, 'linear');
    x_avg = (F_end - F_start)/T;
end
