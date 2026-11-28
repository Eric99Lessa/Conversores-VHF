function x_avg = period_average(t, x, T, t_eval)
%PERIOD_AVERAGE Moving average of a signal over one period T.
%   x_avg = PERIOD_AVERAGE(t, x, T, t_eval) returns, for each time in t_eval,
%   the mean of x over [t_eval - T, t_eval]. Works with non-uniform samples
%   (variable-step solvers): the integral is computed with cumtrapz.
%   x can have several columns. Points with t_eval - T < t(1) are NaN.

    t = t(:);
    t_eval = t_eval(:);
    if isrow(x)
        x = x(:);
    end

    % Remove repeated time stamps (zero-crossing events) before interpolating
    [t, iu] = unique(t, 'last');
    x = x(iu, :);

    F = cumtrapz(t, x);
    F_end = interp1(t, F, t_eval, 'linear');
    F_start = interp1(t, F, t_eval - T, 'linear');
    x_avg = (F_end - F_start)/T;
end
