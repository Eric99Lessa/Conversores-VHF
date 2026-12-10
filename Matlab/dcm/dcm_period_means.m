function [tc, Y] = dcm_period_means(t, y, T, t_end)
%DCM_PERIOD_MEANS Means of a sampled signal over each period [kT, (k+1)T).
%   [tc, Y] = DCM_PERIOD_MEANS(t, y, T, t_end): t (column, increasing, any steps: the variable-step
%   output of a switching plant), y (rows at t, any columns). tc the period centres kT + T/2,
%   Y the means (trapezoidal integral of y, interpolated at the period boundaries).
    t = t(:);
    [t, iu] = unique(t);
    y = y(iu, :);
    n = floor((t_end - t(1))/T + 1e-9);
    tb = t(1) + (0:n).'*T;
    Ic = [zeros(1, size(y, 2)); cumtrapz(t, y)];
    Ic = Ic(2:end, :);
    Ib = interp1(t, Ic, tb, 'linear', 'extrap');
    Y = diff(Ib)/T;
    tc = tb(1:end - 1) + T/2;
end
