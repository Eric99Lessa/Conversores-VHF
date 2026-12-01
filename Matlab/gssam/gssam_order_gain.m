function [g, best] = gssam_order_gain(metrics, options)
%GSSAM_ORDER_GAIN Marginal gain of each GSSAM order: error reduction per added execution time.
%   [g, best] = GSSAM_ORDER_GAIN(metrics) uses the compare_gssam table (one row per order, in
%   increasing order) and returns, per order:
%     exec_fit   execution time from a straight-line fit exec_time = a + b*n_states [s]. The
%                measured differences between orders (hundredths of a second) are below the
%                timing noise of one run, so Delta(exec_time) is often negative; the fit
%                gives the trend.
%     gain_V, gain_IL   -Delta(ripple_final_err)/Delta(exec_fit) from the previous order
%                [percentage points of ripple error per second of execution]: what the step
%                to this order buys per second it costs. NaN for the first order.
%   best: per signal (V, IL), the highest order whose step still gains at least GainMin;
%   best.order is the larger of the two (the order to use when both signals matter).
%   best.converged is false when that is the highest order tested (gains continue: test
%   higher orders).
%
%   GSSAM_ORDER_GAIN(metrics, GainMin=g_min) sets the threshold (default 1 %-point/s).
%   The execution time is that of the study's run (p.t_end simulated): for another run
%   length the gains scale with it.

    arguments
        metrics table
        options.GainMin (1,1) double {mustBePositive} = 1
    end

    n = metrics.n_states;
    c = polyfit(n, metrics.exec_time, 1);
    exec_fit = polyval(c, n);
    err = [metrics.ripple_final_err_V, metrics.ripple_final_err_IL];
    gain = [nan(1, 2); -diff(err)./diff(exec_fit)];

    g = table(metrics.order, n, metrics.exec_time, exec_fit, err(:, 1), err(:, 2), gain(:, 1), gain(:, 2), ...
        'VariableNames', ["order", "n_states", "exec_time", "exec_fit", "ripple_final_err_V", ...
                          "ripple_final_err_IL", "gain_V", "gain_IL"]);
    g.Properties.VariableUnits = ["", "", "s", "s", "% ripple", "% ripple", "%-pt/s", "%-pt/s"];
    g.Properties.UserData = struct('fit', c, 'gain_min', options.GainMin);

    best = struct('gain_min', options.GainMin);
    for s = ["V", "IL"]
        k = find(g.("gain_" + s) >= options.GainMin, 1, 'last');
        if isempty(k)
            k = 1;
        end
        best.(s) = g.order(k);
    end
    best.order = max(best.V, best.IL);
    best.converged = best.order < g.order(end);
end
