function [g, best] = gssam_order_gain(metrics, options)
%GSSAM_ORDER_GAIN Marginal gain of each GSSAM order: error reduction per added operation.
%   [g, best] = GSSAM_ORDER_GAIN(metrics) uses the compare_gssam table (one row per order,
%   in increasing order) with the operation count of gssam_ops (column ops [flop]) and
%   returns, per order:
%     ops        floating-point operations of the run [Gflop] (gssam_ops: steps and matrix
%                updates; the same on any machine, unlike the execution time)
%     exec_time  measured execution time [s], for reference only
%     gain_V, gain_IL   -Delta(ripple_final_err)/Delta(ops) from the previous order
%                [percentage points of ripple error per Gflop]: what the step to this
%                order buys per operation it costs. NaN for the first order.
%   best: per signal (V, IL), the highest order whose step still gains at least GainMin;
%   best.order is the larger of the two (the order to use when both signals matter).
%   best.converged is false when that is the highest order tested (gains continue: test
%   higher orders).
%
%   GSSAM_ORDER_GAIN(metrics, GainMin=g_min) sets the threshold (default 0.05 %-point per
%   Gflop, about the earlier 1 %-point per second of execution at the 20-27 Gflop/s this
%   PC reaches). The operations are those of the study's run (p.t_end simulated, its duty
%   updates): for another run the gains scale with its cost.

    arguments
        metrics table
        options.GainMin (1,1) double {mustBePositive} = 0.05
    end
    if ~ismember('ops', metrics.Properties.VariableNames)
        error("gssam_order_gain:noOps", "metrics has no ops column: add it with gssam_ops(metrics, p).");
    end

    ops = metrics.ops/1e9;
    err = [metrics.ripple_final_err_V, metrics.ripple_final_err_IL];
    gain = [nan(1, 2); -diff(err)./diff(ops)];

    g = table(metrics.order, metrics.n_states, ops, metrics.exec_time, err(:, 1), err(:, 2), ...
        gain(:, 1), gain(:, 2), 'VariableNames', ["order", "n_states", "ops", "exec_time", ...
        "ripple_final_err_V", "ripple_final_err_IL", "gain_V", "gain_IL"]);
    g.Properties.VariableUnits = ["", "", "Gflop", "s", "% ripple", "% ripple", "%-pt/Gflop", "%-pt/Gflop"];
    g.Properties.UserData = struct('gain_min', options.GainMin);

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
