function m = filter_metrics(tk, x, x_true, t_steps, t_ramp, derivative)
%FILTER_METRICS Per duty change: noise before it, error during and after it, delay of the estimate.
%   The delay is the time to 63 % of the reference's change: for a value from its level before
%   the change to its level before the next one; for a derivative (derivative = true) from its
%   level before the change (~0) to the plateau of the ramp (mean over the ramp's second half).
    e = x - x_true;
    k = numel(t_steps);
    t_step = t_steps(:);  bias = nan(k, 1);  noise_std = nan(k, 1);  step_rmse = nan(k, 1);  delay_ms = nan(k, 1);
    for j = 1:k
        ts = t_steps(j);
        pre = tk >= ts - 0.01 & tk < ts;
        stp = tk >= ts & tk < ts + t_ramp + 0.01;
        bias(j) = mean(e(pre), 'omitnan');
        noise_std(j) = std(e(pre), 'omitnan');
        step_rmse(j) = sqrt(mean(e(stp).^2, 'omitnan'));
        nxt = tk(end) + tk(2) - tk(1);
        if j < k, nxt = t_steps(j + 1); end
        before = mean(x_true(tk >= ts - 0.005 & tk < ts));
        if derivative
            nxt = ts + t_ramp;
            after = mean(x_true(tk >= ts + t_ramp/2 & tk < nxt));
        else
            after = mean(x_true(tk >= nxt - 0.005 & tk < nxt));
        end
        lvl = before + 0.63*(after - before);
        cross = @(y) tk(find(tk >= ts & tk < nxt & sign(after - before)*(y - lvl) >= 0, 1));
        tt = cross(x_true);  te = cross(x);
        if ~isempty(tt) && ~isempty(te) && abs(after - before) > 10*noise_std(j)
            delay_ms(j) = 1e3*(te - tt);
        end
    end
    m = table(t_step, bias, noise_std, step_rmse, delay_ms);
end
