function metrics = compare_gssam(gssam, sw, p)
%COMPARE_GSSAM Accuracy of each GSSAM order against the switching simulation.
%   metrics = COMPARE_GSSAM(gssam, sw, p), with gssam a cell array of
%   simulate_converter GSSAM results and sw the switching_reference result, returns a
%   table with one row per order.
%
%   Each signal y (IL1 and V, the load-side bus voltage: V_HV in the boost, V_LV in
%   the buck, see bus_sides) is split into its DC component and its ripple:
%     y_dc(t)   GSSAM: the DC state (output y_dc of the model)
%               switching: mean of y over one PWM period centred on t,
%               [t - T/2, t + T/2] (period_average evaluated at t + T/2)
%     ripple(t) = y(t) - (mean of y over [t - T/2, t + T/2]), the same operator
%               for both models (also the GSSAM's ripple uses the centred period
%               average of its own y, not y_dc: while y curves, e.g. right after the
%               duty step, the period average differs from the DC state, ~0.14 mV in
%               the buck V_LV, which would be counted as ripple error; until
%               2026-12-01 this read ~195 % in the buck step window)
%   so the average-model error (order 0) and the ripple error are measured
%   separately, also during transients (the step response is in y_dc only).
%   Centred, not the trailing window [t - T, t] of the dynamic-phasor
%   definition: the GSSAM rebuilds y(t) = sum of x_k(t)*exp(j*k*w*t) with the
%   states taken at t, so its DC state has no delay. A trailing window lags a
%   ramp by half a period (after the duty step: ~1.2 mV in V, twice the
%   ripple), and that lag would be counted as ripple error.
%
%   Windows (gssam_windows): initial steady state (before the update), step
%   (right after it) and final steady state; GSSAM y there comes from the
%   dense log (res.win, every solver step).
%
%   dc_err_*                RMS error of y_dc, whole run [V], [A]
%   dc_init_err_*, dc_step_err_*  same, in the initial and step windows
%   ripple_init_err_*       RMS ripple error in the initial window, % of the
%                           switching ripple (peak-to-peak) of that window (duty d0)
%   ripple_step_err_*       same right after the update, % of the final ripple (duty d1)
%   ripple_final_err_*      same in the final window, % of the final ripple
%   change_IL               max change of the final IL ripple relative to the
%                           previous order, % of the ripple: when it is small,
%                           adding harmonics no longer changes the model
%   n_states, init_time (compile), exec_time (solver), sim_time (wall time of sim()) [s]
%   exec_time_std, exec_time_main [s]: with timing runs (simulate_converter TimingRuns) exec_time is
%                           the mean of the timing runs, exec_time_std their standard deviation
%                           and exec_time_main the main run's (part of sim_time); without them
%                           std is NaN and exec_time_main = exec_time
%   UserData: switching_time / _init / _exec [s]; ripple_IL, ripple_V (final),
%   ripple_init_IL, ripple_init_V [A], [V]; V_side ("LV" / "HV", side of V)

    w = gssam_windows(p);
    [~, V_side] = bus_sides(p);
    V = "V_" + V_side;              % field of the load-side bus voltage in sw and gssam
    pts_per_T = 400;

    % DC of the switching signals on a grid of one point per period (whole run)
    t_dc = (p.T/2:p.T:p.t_end - p.T/2).';
    sw_dc = period_average(sw.t, [sw.IL(:, 1), sw.(V)], p.T, t_dc + p.T/2);   % centred

    names = ["initial", "step", "final"];
    sw_w = struct(); tw = struct();
    for k = names
        tw.(k) = linspace(w.(k)(1), w.(k)(2), w.n_periods*pts_per_T).';
        y = [interp1(sw.t, sw.IL(:, 1), tw.(k)), interp1(sw.t, sw.(V), tw.(k))];
        sw_w.(k).dc = period_average(sw.t, [sw.IL(:, 1), sw.(V)], p.T, tw.(k) + p.T/2);
        sw_w.(k).ripple = y - sw_w.(k).dc;
    end
    pp = @(r) max(r) - min(r);
    ripple_final = pp(sw_w.final.ripple);       % [IL, V] peak-to-peak, duty d1
    ripple_init = pp(sw_w.initial.ripple);      % duty d0
    norm = struct('initial', ripple_init, 'step', ripple_final, 'final', ripple_final);

    n = numel(gssam);
    z = zeros(n, 1);
    order = z; n_states = z; sim_time = z;
    dc_err_IL = z; dc_err_V = z; dc_init_err_IL = z; dc_init_err_V = z; dc_step_err_IL = z; dc_step_err_V = z;
    ripple_init_err_IL = z; ripple_init_err_V = z; ripple_step_err_IL = z; ripple_step_err_V = z;
    ripple_final_err_IL = z; ripple_final_err_V = z;
    change_IL = nan(n, 1);
    init_time = nan(n, 1); exec_time = nan(n, 1); exec_time_std = nan(n, 1); exec_time_main = nan(n, 1);
    IL_prev = [];            % previous order's final IL ripple

    rms = @(e) sqrt(mean(e.^2, 1, 'omitnan'));
    for k = 1:n
        g = gssam{k};
        order(k) = g.order;
        n_states(k) = g.n_states;
        sim_time(k) = g.sim_time;
        if isfield(g, 'init_time'), init_time(k) = g.init_time; exec_time(k) = g.exec_time; end
        exec_time_main(k) = exec_time(k);
        if isfield(g, 'exec_times')
            exec_time_std(k) = g.exec_time_std;
            exec_time_main(k) = g.exec_time_main;
        end

        g_dc = @(t) [interp1(g.t_dc, g.IL_avg(:, 1), t), interp1(g.t_dc, g.(V + "_avg"), t)];
        g_y = @(t) [interp1(g.win.t, g.win.IL(:, 1), t), interp1(g.win.t, g.win.(V), t)];
        g_avg = @(t) period_average(g.win.t, [g.win.IL(:, 1), g.win.(V)], p.T, t + p.T/2);   % centred

        e = rms(g_dc(t_dc) - sw_dc);
        dc_err_IL(k) = e(1); dc_err_V(k) = e(2);

        r = struct(); e_dc = struct(); e_r = struct();
        for wn = names
            dc = g_dc(tw.(wn));
            r.(wn) = g_y(tw.(wn)) - g_avg(tw.(wn));    % same ripple operator as the switching side
            e_dc.(wn) = rms(dc - sw_w.(wn).dc);
            e_r.(wn) = 100*rms(r.(wn) - sw_w.(wn).ripple)./norm.(wn);
        end
        dc_init_err_IL(k) = e_dc.initial(1); dc_init_err_V(k) = e_dc.initial(2);
        dc_step_err_IL(k) = e_dc.step(1);    dc_step_err_V(k) = e_dc.step(2);
        ripple_init_err_IL(k) = e_r.initial(1); ripple_init_err_V(k) = e_r.initial(2);
        ripple_step_err_IL(k) = e_r.step(1);    ripple_step_err_V(k) = e_r.step(2);
        ripple_final_err_IL(k) = e_r.final(1);  ripple_final_err_V(k) = e_r.final(2);

        if ~isempty(IL_prev)
            change_IL(k) = 100*max(abs(r.final(:, 1) - IL_prev))/ripple_final(1);
        end
        IL_prev = r.final(:, 1);
    end

    metrics = table(order, n_states, init_time, exec_time, exec_time_std, exec_time_main, sim_time, ...
        dc_err_V, dc_err_IL, dc_init_err_V, dc_init_err_IL, dc_step_err_V, dc_step_err_IL, ...
        ripple_init_err_V, ripple_init_err_IL, ripple_step_err_V, ripple_step_err_IL, ...
        ripple_final_err_V, ripple_final_err_IL, change_IL);
    metrics.Properties.VariableUnits = [{'', '', 's', 's', 's', 's', 's'}, repmat({'V', 'A'}, 1, 3), ...
        repmat({'% ripple'}, 1, 7)];
    metrics.Properties.UserData = struct('ripple_IL', ripple_final(1), 'ripple_V', ripple_final(2), ...
        'ripple_init_IL', ripple_init(1), 'ripple_init_V', ripple_init(2), 'V_side', V_side, ...
        'switching_time', sw.sim_time, 'switching_init', sw.init_time, 'switching_exec', sw.exec_time);
end
