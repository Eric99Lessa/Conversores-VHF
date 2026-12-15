function metrics = compare_models(gssam, sw, p)
%COMPARE_MODELS Accuracy of plant results against the switching (Simscape) simulation: the one metric.
%   metrics = COMPARE_MODELS(runs, sw, p), with runs a cell array of simulate_converter results of
%   any plant and sw the Simscape result (simulate_converter), returns a table with one row per run.
%   Both studies use it (run_plant_study, run_order_study), so their errors are the same numbers for
%   the same runs. How each run's DC and waveform are read:
%     GSSAM plants   y_dc (t_dc, IL_avg, V_avg: the DC states) and the dense windows win
%     other plants   the centred period average of their own samples as y_dc, their samples as win
%                    (sampled every T_sensor: PWL, Triangle, SPS, Simscape); the reference's period
%                    average then comes from Simscape interpolated at the same instants, so both
%                    means have the same quadrature (else ~1 mA of trapezoid error at T/30 is
%                    counted as the model's; the DCM study's rule, 2026-12-10)
%     averaged       (sampled slower than T/10: CasADi) their samples are the means: DC errors only,
%                    ripple errors NaN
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
%   The ripple errors compare both sides at the plant's own logged instants (#4, user 2026-12-14),
%   the RMS weighting each instant by the time it stands for (common_instant_error). Simscape is read
%   there linearly between its logged points: its solver steps plus a T/p.sw_log_spp grid (120 per
%   period), so its interpolation no longer cuts the ripple peaks (1.7 % of the buck's 60 kHz ripple
%   with the solver steps alone), and its steps fall on its switching edges. Reading the plant at
%   Simscape's instants instead would put them inside the plant's own interpolated edges: with the
%   ESR the bus voltage jumps there (21 mOhm x the phase current).
%
%   Windows (gssam_windows): initial steady state (before the update), step
%   (right after it) and final steady state; GSSAM y there comes from the
%   dense log (res.win, every solver step).
%
%   dc_err_*                RMS error of y_dc, whole run [V], [A]
%   dc_err_Vsrc             the same for the source-side bus voltage (the AC sources' rectifier bus) [V]
%   dc_init_err_*, dc_step_err_*  same, in the initial and step windows
%   ripple_init_err_*       RMS ripple error in the initial window, % of the
%                           switching ripple (peak-to-peak) of that window (duty d0)
%   ripple_step_err_IL      same right after the update, % of the final ripple (duty d1)
%   ripple_step_err_V       same right after the update, in volts (RMS): the load-side V ripple is
%                           tens of uV in the buck while the step moves its mean by tenths of a volt,
%                           so a % of the ripple reads ~3 % for every model, even SPS against
%                           Simscape (#5, 2026-12-14; user: report it in uV)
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
    src = "V_" + bus_sides(p);      % source-side bus voltage
    sw_dc = period_average(sw.t, [sw.IL(:, 1), sw.(V), sw.(src)], p.T, t_dc + p.T/2);   % centred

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

    gssam = cellfun(@(g) as_gssam(g, p, V, src), gssam, 'UniformOutput', false);
    n = numel(gssam);
    z = zeros(n, 1);
    order = z; n_states = z; sim_time = z;
    dc_err_IL = z; dc_err_V = z; dc_err_Vsrc = z; dc_init_err_IL = z; dc_init_err_V = z; dc_step_err_IL = z; dc_step_err_V = z;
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
        has_win = ~isempty(g.win);
        sim_time(k) = g.sim_time;
        if isfield(g, 'init_time'), init_time(k) = g.init_time; exec_time(k) = g.exec_time; end
        exec_time_main(k) = exec_time(k);
        if isfield(g, 'exec_times')
            exec_time_std(k) = g.exec_time_std;
            exec_time_main(k) = g.exec_time_main;
        end

        g_dc = @(t) [interp1(g.t_dc, g.IL_avg(:, 1), t), interp1(g.t_dc, g.(V + "_avg"), t), ...
                     interp1(g.t_dc, g.(src + "_avg"), t)];
        if has_win
            g_y = @(t) [interp1(g.win.t, g.win.IL(:, 1), t), interp1(g.win.t, g.win.(V), t)];
            g_avg = @(t) period_average(g.win.t, [g.win.IL(:, 1), g.win.(V)], p.T, t + p.T/2);   % centred
        else
            g_y = @(t) NaN(numel(t), 2);
            g_avg = g_y;
        end

        sw_at = @(t) period_average(sw.t, [sw.IL(:, 1), sw.(V), sw.(src)], p.T, t + p.T/2);   % centred
        if isfield(g, 'samples')        % sampled plant: Simscape's mean from the same instants
            ts = g.samples;
            sw_at = @(t) period_average(ts, interp1(sw.t, [sw.IL(:, 1), sw.(V), sw.(src)], ts), p.T, t + p.T/2);
        end
        if isfield(g, 'dc_grid')        % averaged plant: compare only at its own samples
            e = rms(g_dc(g.dc_grid) - sw_at(g.dc_grid));
        elseif isfield(g, 'samples')
            e = rms(g_dc(t_dc) - sw_at(t_dc));
        else
            e = rms(g_dc(t_dc) - sw_dc);
        end
        dc_err_IL(k) = e(1); dc_err_V(k) = e(2); dc_err_Vsrc(k) = e(3);

        r = struct(); e_dc = struct(); e_r = struct();
        for wn = names
            dc = g_dc(tw.(wn));  dc = dc(:, 1:2);
            r.(wn) = g_y(tw.(wn)) - g_avg(tw.(wn));    % same ripple operator as the switching side
            e_rip = rms(r.(wn) - sw_w.(wn).ripple);
            if has_win                                  % both sides at the same instants (#4)
                e_rip = common_instant_error(g, sw, V, w.(wn), p.T);
            end
            sw_ref = sw_w.(wn).dc;
            if isfield(g, 'samples')
                sw_ref = sw_at(tw.(wn));  sw_ref = sw_ref(:, 1:2);
            end
            e_dc.(wn) = rms(dc - sw_ref);
            if isfield(g, 'dc_grid')    % its samples inside the window only (none: NaN)
                tg = g.dc_grid(g.dc_grid >= w.(wn)(1) & g.dc_grid <= w.(wn)(2));
                e_dc.(wn) = NaN(1, 2);
                if ~isempty(tg)
                    e = rms(g_dc(tg) - sw_at(tg));
                    e_dc.(wn) = e(1:2);
                end
            end
            e_r.(wn) = 100*e_rip./norm.(wn);
        end
        e_r.step(2) = e_r.step(2)*norm.step(2)/100;     % the V one in volts (#5)
        dc_init_err_IL(k) = e_dc.initial(1); dc_init_err_V(k) = e_dc.initial(2);
        dc_step_err_IL(k) = e_dc.step(1);    dc_step_err_V(k) = e_dc.step(2);
        ripple_init_err_IL(k) = e_r.initial(1); ripple_init_err_V(k) = e_r.initial(2);
        ripple_step_err_IL(k) = e_r.step(1);    ripple_step_err_V(k) = e_r.step(2);
        ripple_final_err_IL(k) = e_r.final(1);  ripple_final_err_V(k) = e_r.final(2);

        if ~isempty(IL_prev) && has_win
            change_IL(k) = 100*max(abs(r.final(:, 1) - IL_prev))/ripple_final(1);
        end
        if has_win, IL_prev = r.final(:, 1); end
    end

    metrics = table(order, n_states, init_time, exec_time, exec_time_std, exec_time_main, sim_time, ...
        dc_err_V, dc_err_IL, dc_err_Vsrc, dc_init_err_V, dc_init_err_IL, dc_step_err_V, dc_step_err_IL, ...
        ripple_init_err_V, ripple_init_err_IL, ripple_step_err_V, ripple_step_err_IL, ...
        ripple_final_err_V, ripple_final_err_IL, change_IL);
    metrics.Properties.VariableUnits = [{'', '', 's', 's', 's', 's', 's'}, {'V', 'A', 'V'}, repmat({'V', 'A'}, 1, 2), ...
        repmat({'% ripple'}, 1, 2), {'V', '% ripple'}, repmat({'% ripple'}, 1, 3)];
    metrics.Properties.UserData = struct('ripple_IL', ripple_final(1), 'ripple_V', ripple_final(2), ...
        'ripple_init_IL', ripple_init(1), 'ripple_init_V', ripple_init(2), 'V_side', V_side, ...
        'switching_time', sw.sim_time, 'switching_init', sw.init_time, 'switching_exec', sw.exec_time);
end

function g = as_gssam(r, p, V, src)
% a result of any plant in the GSSAM result's form (t_dc, IL_avg, <V>_avg, win, order, n_states)
    if ~isfield(r, 'order'), r.order = NaN; end
    if ~isfield(r, 'n_states'), r.n_states = NaN; end
    g = r;
    if isfield(r, 't_dc')                              % GSSAM plants
        if ~isfield(r, 'win'), g.win = []; end
        return
    end
    if median(diff(r.t)) > p.T/10                      % averaged plant: its samples are the means
        g.t_dc = r.t;
        g.IL_avg = r.IL;
        g.(V + "_avg") = r.(V);
        g.(src + "_avg") = r.(src);
        g.dc_grid = r.t(r.t >= p.T & r.t <= p.t_end - p.T);
        g.win = [];
    else                                               % sampled plant: centred period mean at its samples
        k = r.t >= r.t(1) + p.T/2 & r.t <= r.t(end) - p.T/2;
        g.t_dc = r.t(k);
        m = period_average(r.t, [r.IL, r.(V), r.(src)], p.T, g.t_dc + p.T/2);
        g.IL_avg = m(:, 1:end - 2);
        g.(V + "_avg") = m(:, end - 1);
        g.(src + "_avg") = m(:, end);
        g.samples = r.t;
        g.win = struct('t', r.t, 'IL', r.IL, char(V), r.(V));
    end
end

function e = common_instant_error(g, sw, V, win, T)
% RMS ripple error [IL, V] of the plant g against Simscape sw in the window win, both read at the plant's
% own instants (Simscape, logged at its solver steps plus a T/p.sw_log_spp grid, linear between them:
% its edges are where it switches). The ripple (y minus its centred period mean,
% trapezoid over the instants) of each side at each instant in win; the RMS weights each instant by the
% time it stands for (half its two gaps), so the instants a log adds at a switching event (ns apart)
% weigh nothing and a bus voltage that jumps at the edges (the ESR) is not spread between instants
    span = [win(1) - T, win(2) + T];
    in = @(t) t(t >= span(1) & t <= span(2));
    [tg, ig] = unique(g.win.t, 'last');
    [ts, is] = unique(sw.t, 'last');
    ti = in(tg);                               % the plant's own instants
    starts = [1; find(diff(tg) > T) + 1];      % the plant's log can be in blocks (gssam_windows.log):
    ends = [starts(2:end) - 1; numel(tg)];     %   the one holding the window
    b = find(tg(starts) <= win(1) & tg(ends) >= win(2), 1);
    blk = [tg(1), tg(end)];
    if ~isempty(b), blk = [tg(starts(b)), tg(ends(b))]; end
    ti = ti(ti >= max(blk(1), ts(1)) & ti <= min(blk(2), ts(end)));
    on = @(t, y) interp1(t, y, ti);
    yg = [on(tg, g.win.IL(ig, 1)), on(tg, g.win.(V)(ig))];
    ys = [on(ts, sw.IL(is, 1)), on(ts, sw.(V)(is))];
    k = ti >= win(1) & ti <= win(2);
    tk = ti(k);
    rip = @(y) y(k, :) - period_average(ti, y, T, tk + T/2);
    d = rip(yg) - rip(ys);
    wt = ([diff(tk); 0] + [0; diff(tk)])/2;
    e = sqrt(sum(wt.*d.^2, 1, 'omitnan')/sum(wt));
end
