function w = gssam_windows(p, t_change)
%GSSAM_WINDOWS Time windows of the GSSAM study, [t_start t_end] each.
%   w = GSSAM_WINDOWS(p, t_change) defines, from the first update after the change at
%   t_change, t_upd = ceil(t_change/p.T_ctrl)*p.T_ctrl, and p.t_end, the windows below.
%   t_change defaults to the duty step of p.duty_profile (its first change; the study's
%   duty_profiles(p, "step")); simulate_converter passes the reference's first change in
%   closed loop. Without a change (empty) only the final window is defined (t_upd NaN).
%
%   Comparison windows (compare_gssam), w.n_periods PWM periods each:
%     w.initial  initial steady state (duty p.d0), just before the update
%     w.step     right after the duty update
%     w.final    final steady state (the duty after the step)
%   The switching DC is a period average centred on each instant, so every
%   comparison window needs y up to T/2 after its end: initial and final
%   windows end T/2 before t_upd and t_end.
%
%   Figure windows (plot_gssam_comparison), one PWM period each:
%     w.plot_initial, w.plot_step (centred on t_upd), w.plot_final
%
%   w.log  where the GSSAM plant saves y at every solver step (y_win):
%          all windows above plus T of margin (T/2 for the centred average, and the
%          logger of the exact step can start one step h late when the window's start
%          falls on a step boundary: 2026-12-13, the final window's first T/3). Everywhere
%          else y is saved every p.log_decimation steps only.

    arguments
        p (1,1) struct
        t_change double = first_duty_change(p)
    end
    T = p.T;
    if isempty(t_change)
        w = struct('t_upd', NaN, 'n_periods', 5);
        w.final = [p.t_end - (w.n_periods + 0.5)*T, p.t_end - T/2];
        w.plot_final = [p.t_end - T, p.t_end];
        w.log = [w.final(1) - T, p.t_end];
        return
    end
    t_upd = ceil(t_change/p.T_ctrl)*p.T_ctrl;
    w.t_upd = t_upd;
    w.n_periods = 5;
    n = w.n_periods;

    w.initial = [t_upd - (n + 0.5)*T, t_upd - T/2];
    w.step    = [t_upd, t_upd + n*T];
    w.final   = [p.t_end - (n + 0.5)*T, p.t_end - T/2];

    w.plot_initial = [t_upd - 1.5*T, t_upd - T/2];
    w.plot_step    = [t_upd - T/2, t_upd + T/2];
    w.plot_final   = [p.t_end - T, p.t_end];

    w.log = [w.initial(1) - T, w.step(2) + T/2;        % initial + step windows (contiguous)
             w.final(1) - T,   p.t_end];
end

function t = first_duty_change(p)
%FIRST_DUTY_CHANGE Time of the first change of p.duty_profile ([] without one).
    t = [];
    if isfield(p, 'duty_profile') && numel(p.duty_profile.t) > 1
        t = p.duty_profile.t(2);
    end
end
