function w = gssam_windows(p)
%GSSAM_WINDOWS Time windows of the GSSAM study, [t_start t_end] each.
%   w = GSSAM_WINDOWS(p) defines, from the duty update instant
%   t_upd = ceil(p.t_step/p.T_ctrl)*p.T_ctrl and p.t_end:
%
%   Comparison windows (compare_gssam), w.n_periods PWM periods each:
%     w.initial  initial steady state (duty p.d0), just before the update
%     w.step     right after the duty update
%     w.final    final steady state (duty p.d1)
%   The switching DC is a period average centred on each instant, so every
%   comparison window needs y up to T/2 after its end: initial and final
%   windows end T/2 before t_upd and t_end.
%
%   Figure windows (plot_gssam_comparison), one PWM period each:
%     w.plot_initial, w.plot_step (centred on t_upd), w.plot_final
%
%   w.log  where simulink/GSSAM_sim.slx saves y at every solver step (y_win):
%          all windows above plus T/2 of margin. Everywhere else y is saved
%          every p.log_decimation steps only.

    T = p.T;
    t_upd = ceil(p.t_step/p.T_ctrl)*p.T_ctrl;
    w.t_upd = t_upd;
    w.n_periods = 5;
    n = w.n_periods;

    w.initial = [t_upd - (n + 0.5)*T, t_upd - T/2];
    w.step    = [t_upd, t_upd + n*T];
    w.final   = [p.t_end - (n + 0.5)*T, p.t_end - T/2];

    w.plot_initial = [t_upd - 1.5*T, t_upd - T/2];
    w.plot_step    = [t_upd - T/2, t_upd + T/2];
    w.plot_final   = [p.t_end - T, p.t_end];

    w.log = [w.initial(1) - T/2, w.step(2) + T/2;      % initial + step windows (contiguous)
             w.final(1) - T/2,   p.t_end];
end
