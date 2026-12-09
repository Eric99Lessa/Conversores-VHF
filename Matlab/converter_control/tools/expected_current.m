function y = expected_current(t, t_ref, IL_ref, Kp, Ki, prefilter)
%EXPECTED_CURRENT Designed response of the feedback linearization: perfect cancellation and pole placement.
%   y = EXPECTED_CURRENT(t, t_ref, IL_ref, Kp, Ki): the current at times t (s) when the law
%   cancels the plant exactly, IL_dot = Kp*e + Ki*int(e), e = r_f - IL, and the reference
%   prefilter (controller_settings RefPrefilter, pole Ki/Kp) cancels the PI's zero:
%       IL/r = Ki/(s^2 + Kp*s + Ki)   (wn^2 = Ki, 2*zeta*wn = Kp)
%   r is IL_ref (held between the times t_ref, as the controller sees it, e.g. res.est.IL_ref),
%   starting in steady state at IL_ref(1). Continuous time: the 1 kHz hold and the sampling are
%   not in it. EXPECTED_CURRENT(..., false): without the prefilter, the PI's zero stays:
%       IL/r = (Kp*s + Ki)/(s^2 + Kp*s + Ki)
    if nargin < 6
        prefilter = true;
    end
    t = t(:);
    r = interp1(t_ref(:), IL_ref(:), t, 'previous', 'extrap');
    num = Ki;
    if ~prefilter
        num = [Kp, Ki];
    end
    sys = ss(tf(num, [1, Kp, Ki]));
    y = lsim(sys, r - r(1), t - t(1), 'foh') + r(1);
end
