function [kappa, c_on] = tri_dcm_pulse(tp, d, v_on, v_off)
%TRI_DCM_PULSE Exact DCM current pulse of one phase with the leg's resistances (exponential segments).
%   [kappa, c_on] = TRI_DCM_PULSE(tp, d, v_on, v_off): the current (z = i_dir IL) rises from 0 over
%   a = d T under v_on (resistance R_on = -(pL(1) + qL(1))), falls under -v_off (R_off = -pL(1))
%   to 0 at t_f, then idles; voltages held over the period. Areas:
%     A_on  = v_on L/R_on^2 (x + expm1(-x)),   x = R_on a/L       (= v_on a^2/(2L) at R = 0)
%     i_pk  = v_on/R_on (-expm1(-x))
%     A_off = v_off L/R_off^2 (y - log1p(y)),  y = R_off i_pk/v_off,  t_f = L/R_off log1p(y)
%   kappa = (A_on + A_off)/(i_pk,lin (a + t_f)/2), i_pk,lin = v_on a/L: the ratio of the exact area to
%   the straight-segment triangle with the same times, which scales Sun et al.'s constraint
%   (z0 T = kappa i_pk,lin (d + d2) T/2): with it the averaged DCM rows' steady state is the exact one
%   (the mean equation L dz0/dt = d v_on - d2 v_off - <R z> is exact for any shape). 1 at R = 0.
%   c_on = A_on/(v_on T): the charge of the on-interval per volt (linear in v_on; no z0).

    L = tp.L;  a = d*tp.T;
    R_on = -(tp.pL(1) + tp.qL(1));
    R_off = -tp.pL(1);
    x = R_on*a/L;
    c_on = a^2/(2*L*tp.T)*f_area_on(x);
    kappa = 1;
    if v_on > 0 && v_off > 0 && d > 0
        i_lin = v_on*a/L;
        i_pk = i_lin*f_peak(x);
        y = R_off*i_pk/v_off;
        t_f = L*i_pk/v_off*f_fall(y);
        A_off = L*i_pk^2/(2*v_off)*f_area_off(y);
        kappa = (c_on*v_on*tp.T + A_off)/(i_lin*(a + t_f)/2);
    end
end

% Ratios to the R = 0 values, with series near 0 (cancellation)
function f = f_peak(x)          % (-expm1(-x))/x
    if abs(x) < 1e-3, f = 1 - x/2 + x^2/6; else, f = -expm1(-x)/x; end
end
function f = f_area_on(x)       % 2 (x + expm1(-x))/x^2
    if abs(x) < 1e-3, f = 1 - x/3 + x^2/12; else, f = 2*(x + expm1(-x))/x^2; end
end
function f = f_fall(y)          % log1p(y)/y
    if abs(y) < 1e-3, f = 1 - y/2 + y^2/3; else, f = log1p(y)/y; end
end
function f = f_area_off(y)      % 2 (y - log1p(y))/y^2
    if abs(y) < 1e-3, f = 1 - 2*y/3 + y^2/2; else, f = 2*(y - log1p(y))/y^2; end
end
