function [mode, g, kappa] = tri_mode(tp, d, i0, z0, V_load, V_src)
%TRI_MODE Conduction mode of one phase for its next period, at its duty latch.
%   [mode, g, kappa] = TRI_MODE(tp, d, i0, z0, V_load, V_src): mode 1 CCM, 3 CCM with the mean current
%   against the power flow (z0 < 0, complementary gating: the rows tp.pLr, tp.qLr), 2 DCM (tp.dcm only: Low or High
%   gating, the current stops at zero). i0: the phase current (z = i_dir IL) at its pulse start (the
%   rebuilt waveform there), z0 its mean (the state). DCM when both
%     - the current reaches zero inside the period: with the voltages held, i0 + (v_on d - v_off (1 - d)) T/L
%       <= 0, v_on = (pL + qL) w0, v_off = -pL w0, w0 = [0, V_load, V_src, VD];
%     - the mean is low enough for the DCM averaged rows: Sun et al.'s d2 = 2 L z0/(kappa v_on d T) - d < 1 - d
%       (kappa: tri_dcm_pulse, the exact pulse area over the straight-segment one; 1 in CCM).
%   The mean alone takes a period that starts high right after a duty step up for DCM (buck 1 Ohm, iload:
%   0.71 A mean error after the step); the edge alone a current falling from high (boost 5 Ohm duty
%   down: 93 mA, vs 10 mA with both). In DCM g = 2 v_off/(kappa v_on d T) [1/s], the rate tri_matrices holds
%   over the period. A duty below 1e-6 counts as 1e-6.

    mode = 1;  g = 0;  kappa = 1;
    if ~tp.dcm
        mode = 1 + 2*(z0 < 0);                     % complementary: 3 = CCM against the power flow (tri_matrices, #68)
        return
    end
    if d >= 1
        return
    end
    w0 = [0; V_load; V_src; tp.VD];
    v_on = (tp.pL + tp.qL)*w0;
    v_off = -tp.pL*w0;
    if v_on <= 0 || v_off <= 0
        return
    end
    d = max(d, 1e-6);
    k_pulse = tri_dcm_pulse(tp, d, v_on, v_off);
    d2 = 2*tp.L*z0/(k_pulse*v_on*d*tp.T) - d;
    if i0 + (v_on*d - v_off*(1 - d))*tp.T/tp.L <= 0 && d2 < 1 - d
        mode = 2;
        kappa = k_pulse;
        g = 2*v_off/(kappa*v_on*d*tp.T);
    end
end
