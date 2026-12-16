function [A, B] = tri_matrices(tp, d, mode, g)
%TRI_MATRICES Averaged model of the triangle plant: dx/dt = A x + B [V_src; VD; I_load].
%   [A, B] = TRI_MATRICES(tp, d, mode, g), x = [z_1..z_n; v_C], z = i_dir*IL, v_C the load-side
%   capacitor's own mean voltage (the bus: v_C + ESR*i_C, tri_step). Per phase k, from
%   its last duty latch: d(k), mode(k) (1 CCM, 2 DCM) and g(k) = 2 v_off/(kappa v_on d T) [1/s] (DCM, held).
%   CCM (the order-0 GSSAM): L dz/dt = (pL + d qL) w, w = [z, V_load, V_src, VD]; the phase gives
%   (pC + d qC) z to the load-side capacitor.
%   DCM (Sun et al. 2001, full order, d2 = 2 L z/(kappa v_on d T) - d, kappa and v_off/v_on held: g, tri_dcm_pulse):
%     L dz/dt = d v_on - d2 v_off - (R_off z + (R_on - R_off) c_on v_on)
%             = d qL w0 - L g z + pL(1) z + qL(1) c_on v_on,  w0 = [0, V_load, V_src, VD],  v_on = (pL + qL) w0
%     capacitor: <(pC + u qC) z> = pC z + qC c_on v_on  (c_on v_on T: the exact on-interval charge)
%   (qL w0 = v_on + v_off: the switch-node step; R_on - R_off = -qL(1)). Linear in x for held g: exact step.
%   Mode 3 (complementary, mean current against the power flow): CCM with tp.pLr, tp.qLr (#68).

    n = tp.n_phases;  L = tp.L;  C = tp.C;
    pL = tp.pL;  qL = tp.qL;
    A = zeros(n + 1);
    B = zeros(n + 1, 3);
    A(n + 1, n + 1) = -1/(C*tp.R_load);
    B(n + 1, 3) = -1/C;
    for k = 1:n
        dk = d(k);
        if mode(k) == 2
            [~, c_on] = tri_dcm_pulse(tp, dk, 0, 0);
            von = pL + qL;                         % v_on = von(2:4) w0(2:4)
            A(k, k) = pL(1)/L - g(k);
            A(k, n + 1) = (dk*qL(2) + qL(1)*c_on*von(2))/L;
            B(k, 1:2) = (dk*qL(3:4) + qL(1)*c_on*von(3:4))/L;
            A(n + 1, k) = tp.pC/C;
            c = tp.qC*c_on/C;
            A(n + 1, n + 1) = A(n + 1, n + 1) + c*(pL(2) + qL(2));
            B(n + 1, 1:2) = B(n + 1, 1:2) + c*(pL(3:4) + qL(3:4));
        else
            pk = pL;  qk = qL;
            if mode(k) == 3                        % current against the power flow (#68)
                pk = tp.pLr;  qk = tp.qLr;
            end
            A(k, k) = (pk(1) + dk*qk(1))/L;
            A(k, n + 1) = (pk(2) + dk*qk(2))/L;
            B(k, 1:2) = (pk(3:4) + dk*qk(3:4))/L;
            A(n + 1, k) = (tp.pC + dk*tp.qC)/C;
        end
    end
    % the capacitor's ESR: the last state is v_C, the bus mean g*(v_C + ESR*(i_in - I_load)) (gssam_esr), the
    % inductors' mean of cv_i(t)*cc_j(t) from the pulses' exact overlaps (esr_products, order 0: with d_i*d_j
    % instead, the boost's mean bus voltage was 44 mV off). DCM phases are taken as on / off over d / 1 - d,
    % and the V-dependent part of their i_in (qC c_on v_on) is left out of the bus algebra: small terms
    if tp.ESR > 0
        cvp = [tp.pL(2) + tp.qL(2), tp.pL(2)];  ccp = [tp.pC + tp.qC, tp.pC];
        t_on = tp.t0(:);
        Pr = esr_products([t_on, t_on + d(:)*tp.T], [d(:), 1 - d(:)]*tp.T, repmat(cvp, n, 1), ...
                          repmat(ccp, n, 1), 2*ones(n, 1), 0, tp.T);
        [A, B] = gssam_esr(A, B, n, 1, C, tp.R_load, tp.ESR, Pr, L);
    end
end
