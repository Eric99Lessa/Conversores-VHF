function [A, B] = tri_matrices(tp, d, mode, g)
%TRI_MATRICES Averaged model of the triangle plant: dx/dt = A x + B [V_src; VD; I_load].
%   [A, B] = TRI_MATRICES(tp, d, mode, g), x = [z_1..z_n; V_load], z = i_dir*IL. Per phase k, from
%   its last duty latch: d(k), mode(k) (1 CCM, 2 DCM) and g(k) = 2 v_off/(kappa v_on d T) [1/s] (DCM, held).
%   CCM (the order-0 GSSAM): L dz/dt = (pL + d qL) w, w = [z, V_load, V_src, VD]; the phase gives
%   (pC + d qC) z to the load-side capacitor.
%   DCM (Sun et al. 2001, full order, d2 = 2 L z/(kappa v_on d T) - d, kappa and v_off/v_on held: g, tri_dcm_pulse):
%     L dz/dt = d v_on - d2 v_off - (R_off z + (R_on - R_off) c_on v_on)
%             = d qL w0 - L g z + pL(1) z + qL(1) c_on v_on,  w0 = [0, V_load, V_src, VD],  v_on = (pL + qL) w0
%     capacitor: <(pC + u qC) z> = pC z + qC c_on v_on  (c_on v_on T: the exact on-interval charge)
%   (qL w0 = v_on + v_off: the switch-node step; R_on - R_off = -qL(1)). Linear in x for held g: exact step.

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
            A(k, k) = (pL(1) + dk*qL(1))/L;
            A(k, n + 1) = (pL(2) + dk*qL(2))/L;
            B(k, 1:2) = (pL(3:4) + dk*qL(3:4))/L;
            A(n + 1, k) = (tp.pC + dk*tp.qC)/C;
        end
    end
end
