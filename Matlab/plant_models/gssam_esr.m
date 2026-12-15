function [A, B] = gssam_esr(A, B, nph, nh, C, R_load, ESR, Pr, L)
%GSSAM_ESR Harmonic (GSSAM) matrices with the load-side capacitor's ESR.
%   [A, B] = GSSAM_ESR(A, B, nph, nh, C, R_load, ESR) takes x_dot = A x + B u of a GSSAM without ESR
%   (gssam_matrices, dcm_harmonic_matrices: nph current blocks, then the bus block, nh real
%   coefficients each; u = [V_src; VD; I_load]) and returns it with the bus block as the
%   capacitor's own voltage v_C, the bus voltage being (gssam_bus)
%       V = g*(v_C + ESR*(sum_j M_j x_j - I_load)),   g = 1/(1 + ESR/R_load),   M_j = C*A_Vj
%   (M_j x_j: phase j's current into the bus, in harmonics). Without ESR the currents see V = v_C;
%   with it they see V, and the capacitor gets i_C = g*(sum_j M_j x_j - I_load - v_C/R_load):
%       A_ij += g*ESR*C*A_iV*A_Vj,  A_iV -> g*A_iV,  A_Vj -> g*A_Vj,  A_VV -> A_VV + (1 - g)/(C R_load)*I
%       B_i,Iload += g*ESR*C*A_iV*B_V,Iload,  B_V,Iload -> g*B_V,Iload
%   Pr, L (optional): the exact blocks of the product cv_i*cc_j (esr_products) and the inductance:
%   A_ij += g*ESR*Pr_ij/L in place of the product of the truncated blocks C*A_iV*A_Vj, which loses
%   the product's mean (esr_products).
%   ESR = 0 returns A, B unchanged. Code-generation compatible.

    if ESR == 0
        return
    end
    g = 1/(1 + ESR/R_load);
    rV = nph*nh + (1:nh);
    AiV = zeros(nh, nh, nph);
    AVj = zeros(nh, nh, nph);
    for i = 1:nph
        r = (i - 1)*nh + (1:nh);
        AiV(:, :, i) = A(r, rV);
        AVj(:, :, i) = A(rV, r);
    end
    bV = B(rV, 3);
    for i = 1:nph
        ri = (i - 1)*nh + (1:nh);
        for j = 1:nph
            rj = (j - 1)*nh + (1:nh);
            if nargin > 7
                A(ri, rj) = A(ri, rj) + g*ESR*Pr(:, :, i, j)/L;
            else
                A(ri, rj) = A(ri, rj) + g*ESR*C*AiV(:, :, i)*AVj(:, :, j);
            end
        end
        A(ri, rV) = g*AiV(:, :, i);
        A(rV, ri) = g*AVj(:, :, i);
        B(ri, 3) = B(ri, 3) + g*ESR*C*AiV(:, :, i)*bV;
    end
    A(rV, rV) = A(rV, rV) + (1 - g)/(C*R_load)*eye(nh);
    B(rV, 3) = g*bV;
end
