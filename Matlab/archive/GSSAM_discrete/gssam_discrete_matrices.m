function [Ad, Bd] = gssam_discrete_matrices(d, gssam_p)
%GSSAM_DISCRETE_MATRICES A_d, B_d of one model step, for the discrete GSSAM model.
%   [Ad, Bd] = GSSAM_DISCRETE_MATRICES(d, gssam_p) is called (as MATLAB code)
%   by the "Exact" block of simulink/GSSAM_sim_discrete.slx at each duty
%   update. gssam_p is the numeric parameter struct made by gssam_block_params:
%     gssam_p.numeric = 1  A(d), B(d) from gssam_matrices (numeric, any order)
%     gssam_p.numeric = 0  A(d), B(d) from the generated gssam_ss on the path
%   then [Ad, Bd] = zoh_discretize(A, B, Ts), Ts = gssam_p.Ts = T_ctrl: one step
%   covers a whole duty update interval (the duty is constant over it).

    if gssam_p.numeric
        [A, B] = gssam_matrices(d, gssam_p.order, gssam_block_params(gssam_p));
    else
        [A, B] = gssam_ss(d, gssam_p.L, gssam_p.C, gssam_p.R_L, gssam_p.R_load, gssam_p.T);
    end
    [Ad, Bd] = zoh_discretize(A, B, gssam_p.Ts);
end
