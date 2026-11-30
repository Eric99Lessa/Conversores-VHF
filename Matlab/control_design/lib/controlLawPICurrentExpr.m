function [d_expr, Kp_i_sol, Ki_i_sol] = controlLawPICurrentExpr(X_dot)
%CONTROLLAWPICURRENTEXPR PI control law of the inductor currents and its gains.
%   [d_expr, Kp_i_sol, Ki_i_sol] = CONTROLLAWPICURRENTEXPR(X_dot)
%
%   X_dot: averaged model (order 0) from interleavedConverterModel.
%
%   One PI per phase, same gains for every phase:
%       d_k = Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k,   int_eIL_k_dot = IL_ref - IL_k
%   d is the model's input (the main switch, or the low IGBT when the model
%   was built with switch_mode = 1). No feedforward: the integrator holds the
%   equilibrium duty.
%
%   Inner-loop design: the load-side bus voltage (V_HV in the boost, V_LV in
%   the buck, see bus_sides) is frozen (it moves much slower than the
%   currents), so each phase is a 2nd-order system [IL_k; int_eIL_k] and the
%   phases are decoupled. The gains place its poles with paramGains (zeta, ts)
%   and depend on the operating point through dIL_dot/dd, which is V_HV + VD in
%   every mode (boost: the load side, buck: the source side). The sign of the
%   gains follows dIL_dot/dd, so Kp_i, Ki_i come out negative when d is the low IGBT of a buck (switch_mode = 1).

    %% Recover symbolic variables used in X_dot
    recoverVarsExpr;
    n = length(X) - 1; % number of phases

    %%
    % V_load: load-side bus voltage (recoverVarsExpr)
    syms IL_ref real
    syms IL int_eIL [n 1] real
    syms Kp_i Ki_i real
    assumeAlso(V_load > 0);

    X_dot = subs(X_dot, X, [IL; V_load]);
    IL_dot = X_dot(1:n);

    %% Control law
    e_IL = IL_ref - IL;
    d_expr = Kp_i*e_IL + Ki_i*int_eIL;

    %% Closed loop (V_load frozen): states [IL; int_eIL]
    syst = [subs(IL_dot, d, d_expr); e_IL];
    syst = simplify(syst);

    jac_cl = jacobian(syst, [IL; int_eIL]);
    jac_cl = simplify(jac_cl);

    %% Gains from the closed-loop eigenvalues
    eig_values = eig(jac_cl);
    eig_values = simplify(eig_values);
    [first_order, second_order, third_order] = classify_eigenvalues(eig_values);

    [sol] = paramGains(first_order, second_order, third_order);

    Kp_i_sol = simplify(sol.Kp_i);
    Ki_i_sol = simplify(sol.Ki_i);
end
