function [d_expr, Kp_i_sol, Ki_i_sol] = controlLawFeedbackLinearizationExpr(X_dot)
%CONTROLLAWFEEDBACKLINEARIZATIONEXPR Feedback linearization of the inductor currents and its gains.
%   [d_expr, Kp_i_sol, Ki_i_sol] = CONTROLLAWFEEDBACKLINEARIZATIONEXPR(X_dot)
%
%   X_dot: averaged model (order 0) from interleavedConverterModel.
%
%   Each phase current is affine in its duty, IL_k_dot = a_k + b_k*d_k. The law
%       d_k = (-a_k + Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k)/b_k,
%       int_eIL_k_dot = IL_ref - IL_k
%   cancels the phase dynamics and imposes
%       IL_k_dot = Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k.
%   The integral term removes the steady-state error left by model mismatch
%   (R_L, VD, L, sensor offsets), which the cancellation alone does not.
%   Same error convention as the PI law (controlLawPICurrentExpr).
%   Current control only: IL_ref is an input (no outer voltage loop). d is the
%   model's input (the main switch, or the low IGBT when the model was built
%   with switch_mode = 1). The law uses the measured load-side bus voltage
%   (V_load from recoverVarsExpr: V_HV in the boost, V_LV in the buck).
%
%   Gains from the closed-loop eigenvalues: per phase s^2 + Kp_i*s + Ki_i,
%   placed by paramGains (zeta, ts).

    %% Recover symbolic variables used in X_dot
    recoverVarsExpr;
    n = length(X) - 1; % number of phases

    %%
    syms IL_ref real
    syms IL int_eIL [n 1] real
    syms Kp_i Ki_i positive

    X_dot = subs(X_dot, X, [IL; V_load]);
    IL_dot = X_dot(1:n);

    %% Control law: cancel the dynamics of each phase, impose a PI
    e_IL = IL_ref - IL;
    b = diag(jacobian(IL_dot, d));                 % IL_k_dot = a_k + b_k*d_k
    a = simplify(IL_dot - b.*d);
    d_expr = simplify((-a + Kp_i*e_IL + Ki_i*int_eIL)./b);

    %% Closed loop (states [IL; int_eIL]) and gains
    syst = simplify([subs(IL_dot, d, d_expr); e_IL]);   % IL_dot = Kp_i*e_IL + Ki_i*int_eIL
    jac_cl = jacobian(syst, [IL; int_eIL]);
    eig_values = simplify(eig(jac_cl));
    [first_order, second_order, third_order] = classify_eigenvalues(eig_values);

    [sol] = paramGains(first_order, second_order, third_order);

    Kp_i_sol = simplify(sol.Kp_i);
    Ki_i_sol = simplify(sol.Ki_i);
end
