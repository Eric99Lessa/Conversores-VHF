function [d_expr, alpha_expr] = controlLawModelFreeExpr(X_dot)
%CONTROLLAWMODELFREEEXPR Model-free feedback linearization of the inductor currents.
%   [d_expr, alpha_expr] = CONTROLLAWMODELFREEEXPR(X_dot)
%
%   X_dot: averaged model (order 0) from controlDesignModel.
%
%   Ultra-local model of each phase: IL_k_dot = F_k + alpha*d_k, where F_k lumps
%   everything else (voltages, R_L, VD, load, model errors) and is estimated online,
%   F_hat_k = IL_k_dot_est - alpha*d_k (modelFreeEstimatorCoeffs). The law
%       d_k = (-F_hat_k + Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k)/alpha,
%       int_eIL_k_dot = IL_ref - IL_k
%   is the feedback linearization's (controlLawFeedbackLinearizationExpr) with the
%   model's drift replaced by the estimate: with F_hat = F the closed loop is
%   IL_k_dot = Kp_i*e_k + Ki_i*int_eIL_k, so the FL's gains apply
%   (FeedbackLinearization_gains). Checked here symbolically for any alpha.
%
%   alpha_expr = dIL_k/dd of the model (the same for every phase), a function of the bus
%   voltages: the controller evaluates it with the measured voltages, or once with the
%   nominal ones (a constant alpha, the classic model-free choice; F_hat then also
%   absorbs the voltage variation). d is the model's input, the switched IGBT.

    %% Recover symbolic variables used in X_dot
    recoverVarsExpr;
    n = length(X) - 1; % number of phases

    syms IL_ref real
    syms IL int_eIL F_hat [n 1] real
    syms Kp_i Ki_i alpha_IL positive   % alpha_IL: alpha (a MATLAB function name)

    X_dot = subs(X_dot, X, [IL; V_load]);   % V_load: load-side bus voltage (recoverVarsExpr)
    IL_dot = X_dot(1:n);

    %% Ultra-local model: the duty gain of the model
    b = simplify(diag(jacobian(IL_dot, d)));    % IL_k_dot = a_k + b_k*d_k
    assert(all(isAlways(b == b(1))), "controlLawModelFreeExpr: the duty gain differs between phases.");
    alpha_expr = b(1);

    %% Control law
    e_IL = IL_ref - IL;
    d_expr = (-F_hat + Kp_i*e_IL + Ki_i*int_eIL)/alpha_IL;

    %% Check: with F_hat = F, the true lumped term for this alpha, the loop is the FL's
    a = simplify(IL_dot - b.*d);
    F = a + (b - alpha_IL).*d;                  % IL_dot = F + alpha*d for any alpha
    d_cl = solve(d == subs(d_expr, F_hat, F), d, IgnoreProperties=true);   % no 0 < d < 1 filter
    d_cl = arrayfun(@(k) d_cl.(char(d(k))), (1:n).');
    IL_dot_cl = subs(IL_dot, d, d_cl);
    assert(all(isAlways(simplify(IL_dot_cl - (Kp_i*e_IL + Ki_i*int_eIL)) == 0)), ...
           "controlLawModelFreeExpr: the closed loop is not the feedback linearization's.");
end
