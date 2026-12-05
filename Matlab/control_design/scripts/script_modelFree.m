clear; clc; close all;

% Model-free feedback linearization of the inductor currents (current control only), on
% the ultra-local model of each phase:
%   IL_k_dot = F_k + alpha*d_k,   F_hat_k = IL_k_dot_est - alpha*d_k (estimated online)
%   d_k = (-F_hat_k + Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k)/alpha,   int_eIL_k_dot = IL_ref - IL_k
% Law and alpha from controlLawModelFreeExpr: with an exact F_hat the closed loop is the
% feedback linearization's, so its gains are FeedbackLinearization_gains (no gain file here).
% alpha = dIL_k/dd of the model of controlDesignModel, per converter (Boost, Buck,
% Bidirectional): the controller evaluates it with the measured voltages or once with the
% nominal ones. F_hat: modelFreeEstimatorCoeffs ("Algebraic" or "SavitzkyGolay" kernel).

n_phases = 3; % Number of phases (the law is the same for every phase)

convs = ["Boost" "Buck" "Bidirectional"];
duty_convs = cell(1, numel(convs));
alpha_convs = cell(1, numel(convs));
for k = 1:numel(convs)
    X_dot = controlDesignModel(convs(k), n_phases);
    [duty_convs{k}, alpha_convs{k}] = controlLawModelFreeExpr(X_dot);
end

% alpha: the same arguments in every file (the Bidirectional has no VD)
alpha_vars = num2cell(symvar([alpha_convs{:}, sym('VD')]));
saveDistinctExpressions(duty_convs, convs, "ModelFree", "ModelFree_duty", "duty");
saveDistinctExpressions(alpha_convs, convs, "ModelFree", "ModelFree_alpha", "alpha", Vars=alpha_vars);

%% Self-check of the F estimate: exact for a constant F and any held duty
Ts = 1/2e3;  m = 6;  F = 1.7e3;  alpha = 6e5;   % [A/s], [A/s per unit duty]: boost-like values
u = 0.4 + 0.2*rand(2*m, 1);                     % duties held between the samples
y = 3 + [0; cumsum(Ts*(F + alpha*u))];          % IL samples of IL_dot = F + alpha*u
for method = ["Algebraic", "SavitzkyGolay"]
    [c_y, c_d] = modelFreeEstimatorCoeffs(method, m, Ts);
    F_hat = c_y*y - alpha*(c_d*u);
    assert(abs(F_hat - F) < 1e-6*abs(F), "%s estimate of F is off: %g instead of %g", method, F_hat, F);
    fprintf("  F estimate (%s, m = %d): exact (error %.1e)\n", method, m, F_hat - F);
end
