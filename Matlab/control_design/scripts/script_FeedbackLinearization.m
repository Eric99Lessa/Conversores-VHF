clear; clc; close all;

% Feedback linearization of the inductor currents (current control only):
%   d_k = (-a_k + Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k)/b_k,   IL_k_dot = a_k + b_k*d_k
%   int_eIL_k_dot = IL_ref - IL_k   (integral term: no steady-state error)
% Law and gains from controlLawFeedbackLinearizationExpr, as functions of zeta, ts and the
% measured states. One law per converter (the firmware's PWM modes), on the model of
% controlDesignModel: Boost, Buck, Bidirectional (low IGBT, either power flow).

n_phases = 3; % Number of phases (the law is the same for every phase)

convs = ["Boost" "Buck" "Bidirectional"];
duty_convs = cell(1, numel(convs));
gains_convs = cell(1, numel(convs));
for k = 1:numel(convs)
    X_dot = controlDesignModel(convs(k), n_phases);
    [duty_conv, Kp_i_conv, Ki_i_conv] = controlLawFeedbackLinearizationExpr(X_dot);
    [~, duty_conv] = equivalentExpressions(duty_conv);
    duty_convs{k} = duty_conv;
    gains_convs{k} = [Kp_i_conv; Ki_i_conv];
end

% One file per distinct expression: a single file if every converter gives the same
% expression, otherwise one per group of equal cases
saveDistinctExpressions(duty_convs, convs, "FeedbackLinearization", "FeedbackLinearization_duty", "duty");
saveDistinctExpressions(gains_convs, convs, "FeedbackLinearization", "FeedbackLinearization_gains", "gains_expr");
