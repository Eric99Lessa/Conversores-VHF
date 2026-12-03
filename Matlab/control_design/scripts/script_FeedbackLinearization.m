clear; clc; close all;

% Feedback linearization of the inductor currents (current control only):
%   d_k = (-a_k + Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k)/b_k,   IL_k_dot = a_k + b_k*d_k
%   int_eIL_k_dot = IL_ref - IL_k   (integral term: no steady-state error)
% Law and gains from controlLawFeedbackLinearizationExpr, as functions of
% zeta, ts and the measured states.

n_phases = 3; % Number of phases (the law is the same for every phase)
order_approx = 0; % Approximation order

save_expr_conv = true;
save_expr = false;

enums;

%%

duty = piecewise(sym(1) == sym(1), 0);
Kp_i = piecewise(sym(1) == sym(1), 0);
Ki_i = piecewise(sym(1) == sym(1), 0);

% Bidirectional (complementary gates): the model of the orientation described by the low
% IGBT, as in the GSSAM and the MCPWM output A: boost as the single-switch boost (NO), buck
% with switch_mode = 1 (NC). The laws are in the model input u; the controller writes
% d_top = 1 - u (converter_mode)
convs = ["Boost" "Buck" "BoostBidirectional" "BuckBidirectional"];
duty_convs = cell(1, numel(convs));
gains_convs = cell(1, numel(convs));
for k = 1:numel(convs)
    conv = convs(k);
    model_conv = converter_mode(conv).converter;
    sw_mode = map_switch("NO");
    if conv == "BuckBidirectional"
        sw_mode = map_switch("NC");
    end
    X_dot = interleavedConverterModel(n_phases, order_approx, model_conv, sw_mode);

    [duty_conv, Kp_i_conv, Ki_i_conv] = controlLawFeedbackLinearizationExpr(X_dot);

    syms converter switch_mode

    [~, duty_conv] = equivalentExpressions(duty_conv);

    cond = converter == map_conv(model_conv) & switch_mode == sw_mode;
    duty = piecewise(cond, duty_conv, duty);
    Kp_i = piecewise(cond, Kp_i_conv, Kp_i);
    Ki_i = piecewise(cond, Ki_i_conv, Ki_i);

    duty_convs{k} = duty_conv;
    gains_convs{k} = [Kp_i_conv; Ki_i_conv];
end

% One file per distinct expression: a single file if every converter gives
% the same expression, otherwise one per group of equal cases
if save_expr_conv
    saveDistinctExpressions(duty_convs, convs, "FeedbackLinearization", "FeedbackLinearization_duty", "duty");
    saveDistinctExpressions(gains_convs, convs, "FeedbackLinearization", "FeedbackLinearization_gains", "gains_expr");
end

%% Salva as expressoes (copie e cole)
if save_expr
    matlabFunction(duty, ...
         'Outputs', {'duty'}, ...
         'File', generated_file("FeedbackLinearization", "FeedbackLinearization_duty_all"), 'Optimize', false); %#ok<*UNRCH>

    gains = [Kp_i; Ki_i];
    matlabFunction(gains, ...
         'Outputs', {'gains_expr'}, ...
         'File', generated_file("FeedbackLinearization", "FeedbackLinearization_gains_all"), 'Optimize', false);
end
