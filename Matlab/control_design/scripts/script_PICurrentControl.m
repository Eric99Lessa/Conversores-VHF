clear; clc; close all;

% PI control of the inductor currents (one PI per phase, same gains):
%   d_k = Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k
% Gains from controlLawPICurrentExpr (inner loop, load-side bus voltage frozen), as functions
% of zeta, ts and the operating point.

n_phases = 3; % Number of phases
order_approx = 0; % Approximation order

save_expr_conv = true;
save_expr = false;

enums;

%%

duty = piecewise(sym(1) == sym(1), 0);
Kp_i = piecewise(sym(1) == sym(1), 0);
Ki_i = piecewise(sym(1) == sym(1), 0);

% Bidirectional: buck model described by the low IGBT (switch_mode = 1, NC),
% as in the GSSAM and the firmware's complementary MCPWM
convs = ["Boost" "Buck" "Bidirectional"];
duty_convs = cell(1, numel(convs));
gains_convs = cell(1, numel(convs));
for k = 1:numel(convs)
    conv = convs(k);
    if conv == "Bidirectional"
        model_conv = "Buck";
        sw_mode = map_switch("NC");
    else
        model_conv = conv;
        sw_mode = map_switch("NO");
    end
    X_dot = interleavedConverterModel(n_phases, order_approx, model_conv, sw_mode);

    [duty_conv, Kp_i_conv, Ki_i_conv] = controlLawPICurrentExpr(X_dot);

    syms converter switch_mode

    [~, duty_conv] = equivalentExpressions(duty_conv);

    cond = converter == map_conv(model_conv) & switch_mode == sw_mode;
    duty = piecewise(cond, duty_conv, duty);
    Kp_i = piecewise(cond, Kp_i_conv, Kp_i);
    Ki_i = piecewise(cond, Ki_i_conv, Ki_i);

    duty_convs{k} = duty_conv;
    gains_convs{k} = [Kp_i_conv; Ki_i_conv];
end

% One file per distinct expression: a single PICurrent_duty.m if every
% converter gives the same law, otherwise one per group of equal cases
if save_expr_conv
    saveDistinctExpressions(duty_convs, convs, "PICurrent", "PICurrent_duty", "duty");
    saveDistinctExpressions(gains_convs, convs, "PICurrent", "PICurrent_gains", "gains_expr");
end

%% Salva as expressoes (copie e cole)
if save_expr
    matlabFunction(duty, ...
         'Outputs', {'duty'}, ...
         'File', generated_file("PICurrent", "PICurrent_duty"), 'Optimize', false); %#ok<*UNRCH>

    gains = [Kp_i; Ki_i];
    matlabFunction(gains, ...
         'Outputs', {'gains_expr'}, ...
         'File', generated_file("PICurrent", "PICurrent_gains"), 'Optimize', false);
end
