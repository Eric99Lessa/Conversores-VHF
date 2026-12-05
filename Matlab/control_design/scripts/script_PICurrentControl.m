clear; clc; close all;

% PI control of the inductor currents (one PI per phase, same gains):
%   d_k = Kp_i*(IL_ref - IL_k) + Ki_i*int_eIL_k
% Gains from controlLawPICurrentExpr (inner loop, load-side bus voltage frozen), as functions
% of zeta, ts and the operating point. One law per converter (the firmware's PWM modes), on the
% model of controlDesignModel: Boost, Buck, Bidirectional (low IGBT, either power flow).

n_phases = 3; % Number of phases

convs = ["Boost" "Buck" "Bidirectional"];
duty_convs = cell(1, numel(convs));
gains_convs = cell(1, numel(convs));
for k = 1:numel(convs)
    X_dot = controlDesignModel(convs(k), n_phases);
    [duty_conv, Kp_i_conv, Ki_i_conv] = controlLawPICurrentExpr(X_dot);
    [~, duty_conv] = equivalentExpressions(duty_conv);
    duty_convs{k} = duty_conv;
    gains_convs{k} = [Kp_i_conv; Ki_i_conv];
end

% One file per distinct expression: a single file if every converter gives the same law,
% otherwise one per group of equal cases. The gains take the same arguments in every case
% (current_control_gains), VD included (not used by the Bidirectional)
syms L R_L VD V_HV ts zeta
saveDistinctExpressions(duty_convs, convs, "PICurrent", "PICurrent_duty", "duty");
saveDistinctExpressions(gains_convs, convs, "PICurrent", "PICurrent_gains", "gains_expr", ...
                        Vars={L, R_L, VD, V_HV, ts, zeta});
