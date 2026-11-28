clear; clc; close all;
dictionaries;
save_expr = false;

%% 
ns_phases = 1; %1:3;
order_approx = 0; % Approximation order

convs = ["Boost" "Buck" "Bidirectional"];

for k = 1:numel(convs)
    conv = convs(k);

    for i = 1:numel(ns_phases)
        n_phases = ns_phases(i);

        [X_dot] = interleavedConverterModel(n_phases, order_approx, conv);

        [duty_conv] = controlLawCascadeExpr(X_dot);
    end
end
% if save_expr
%     matlabFunction(IL_ref, 'File', "IL_ref_expr", 'Optimize', false);
%     matlabFunction(d_ref, 'File', "d_ref_expr", 'Optimize', false);
% end