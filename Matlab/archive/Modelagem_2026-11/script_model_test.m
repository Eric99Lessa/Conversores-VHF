clear; clc; close all;
dictionaries;
save_expr = false;

%% 
ns_phases = 1; %1:3;
order_approx = 0; % Approximation order

convs = ["Boost" "Buck" "Bidirectional"];
coeffs_IL_ref = cell(1, numel(convs));   % one cell per converter
d_ref_convs = cell(1, numel(convs));

for k = 1:numel(convs)
    conv = convs(k);

    % Number of coefficient columns depends on the converter
    if conv == "Buck"
        n_coeffs = 2;
    else                                  % Boost, Bidirectional
        n_coeffs = 3;
    end

    coeffs_IL_ref{k} = sym(zeros(numel(ns_phases), n_coeffs));
    d_ref_convs{k} = sym(zeros(numel(ns_phases), 1));
    for i = 1:numel(ns_phases)
        n_phases = ns_phases(i);

        [X_dot] = interleavedConverterModel(n_phases, order_approx, conv);

        [IL_ref, d_ref, c] = refExpr(X_dot);

        coeffs_IL_ref{k}(i, :) = c;       % c must have n_coeffs elements
        d_ref_convs{k}(i) = d_ref;
    end
end
% if save_expr
%     matlabFunction(IL_ref, 'File', "IL_ref_expr", 'Optimize', false);
%     matlabFunction(d_ref, 'File', "d_ref_expr", 'Optimize', false);
% end