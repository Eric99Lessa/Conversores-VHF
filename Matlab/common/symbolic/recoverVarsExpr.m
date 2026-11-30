%%
if exist('Expr_recover', 'var')
    vars = symvar(Expr_recover);
else
    vars = symvar(X_dot);
end

% Create them as individual symbols first
syms(vars(:));

% Physical parameters: L, R_L, VD, the load-side capacitance (C_LV / C_HV) and
% the source-side bus voltage (V_LV / V_HV), whichever are in the expression
positive_vars = vars(ismember(string(vars), ["C_LV" "C_HV" "L" "R_L" "VD" "V_LV" "V_HV"]));
real_vars = setxor(vars, positive_vars);
assume(real_vars(:), 'real');
assume(positive_vars(:), 'positive');

% Group variables by base name and reconstruct arrays
var_names = arrayfun(@char, vars, 'UniformOutput', false);

pattern = '.*\d$';
mask = regexp(var_names, pattern, 'once');
vars_ending_with_number_names = var_names(~cellfun('isempty', mask));

% Find variables with numeric suffixes (e.g., Xn1, Xn2, ...)
[base_names, ~, idx_b] = unique(regexprep(vars_ending_with_number_names, '\d+$', ''));
len_symbols = histcounts(idx_b);

for i = 1:length(base_names)
    base = base_names{i};
    if base == 'X'
        eval([base ' = sym(''' base ''', [' num2str(length(X_dot)) ' 1], "real");']);
    else
        eval([base ' = sym(''' base ''', [' num2str(len_symbols(i)) ' 1], "real");']);
        if base == 'd'
            assume([d > 0, d < 1])
        end
    end
end

% Buses named by side (bus_sides): the source-side voltage V_src is a symbol of
% the expression (V_LV in the boost, V_HV in the buck), the load side is the
% capacitor state X(end): V_load, its reference V_load_ref and capacitance C_load
% (V_HV, V_HV_ref, C_HV in the boost; V_LV, V_LV_ref, C_LV in the buck)
if any(string(vars) == "V_LV")
    V_src = sym('V_LV');
    V_load = sym('V_HV', 'real'); V_load_ref = sym('V_HV_ref', 'real'); C_load = sym('C_HV', 'positive');
elseif any(string(vars) == "V_HV")
    V_src = sym('V_HV');
    V_load = sym('V_LV', 'real'); V_load_ref = sym('V_LV_ref', 'real'); C_load = sym('C_LV', 'positive');
end
