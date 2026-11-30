function [X_dot] = interleavedConverterModel(n_phases, order_approx, converter_str, switch_mode, R_load_on)
%INTERLEAVEDCONVERTERMODEL Generalized state-space averaged model (GSSAM) of an interleaved converter.
%   X_dot = INTERLEAVEDCONVERTERMODEL(n_phases, order_approx, converter_str, switch_mode, R_load_on)
%
%   States: for each inductor current and then the output voltage, the
%   Fourier coefficients [DC, cos(w t), sin(w t), ..., cos(N w t), sin(N w t)],
%   N = order_approx. order_approx = 0 is the classic averaged model.
%
%   Bus voltages are named by side (see bus_sides): V_LV and V_HV. The
%   source side is a constant input symbol (V_LV in the boost, V_HV in the
%   buck / bidirectional), the load side is the capacitor voltage, i.e. the
%   last state (V_HV in the boost, V_LV in the buck), with capacitance C_HV
%   (boost) or C_LV (buck). The source side is an ideal source, so its own
%   capacitor does not enter the model. The inductors are on the LV side.
%
%   R_load_on = false (default): load is the current source I_load only.
%   R_load_on = true: a load resistor R_load is kept in parallel with C
%   (I_load is still there; set it to 0 if not used), across the load-side bus.
    arguments
        n_phases, order_approx,
        converter_str = "", %
        switch_mode = 0,
        R_load_on (1,1) logical = false,
    end

    enums
    if ~isKey(map_conv, converter_str)
        error("Converter not defined");
    end
    converter = map_conv(converter_str);
    [~, load_side] = bus_sides(converter_str);

    n_states_eq = 1 + 2*order_approx; % Number of states per equation
    n_eq = n_phases + 1; % 1 equation for capacitor and 1 for each inductor

    %% States variables
    n_states = n_states_eq*n_eq;
    syms xn xn_dot [n_states 1]
    
    [basis, un_approx] = approxPWM(n_phases, order_approx);

    for i = 1:n_states
        syms(sprintf('x%d(t)', i)) %declare each element in the array as a single symbolic function
        xn(i) = symfun(eval(sprintf('x%d(t)', i)), t); %declare each element to a symbolic "handle"
        xn_dot(i) = diff(xn(i), t);
    end
    
    syms IL IC_i d [n_phases 1]
    syms LHS RHS [n_eq 1]
    syms V_LV V_HV R_L R_C L VD I_load real
    C = sym("C_" + load_side, 'real');      % load-side bus capacitance
    
    %% LHS
    % Left-hand side: inductor current of each phase and the voltage V_C of the
    % load-side capacitor
    
    for i = 1:n_eq
        if i <= n_phases
            IL(i) = sum(xn((1:n_states_eq) + n_states_eq*(i - 1)).*basis);
            % IL(i) = xn(i);
            LHS(i) = L*diff(IL(i), t);
        end
        if i == n_phases + 1
            V_C = sum(xn((1:n_states_eq) + n_states_eq*(i - 1)).*basis);
            LHS(i) = C*diff(V_C, t);
        end
    end

    %% RHS
    % Right-hand side: voltage across each inductor (source, load-side
    % capacitor, R_L, diode drop) and the current into the capacitor
    
    % The load-side bus voltage is the capacitor state; the source side stays a symbol
    if load_side == "HV"
        V_HV = V_C;
    else
        V_LV = V_C;
    end
    for i = 1:n_phases
        if converter == 0 % Boost
            % switch open
            VLi_open = V_LV - R_L*IL(i) - VD - V_HV;
            IC_open = IL(i);
            % switch closed
            VLi_closed = V_LV - R_L*IL(i);
            IC_closed = 0;
        elseif converter == 1 % Buck
            % switch open
            VLi_open = -VD - R_L*IL(i) - V_LV;
            IC_open = IL(i);
            % switch closed
            VLi_closed = V_HV - R_L*IL(i) - V_LV;
            IC_closed = IL(i);
        end

        if switch_mode == 0 %% NO
            VLi_u = VLi_open*(1 - d(i)) + VLi_closed*d(i);
            IC_i(i) = IC_open*(1 - d(i)) + IC_closed*d(i);
        else %% NC
            VLi_u = VLi_open*d(i) + VLi_closed*(1 - d(i));
            IC_i(i) = IC_open*d(i) + IC_closed*(1 - d(i));
        end

        RHS(i) = VLi_u;
    end
    RHS(n_phases + 1) = sum(IC_i) - I_load - V_C/R_C;

    %% Replace the time functions by the state symbols
    syms X X_dot [n_states 1]
    
    old_vars = [xn_dot; xn];
    new_vars = [X_dot; X];

    for i = 1:n_eq
        LHS(i) = subsExpression(LHS(i), old_vars, new_vars);
        LHS(i) = subsExpression(LHS(i), d, un_approx);
        LHS(i) = collect(LHS(i), basis);
        RHS(i) = subsExpression(RHS(i), old_vars, new_vars);
        RHS(i) = subsExpression(RHS(i), d, un_approx);
        RHS(i) = collect(RHS(i), basis);
    end

    eqs = approxSystemFourier(order_approx, LHS, RHS, basis);
    if R_load_on
        syms R_load positive
        eqs = subs(eqs, R_C, R_load);
    else
        eqs = subs(eqs, R_C, inf);
    end
    
    %% Solve for X_dot
    solution = solve(eqs, X_dot);
    
    % Convert struct to symbolic vector
    X_dot = struct2array(solution);
    X_dot = X_dot(:);
end