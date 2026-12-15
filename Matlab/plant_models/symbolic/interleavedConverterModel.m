function [X_dot, V_bus] = interleavedConverterModel(n_phases, order_approx, converter_str, switch_mode, R_load_on, ESR_on)
%INTERLEAVEDCONVERTERMODEL Generalized state-space averaged model (GSSAM) of an interleaved converter.
%   [X_dot, V_bus] = INTERLEAVEDCONVERTERMODEL(n_phases, order_approx, converter_str, switch_mode,
%   R_load_on, ESR_on)
%
%   States: for each inductor current and then the output voltage, the
%   Fourier coefficients [DC, cos(w t), sin(w t), ..., cos(N w t), sin(N w t)],
%   N = order_approx. order_approx = 0 is the classic averaged model.
%
%   Bus voltages are named by side (see bus_sides): V_LV and V_HV. The
%   source side is a constant input symbol (V_LV in the boost, V_HV in the
%   buck), the load side is the capacitor voltage, i.e. the
%   last state (V_HV in the boost, V_LV in the buck), with capacitance C_HV
%   (boost) or C_LV (buck). The source side is an ideal source, so its own
%   capacitor does not enter the model. The inductors are on the LV side.
%
%   R_load_on = false (default): load is the current source I_load only.
%   R_load_on = true: a load resistor R_load is kept in parallel with C
%   (I_load is still there; set it to 0 if not used), across the load-side bus.
%
%   ESR_on = true: the load-side capacitor has a series resistance R_ESR (symbol). The last
%   state stays the capacitor's own voltage V_C; the bus voltage is
%       V = (V_C + R_ESR*(sum_i IC_i - I_load))/(1 + R_ESR/R_load)
%   (from V = V_C + R_ESR*i_C, i_C = sum_i IC_i - I_load - V/R_load), and it enters the
%   inductors through the switching functions: products u_i*u_j of two phases' pulses. Those
%   are taken exactly before the projection (u_i^2 = u_i; u_i*u_j = the pulse of the overlap of
%   the two on-intervals, its own exact Fourier series), not as the product of two truncated
%   series (which loses the product's mean). Default false: no R_ESR (the control-design models).
%
%   V_bus: the load-side bus voltage, projected on the basis (its DC part at order 0): V_C
%   without the ESR.
    arguments
        n_phases, order_approx,
        converter_str = "", %
        switch_mode = 0,
        R_load_on (1,1) logical = false,
        ESR_on (1,1) logical = false,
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
    
    % The load-side bus voltage: the capacitor state, plus the ESR's drop (solved below); the source
    % side stays a symbol. c(i): phase i's switch closed (u_i in NO, 1 - u_i in NC), kept a symbol
    % until the products of two phases are reduced
    syms R_ESR real
    syms c u [n_phases 1]
    syms V_b
    if load_side == "HV"
        V_HV = V_b;
    else
        V_LV = V_b;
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

        RHS(i) = VLi_open*(1 - c(i)) + VLi_closed*c(i);
        IC_i(i) = IC_open*(1 - c(i)) + IC_closed*c(i);
    end
    i_C = sum(IC_i) - I_load - V_b/R_C;
    syms g_esr real                          % 1/(1 + R_ESR/R_C): a symbol until after the projection
    if ESR_on
        V_bus_t = g_esr*(V_C + R_ESR*(sum(IC_i) - I_load));
    else
        V_bus_t = V_C;
    end
    RHS = subs(RHS, V_b, V_bus_t);
    RHS(n_phases + 1) = subs(i_C, V_b, V_bus_t);

    % Switching functions: c -> u (NO: c = u, NC: c = 1 - u), then each product of two pulses by its
    % exact pulse (u_i^2 = u_i, u_i*u_j = overlap), then u -> the truncated PWM series of approxPWM
    if switch_mode == 0
        cu = u;
    else
        cu = 1 - u;
    end
    [~, ~, w_approx, w_sym, w_val] = approxPWM(n_phases, order_approx);
    for i = 1:n_eq
        RHS(i) = pulse_products(subs(RHS(i), c, cu), u, w_approx);
    end
    V_bus_t = pulse_products(subs(V_bus_t, c, cu), u, w_approx);

    %% Replace the time functions by the state symbols
    syms X X_dot [n_states 1]
    
    old_vars = [xn_dot; xn];
    new_vars = [X_dot; X];

    for i = 1:n_eq
        LHS(i) = subsExpression(LHS(i), old_vars, new_vars);
        LHS(i) = collect(LHS(i), basis);
        RHS(i) = subsExpression(RHS(i), old_vars, new_vars);
        RHS(i) = subsExpression(RHS(i), u, un_approx);
        RHS(i) = collect(RHS(i), basis);
    end
    V_bus_t = subsExpression(subsExpression(V_bus_t, old_vars, new_vars), u, un_approx);

    eqs = approxSystemFourier(order_approx, LHS, RHS, basis);
    vb = approxSystemFourier(order_approx, V_bus_t, sym(0), basis);   % V_bus's coefficients
    V_bus = lhs(vb);
    V_bus = V_bus(:);
    syms R_load positive
    R_val = sym(inf);
    if R_load_on
        R_val = R_load;
    end
    g_val = 1/(1 + R_ESR/R_val);
    eqs = subs(eqs, [g_esr; w_sym], [g_val; w_val]);
    V_bus = subs(V_bus, [g_esr; w_sym], [g_val; w_val]);
    eqs = subs(eqs, R_C, R_val);
    V_bus = subs(V_bus, R_C, R_val);
    
    %% Solve for X_dot
    solution = solve(eqs, X_dot);
    
    % Convert struct to symbolic vector
    X_dot = struct2array(solution);
    X_dot = X_dot(:);
end
function e = pulse_products(e, u, w)
% e: polynomial of degree <= 2 in the pulses u (0 / 1). Returns e with u_i^2 -> u_i and
% u_i*u_j -> w(i, j) (the pulse of the overlap): e = e0 + g'u + u'Hu/2
    n = numel(u);
    z = zeros(n, 1);
    H = hessian(e, u);
    g = subs(gradient(e, u), u, z);
    e0 = subs(e, u, z);
    H = subs(H, u, z);
    e = e0;
    for i = 1:n
        e = e + (g(i) + H(i, i)/2)*u(i);
        for j = i + 1:n
            e = e + H(i, j)*w(i, j);
        end
    end
end
