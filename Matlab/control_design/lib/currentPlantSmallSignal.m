function [A, B, C, op] = currentPlantSmallSignal(p, IL_op)
%CURRENTPLANTSMALLSIGNAL Small-signal model duty -> phase current of the averaged converter.
%   [A, B, C, op] = CURRENTPLANTSMALLSIGNAL(p, IL_op) linearizes the averaged model
%   (interleavedConverterModel, order 0, with the load resistor) at the steady state where
%   every phase carries IL_op (source -> load), and returns
%       x_dot = A*x + B*d,   IL_1 = C*x,   x = [IL_1..IL_n; V_load] (deviations)
%   p from converter_params: the converter (p.converter) and the power flow (the side circuits,
%   converter_mode(p).flow) choose the model. d is the switched IGBT's duty (as p.d0: the low
%   IGBT in the Boost and the Bidirectional, the high one in the Buck), the same for every phase
%   (common mode: a reference step common to all phases). Bidirectional: the synchronous leg (VD
%   = 0, as the controller's complementary laws), either flow. IL_1 in the controller's control
%   direction (Buck: toward the load; Bidirectional: as measured, LV -> switch node), so the gain
%   d -> IL is positive in every case (the frequency-response design assumes it). Unlike the
%   frozen-voltage design, the load-side capacitor and the load are in the model, so the LC
%   resonance and the voltage that follows the duty are taken into account.
%   Values from p: p.L, p.R_L, p.VD, p.R_load, source_voltage(p), load_capacitance(p).
%   op: steady state (op.d duty, op.V_load). G(s) = C*((s*I - A)\B).

    arguments
        p (1,1) struct
        IL_op (1,1) double
    end

    mode = converter_mode(p);
    model_conv = mode.flow;
    n = p.n_phases;
    X_dot = interleavedConverterModel(n, 0, model_conv, p.switch_mode, true);
    VD = p.VD;
    if mode.converter == "Bidirectional"
        VD = 0;                                      % synchronous leg
    end

    [source_side, load_side] = bus_sides(model_conv);
    X = sym('X', [n + 1, 1]);
    d = sym('d', [n, 1]);
    names = [sym('L'), sym('R_L'), sym('VD'), sym("C_" + load_side), sym("V_" + source_side), ...
             sym('R_load'), sym('I_load')];
    values = [p.L, p.R_L, VD, load_capacitance(p), source_voltage(p), p.R_load, 0];
    f = subs(X_dot, names, values);

    % Steady state: every phase at IL_op, the same model input u in every phase
    syms u V real
    f_op = subs(f, [X; d], [IL_op*ones(n, 1); V; u*ones(n, 1)]);
    sol = vpasolve(f_op([1, n + 1]) == 0, [u, V], [0 1; 0 Inf]);
    if isempty(sol.u)
        error("currentPlantSmallSignal:noOperatingPoint", ...
              "No steady state with %g A per phase for %s.", IL_op, run_name(p));
    end
    u_op = double(sol.u(1));
    x_op = [IL_op*ones(n, 1); double(sol.V(1))];

    A = double(subs(jacobian(f, X), [X; d], [x_op; u_op*ones(n, 1)]));
    B = double(subs(jacobian(f, d)*ones(n, 1), [X; d], [x_op; u_op*ones(n, 1)]));
    op.d = u_op;
    C = [1, zeros(1, n)];
    if mode.converter == "Bidirectional"
        C = gssam_leg(p).i_dir*C;                    % as measured (states: toward the load)
    end
    op.V_load = x_op(end);
    op.IL = IL_op;
end
