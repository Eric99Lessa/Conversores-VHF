function [A, B, C, op] = currentPlantSmallSignal(conv, p, IL_op)
%CURRENTPLANTSMALLSIGNAL Small-signal model duty -> phase current of the averaged converter.
%   [A, B, C, op] = CURRENTPLANTSMALLSIGNAL(conv, p, IL_op) linearizes the averaged model
%   (interleavedConverterModel, order 0, with the load resistor) at the steady state where
%   every phase carries IL_op, and returns
%       x_dot = A*x + B*d,   IL_1 = C*x,   x = [IL_1..IL_n; V_load] (deviations)
%   conv: "Boost", "Buck", "BoostBidirectional" or "BuckBidirectional" (converter_mode;
%   bidirectional: the model of the orientation with the low IGBT as the model input).
%   d is the duty of the main switch of the orientation (boost orientation: low IGBT; buck
%   orientation: high IGBT), the same for every phase (common mode: a reference step
%   common to all phases). Unlike the frozen-voltage design, the load-side capacitor and
%   the load are in the model, so the LC resonance and the voltage that follows the duty
%   are taken into account. Currents in the control direction (buck: toward the load), so
%   the gain d -> IL is positive in every case (the frequency-response design assumes it).
%   The bidirectional controller writes d_top: in the buck orientation d_top = d, in the
%   boost orientation d_top = 1 - d (current_control_gains converts the gains).
%   Values from p (converter_params): p.L, p.R_L, p.VD, p.R_load, source_voltage(p),
%   load_capacitance(p). op: steady state (op.d main-switch duty, op.V_load).
%   G(s) = C*((s*I - A)\B).

    arguments
        conv (1,1) string {mustBeMember(conv, ["Boost", "Buck", "BoostBidirectional", "BuckBidirectional"])}
        p (1,1) struct
        IL_op (1,1) double
    end

    mode = converter_mode(conv);
    model_conv = mode.converter;
    sw = double(conv == "BuckBidirectional");       % u = low IGBT = 1 - d_top: NC in the buck
    n = p.n_phases;
    X_dot = interleavedConverterModel(n, 0, model_conv, sw, true);

    [source_side, load_side] = bus_sides(model_conv);
    X = sym('X', [n + 1, 1]);
    d = sym('d', [n, 1]);
    names = [sym('L'), sym('R_L'), sym('VD'), sym("C_" + load_side), sym("V_" + source_side), ...
             sym('R_load'), sym('I_load')];
    values = [p.L, p.R_L, p.VD, load_capacitance(p), source_voltage(p), p.R_load, 0];
    f = subs(X_dot, names, values);

    % Steady state: every phase at IL_op, the same model input u in every phase
    syms u V real
    f_op = subs(f, [X; d], [IL_op*ones(n, 1); V; u*ones(n, 1)]);
    sol = vpasolve(f_op([1, n + 1]) == 0, [u, V], [0 1; 0 Inf]);
    if isempty(sol.u)
        error("currentPlantSmallSignal:noOperatingPoint", ...
              "No steady state with %g A per phase for the %s.", IL_op, conv);
    end
    u_op = double(sol.u(1));
    x_op = [IL_op*ones(n, 1); double(sol.V(1))];

    A = double(subs(jacobian(f, X), [X; d], [x_op; u_op*ones(n, 1)]));
    B = double(subs(jacobian(f, d)*ones(n, 1), [X; d], [x_op; u_op*ones(n, 1)]));
    op.d = u_op;
    if conv == "BuckBidirectional"
        B = -B;                                      % input d_top = 1 - u (the high IGBT)
        op.d = 1 - u_op;
    end
    C = [1, zeros(1, n)];
    op.V_load = x_op(end);
    op.IL = IL_op;
end
