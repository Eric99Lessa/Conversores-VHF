function plant = casadi_converter_plant(conv, p)
%CASADI_CONVERTER_PLANT Averaged model of the interleaved converter + sensor RC filters, as
%   CasADi functions, for simulate_controller_casadi.
%   plant = CASADI_CONVERTER_PLANT(conv, p), conv "Boost" | "Buck" | "Bidirectional", p from
%   gssam_params / current_test_point (component values from the data dictionaries).
%
%   Model: interleavedConverterModel(n, 0, ...) (order 0 = the averaged model, the same
%   symbolic model as the GSSAM), with the load resistor p.R_load and no load current source.
%   It has the inductor resistance R_L and the diode drop VD, not the switch resistances of
%   the GSSAM (R_closed, R_open), and no dead time (as the GSSAM plants of
%   interleaved_3ph_converter: the controller runs with t_dead = 0).
%   Bidirectional: the buck model with switch_mode = 1 (u = low IGBT = 1 - d_top).
%   States x = [IL (n, GSSAM sign: boost LV -> switch node, buck toward the load);
%   V_load; IL_s (n); V_load_s]: the last n + 1 are the sensor RC filters (cutoff
%   p.f_sensor, as sensor_noise) of the currents and of the load-side voltage; the
%   source-side voltage is constant, so its filter output is the source voltage.
%   The input u (n) is the duty of the model's switching function: boost D_bot, buck D_top,
%   bidirectional D_bot.
%
%   plant.F      CasADi integrator over one control period p.T_ctrl (CVODES), input u held
%                (ZOH): r = plant.F('x0', x, 'p', u); x_next = full(r.xf) (two statements:
%                CasADi does not support chaining .xf onto the call)
%   plant.f      CasADi Function x_dot = f(x, u)
%   plant.x0     steady state for a duty u0 (per phase): x = plant.x0(u0)
%   plant.n, plant.source_side, plant.load_side, plant.V_src, plant.sign_meas (measured
%   current = sign_meas*state: +1 boost, -1 buck / bidirectional, as sensor_noise's IL0),
%   plant.u_of(D_bot, D_top) (the model input from the controller's duties).

    import casadi.*
    n = p.n_phases;
    model_conv = conv;  sw = 0;
    if conv == "Bidirectional"
        model_conv = "Buck";  sw = 1;
    end
    [src, ld] = bus_sides(model_conv);
    X_dot = interleavedConverterModel(n, 0, model_conv, sw, true);
    X = sym('X', [n + 1, 1]);  d = sym('d', [n, 1]);
    pars = [sym('L'), sym('R_L'), sym('VD'), sym("C_" + ld), sym("V_" + src), sym('R_load'), sym('I_load')];
    vals = {p.L, p.R_L, p.VD, load_capacitance(p), source_voltage(p), p.R_load, 0};
    f_avg = matlabFunction(X_dot, 'Vars', [{X, d}, num2cell(pars)]);

    x = SX.sym('x', 2*(n + 1));
    u = SX.sym('u', n);
    xp = x(1:n + 1);  xs = x(n + 2:end);
    wf = 2*pi*p.f_sensor;
    ode = [f_avg(xp, u, vals{:}); wf*(xp - xs)];

    plant.f = Function('f', {x, u}, {ode}, {'x', 'u'}, {'x_dot'});
    plant.F = integrator('F', 'cvodes', struct('x', x, 'p', u, 'ode', ode), 0, p.T_ctrl);
    g = Function('g', {xp, u}, {f_avg(xp, u, vals{:})});
    rf = rootfinder('rf', 'newton', struct('x', xp, 'p', u, 'g', g(xp, u)));
    V_src = source_voltage(p);
    plant.x0 = @(u0) steady_state(rf, u0(:), n, V_src, conv);
    plant.n = n;
    plant.source_side = src;  plant.load_side = ld;  plant.V_src = V_src;
    plant.sign_meas = 1 - 2*(conv ~= "Boost");
    if conv == "Buck"
        plant.u_of = @(D_bot, D_top) D_top;
    else
        plant.u_of = @(D_bot, D_top) D_bot;     % boost: low IGBT; bidirectional: u = low IGBT
    end
end

function x = steady_state(rf, u0, n, V_src, conv)
    % initial guess: ideal conversion ratio, current 1 A per phase
    if conv == "Boost"
        V0 = V_src/(1 - mean(u0));
    elseif conv == "Buck"
        V0 = V_src*mean(u0);
    else
        V0 = V_src*(1 - mean(u0));               % u = low IGBT
    end
    xp = full(rf([ones(n, 1); V0], u0));         % linear model in x: Newton converges in one step
    x = [xp; xp];                                % sensor filters at the same values
end
