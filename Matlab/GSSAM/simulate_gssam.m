function res = simulate_gssam(order, p, options)
%SIMULATE_GSSAM Simulate simulink/GSSAM_sim.slx with the GSSAM of a given order.
%   res = SIMULATE_GSSAM(order, p) builds the model if needed, starts it in
%   periodic steady state at duty p.d0, applies the duty step and returns
%
%     res.t, res.IL, res.Vout   instantaneous inductor currents (n_t x n_phases) and
%                               output voltage, computed in the model (block
%                               "GSSAM outputs": y = C(t)*x), saved every
%                               p.log_decimation solver steps (whole run)
%     res.win.t, .IL, .Vout     the same at every solver step, only inside the
%                               windows gssam_windows(p).log (comparison windows)
%     res.t_dc, res.IL_avg, res.Vout_avg
%                               averaged values (DC states, order 0), saved every
%                               p.log_decimation_dc solver steps
%     res.order, res.n_basis, res.n_states
%     res.sim_time   wall time of sim() [s] = init_time + exec_time + overhead
%     res.init_time  compile / code build time [s];  res.exec_time  solver run [s]
%     res.mode       Simulink simulation mode
%
%   The harmonic states x themselves are not saved: at high orders the solver
%   takes ~10^6 steps and x has up to 84 elements (order 10), ~1 GB per run.
%
%   The block "GSSAM matrices" evaluates gssam_ss as MATLAB code at each duty update.
%
%   MaxRunTime is the limit on the execution wall time in seconds (Simulink
%   TimeOut; compile time is not counted).
%   Default: from p.max_run_time = [limit at order 1, limit at order 10], linear
%   in the order, at least 60 s. A run that hits it stops with an error.
%
%   Method="ode45" (default): simulink/GSSAM_sim.slx, continuous, variable-step ode45.
%   Method="expint": simulink/GSSAM_expint.slx, exact discrete step (exponential
%   integrator, build_expint_model) with fixed step h = T/p.expint_spp. Its
%   res.win is rebuilt exactly between the steps (expint_dense_output, about
%   p.expint_dense_pts points per period); res.win.y_steps keeps the model's own
%   y at the step instants.
%
%   LoadCurrent=struct('t', t, 'I', I_load) (Method="expint" only): the load is
%   the current I_load(t) (an input of the GSSAM, e.g. measured in the switching
%   model) instead of the resistor p.R_load, which is removed from A(d)
%   (R_load = Inf). The initial state is the steady state at duty p.d0 with the
%   current I_load(0). Default (empty struct): resistor p.R_load, I_load = 0.
%
%   SimulationMode="normal" (default), "accelerator" or "rapid-accelerator".
%   StepsPerPeriod=N > 0 uses a fixed-step RK4 solver (ode4) with step T/N
%   instead of the variable-step ode45 of the model. The harmonic states
%   oscillate at n*w_sw, so N must grow with the order (RK4 damps them
%   artificially when the step is too large).

    arguments
        order (1,1) double {mustBeInteger, mustBeNonnegative}
        p (1,1) struct
        options.Method (1,1) string {mustBeMember(options.Method, ["ode45", "expint"])} = "ode45"
        options.SimulationMode (1,1) string {mustBeMember(options.SimulationMode, ...
            ["normal", "accelerator", "rapid-accelerator"])} = "normal"
        options.StepsPerPeriod (1,1) double {mustBeNonnegative, mustBeInteger} = 0
        options.LoadCurrent (1,1) struct = struct()
        options.MaxRunTime (1,1) double {mustBePositive} = ...
            max(60, interp1([1 10], p.max_run_time, order, "linear", "extrap"))
    end

    info = build_gssam(order, p, Verbose=false);
    use_gssam_order(order, p);

    gssam_p = struct('L', p.L, 'C', p.C, 'R_L', gssam_resistance(p), 'R_load', p.R_load, 'T', p.T, ...
                     'n', info.n_states, 'n_basis', info.n_basis, 'n_phases', p.n_phases);
    expint = options.Method == "expint";
    if expint
        % Every phase takes its duty (i-1)*T/n_phases after an update: on a step boundary
        if mod(p.expint_spp, p.n_phases) ~= 0
            error("simulate_gssam:step", "p.expint_spp = %d must be a multiple of n_phases = %d.", ...
                  p.expint_spp, p.n_phases);
        end
        gssam_p.h = p.T/p.expint_spp;
        model = "GSSAM_expint";
    else
        model = "GSSAM_sim";
    end

    % Load: resistor R_load (I_load = 0), or current I_load(t) with R_load removed
    current_load = ~isempty(fieldnames(options.LoadCurrent));
    if current_load
        if ~expint
            error("simulate_gssam:loadCurrent", "LoadCurrent needs Method=""expint"".");
        end
        gssam_p.R_load = Inf;
        lc = options.LoadCurrent;
        [t_lc, i_lc] = unique(lc.t(:));                   % From Workspace needs increasing time
        I_load_ts = timeseries(lc.I(i_lc), t_lc);
        I0 = interp1(t_lc, lc.I(i_lc), 0);
    else
        I_load_ts = timeseries([0; 0], [0; p.t_end]);
        I0 = 0;
    end

    % Start in the periodic steady state of the initial duty
    [A, B] = gssam_ss(p.d0*ones(p.n_phases, 1), p.L, p.C, gssam_p.R_L, gssam_p.R_load, p.T);
    if any(~isfinite(A), 'all') || any(~isfinite(B), 'all')
        error("simulate_gssam:nonfinite", "gssam_ss of order %d is not finite with R_load = %g " + ...
              "(rebuild it with build_gssam(%d, p, Force=true)).", order, gssam_p.R_load, order);
    end
    x0 = -A\(B*[p.Vin; p.VD; I0]);

    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable("p", p);
    simIn = simIn.setVariable("gssam_p", gssam_p);
    simIn = simIn.setVariable("x0", x0);
    if expint
        simIn = simIn.setVariable("I_load_ts", I_load_ts);
    end
    windows = gssam_windows(p);
    simIn = simIn.setVariable("log_windows", windows.log);
    simIn = simIn.setModelParameter("SimulationMode", options.SimulationMode);
    simIn = simIn.setModelParameter("TimeOut", options.MaxRunTime);
    if expint
        solver_str = sprintf("exact step T/%d", p.expint_spp);
    elseif options.StepsPerPeriod > 0
        % Fixed-step RK4: step = T/StepsPerPeriod (a divisor of the matrices update period T)
        simIn = simIn.setModelParameter("SolverType", "Fixed-step", "Solver", "ode4", ...
            "FixedStep", sprintf("p.T/%d", options.StepsPerPeriod));
        solver_str = sprintf("ode4, T/%d", options.StepsPerPeriod);
    else
        simIn = simIn.setModelParameter("RelTol", num2str(p.rel_tol), "AbsTol", num2str(p.abs_tol), ...
                                        "MaxStep", num2str(p.max_step, 17));
        solver_str = sprintf("ode45, RelTol %g, AbsTol %g, MaxStep T/%g", p.rel_tol, p.abs_tol, p.T/p.max_step);
    end

    fprintf("  GSSAM order %d (%d states, %s, %s): simulating %.2f s (limit %.0f s)...\n", ...
            order, info.n_states, options.SimulationMode, solver_str, p.t_end, options.MaxRunTime);
    t_sim = tic;
    out = sim(simIn);
    res.sim_time = toc(t_sim);
    timing = out.SimulationMetadata.TimingInfo;
    res.init_time = timing.InitializationElapsedWallTime;   % compile / code build
    res.exec_time = timing.ExecutionElapsedWallTime;        % solver run
    % Stopped by the time limit? (TimeOut ends the run with a warning, not an error)
    t_last = 0;
    if ismember("y", string(out.who)) && ~isempty(out.y.time)
        t_last = out.y.time(end);
    end
    if t_last < p.t_end - p.T
        error("simulate_gssam:timeout", ...
              "Order %d stopped at t = %.3f s of %.3f s: execution over MaxRunTime = %.0f s " + ...
              "(compile %.1f s, execution %.1f s).", ...
              order, t_last, p.t_end, options.MaxRunTime, res.init_time, res.exec_time);
    end

    fprintf("    done in %.1f s (compile/build %.1f s, execution %.1f s)\n", ...
            res.sim_time, res.init_time, res.exec_time);

    res.order = order;
    res.method = options.Method;
    res.load = "resistor";
    if current_load
        res.load = "current";
    end
    res.mode = options.SimulationMode;
    res.solver = solver_str;
    res.n_basis = info.n_basis;
    res.n_states = info.n_states;
    res.n_steps = numel(out.y.time)*p.log_decimation;    % solver steps (approx. when decimated)
    res.log_decimation = p.log_decimation;
    res.t = out.y.time;
    y = as_rows(out.y.signals.values, numel(res.t));
    res.IL = y(:, 1:p.n_phases);
    res.Vout = y(:, end);
    res.win.t = out.y_win.time;
    y_win = as_rows(out.y_win.signals.values, numel(res.win.t));
    res.win.IL = y_win(:, 1:p.n_phases);
    res.win.Vout = y_win(:, end);
    res.win.windows = windows.log;
    if expint
        res.h = gssam_p.h;
        t_k = out.x_win.time;
        x_k = as_rows(out.x_win.signals.values, numel(t_k));
        d_k = as_rows(out.d_win.signals.values, numel(t_k));
        steps = res.win;                                   % the model's y at the step instants
        u_k = as_rows(out.u_win.signals.values, numel(t_k));
        du_k = as_rows(out.du_win.signals.values, numel(t_k));
        res.win = expint_dense_output(t_k, x_k, d_k, u_k, du_k, p, gssam_p, p.expint_dense_pts);
        res.win.windows = windows.log;
        res.win.y_steps = rmfield(steps, 'windows');
    end
    res.t_dc = out.y_dc.time;
    y_dc = as_rows(out.y_dc.signals.values, numel(res.t_dc));
    res.IL_avg = y_dc(:, 1:p.n_phases);
    res.Vout_avg = y_dc(:, end);
end

function v = as_rows(v, n_t)
%AS_ROWS Logged values as n_t x n_signals. A column-vector signal is logged as
%   n_signals x 1 x n_t (time on the 3rd dimension), a 1-D one as n_t x n_signals.
    if ndims(v) == 3
        v = reshape(permute(v, [3 1 2]), n_t, []);
    end
    if size(v, 1) ~= n_t
        error("simulate_gssam:logging", "Logged signal has %d rows, expected %d (one per time step).", size(v, 1), n_t);
    end
end
