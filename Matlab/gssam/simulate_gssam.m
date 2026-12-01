function res = simulate_gssam(order, p, options)
%SIMULATE_GSSAM Simulate the GSSAM of a given order: simulink/interleaved_3ph_converter.slx with
%   plant = "GSSAM" (ode45) or "GSSAM_expint" (exact step).
%   res = SIMULATE_GSSAM(order, p) builds the model if needed, starts it in
%   periodic steady state at duty p.d0, applies the duty step and returns
%
%     res.t, res.IL, res.V_LV, res.V_HV
%                               instantaneous inductor currents (n_t x n_phases) and
%                               bus voltages, computed in the model (block
%                               "GSSAM outputs": y = C(t)*x), saved every
%                               p.log_decimation solver steps (whole run). The
%                               load-side voltage is the GSSAM state; the source
%                               side is constant (source_voltage(p)), see bus_sides
%     res.win.t, .IL, .V_LV, .V_HV
%                               the same at every solver step, only inside the
%                               windows gssam_windows(p).log (comparison windows)
%     res.t_dc, res.IL_avg, res.V_LV_avg, res.V_HV_avg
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
%   Method="ode45" (default): plant "GSSAM", continuous, variable-step ode45.
%   Method="expint": plant "GSSAM_expint", exact discrete step (exponential
%   integrator, block State update / Exact step) with fixed step h = T/p.expint_spp (T/3)
%   (fixed-step discrete solver: the Controller and the Sensors are discrete too). Its
%   res.win is rebuilt exactly between the steps (expint_dense_output, about
%   p.expint_dense_pts points per period); res.win.y_steps keeps the model's own
%   y at the step instants.
%
%   LoadCurrent=struct('t', t, 'I', I_load): the load is
%   the current I_load(t) (an input of the GSSAM, e.g. measured in the switching
%   model) instead of the resistor p.R_load, which is removed from A(d)
%   (R_load = Inf). The initial state is the steady state at duty p.d0 with the
%   current I_load(0). Default (empty struct): resistor p.R_load, I_load = 0.
%
%   Controller=ctrl: the model's Controller settings (controller_settings; default open
%   loop, duty step p.d0 -> p.d1), as in simulate_switching. The GSSAM gets the duty of its
%   switching function u from the Controller's gate duties, without dead-time compensation.
%
%   simIn = SIMULATE_GSSAM(order, p, SimulationInputOnly=true) returns the
%   Simulink.SimulationInput, with every variable set, without simulating.
%
%   TimingRuns=N > 0: after the run, simulate the same input N more times (outputs discarded)
%   only to time the execution, which varies run to run by more than the difference between
%   close orders. A sample over 1.25x the median of the others is run again (up to 3 times; a
%   memory or OS hiccup). res.exec_times = the N samples [s], res.exec_time = their mean,
%   res.exec_time_std, res.exec_time_main = the main run's (it includes first-call costs:
%   the first run of a MATLAB session takes several times longer). Default 0: one run.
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
        options.Controller struct = struct([])
        options.SimulationInputOnly (1,1) logical = false
        options.TimingRuns (1,1) double {mustBeInteger, mustBeNonnegative} = 0
        options.MaxRunTime (1,1) double {mustBePositive} = ...
            max(60, interp1([1 10], p.max_run_time, order, "linear", "extrap"))
    end

    info = build_gssam(order, p, Verbose=false);
    use_gssam_order(order, p);

    % gssam_ss arguments; C is the load-side bus capacitance (C_HV boost, C_LV buck)
    [~, load_side] = bus_sides(p);
    gssam_p = struct('L', p.L, 'C', load_capacitance(p), 'R_L', [p.R_L, p.R_closed, p.R_open], 'R_load', p.R_load, 'T', p.T, 't_delay', p.t_gate_delay, ...
                     'n', info.n_states, 'n_basis', info.n_basis, 'n_phases', p.n_phases);
    gssam_p.h = p.T/p.expint_spp;                  % exact step (Exact step choice)
    gssam_p.T_phase = p.T/p.n_phases;              % per-phase duty latch and matrix update
    gssam_p.u_low = double(p.switch_mode == 1 || p.converter == "Boost");   % u is the low IGBT
    gssam_p.boost = double(load_side == "HV");      % load on HV (boost) or LV (buck)
    gssam_p.u_src = [source_voltage(p); p.VD];      % constant inputs [V_src; VD]
    % Sensors: they filter the averaged outputs (GSSAM meas -> meas_sensor), no ripple to
    % average, so their discrete RC filter steps at T/p.sensor_spp_gssam
    p.T_sensor = p.T/p.sensor_spp_gssam;
    expint = options.Method == "expint";
    plant = "GSSAM";
    if expint
        % Every phase takes its duty (i-1)*T/n_phases after an update: on a step boundary
        if mod(p.expint_spp, p.n_phases) ~= 0
            error("simulate_gssam:step", "p.expint_spp = %d must be a multiple of n_phases = %d.", ...
                  p.expint_spp, p.n_phases);
        end
        % fixed-step discrete solver: the sensor filter step must be a multiple of h
        if mod(p.expint_spp, p.sensor_spp_gssam) ~= 0
            error("simulate_gssam:step", "p.expint_spp = %d must be a multiple of p.sensor_spp_gssam = %d.", ...
                  p.expint_spp, p.sensor_spp_gssam);
        end
        plant = "GSSAM_expint";
    end

    % Load: resistor R_load (I_load = 0), or current I_load(t) with R_load removed
    current_load = ~isempty(fieldnames(options.LoadCurrent));
    if current_load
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
    d_u = (1 - p.switch_mode)*p.d0 + p.switch_mode*(1 - p.d0);   % duty of u (NC: 1 - d)
    [A, B] = gssam_ss(d_u*ones(p.n_phases, 1), p.L, gssam_p.C, gssam_p.R_L, gssam_p.R_load, p.T, gssam_p.t_delay);
    if any(~isfinite(A), 'all') || any(~isfinite(B), 'all')
        error("simulate_gssam:nonfinite", "gssam_ss of order %d is not finite with R_load = %g " + ...
              "(rebuild it with build_gssam(%d, p, Force=true)).", order, gssam_p.R_load, order);
    end
    x0 = -A\(B*[source_voltage(p); p.VD; I0]);

    ctrl = options.Controller;
    if isempty(ctrl)
        ctrl = controller_settings(p);                 % open loop
    end
    [simIn, ctrl] = converter_simulation_input(p, plant, ctrl, x0, info.n_basis);
    simIn = simIn.setVariable("gssam_p", gssam_p);
    simIn = simIn.setVariable("x0", x0);
    simIn = simIn.setVariable("I_load_ts", I_load_ts);
    windows = gssam_windows(p);
    simIn = simIn.setVariable("log_windows", windows.log);
    simIn = simIn.setModelParameter("SimulationMode", options.SimulationMode);
    simIn = simIn.setModelParameter("TimeOut", options.MaxRunTime);
    if expint
        simIn = simIn.setModelParameter("SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
            "FixedStep", num2str(gssam_p.h, 17));
        solver_str = sprintf("exact step T/%d", p.expint_spp);
    elseif options.StepsPerPeriod > 0
        % Fixed-step RK4: step = T/StepsPerPeriod (a divisor of the matrices update period T)
        simIn = simIn.setModelParameter("SolverType", "Fixed-step", "Solver", "ode4", ...
            "FixedStep", sprintf("p.T/%d", options.StepsPerPeriod));
        solver_str = sprintf("ode4, T/%d", options.StepsPerPeriod);
    else
        simIn = simIn.setModelParameter("SolverType", "Variable-step", "Solver", "ode45", ...
                                        "RelTol", num2str(p.rel_tol), "AbsTol", num2str(p.abs_tol), ...
                                        "MaxStep", num2str(p.max_step, 17));
        solver_str = sprintf("ode45, RelTol %g, AbsTol %g, MaxStep T/%g", p.rel_tol, p.abs_tol, p.T/p.max_step);
    end

    if options.SimulationInputOnly
        res = simIn;     % set up, not run (e.g. for audit_simulink_model's algebraic-loop check)
        return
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
    res.ctrl = ctrl;
    res.solver = solver_str;
    res.n_basis = info.n_basis;
    res.n_states = info.n_states;
    res.n_steps = numel(out.y.time)*p.log_decimation;    % solver steps (approx. when decimated)
    res.log_decimation = p.log_decimation;
    res.t = out.y.time;
    y = as_rows(out.y.signals.values, numel(res.t));
    res.IL = y(:, 1:p.n_phases);
    res = bus_voltages(res, y(:, end), p, "");
    res.win.t = out.y_win.time;
    y_win = as_rows(out.y_win.signals.values, numel(res.win.t));
    res.win.IL = y_win(:, 1:p.n_phases);
    res.win = bus_voltages(res.win, y_win(:, end), p, "");
    res.win.windows = windows.log;
    if expint
        res.h = gssam_p.h;
        % expint_win = [x; d; u; du] at every step inside the windows (block Exact step)
        t_k = out.expint_win.time;
        z_k = as_rows(out.expint_win.signals.values, numel(t_k));
        n = info.n_states;
        x_k = z_k(:, 1:n);
        d_k = z_k(:, n + (1:p.n_phases));
        u_k = z_k(:, n + p.n_phases + (1:3));
        du_k = z_k(:, n + p.n_phases + 3 + (1:3));
        steps = res.win;                                   % the model's y at the step instants
        res.win = expint_dense_output(t_k, x_k, d_k, u_k, du_k, p, gssam_p, p.expint_dense_pts);
        res.win.windows = windows.log;
        res.win.y_steps = rmfield(steps, 'windows');
    end
    res.t_dc = out.y_dc.time;
    y_dc = as_rows(out.y_dc.signals.values, numel(res.t_dc));
    res.IL_avg = y_dc(:, 1:p.n_phases);
    res = bus_voltages(res, y_dc(:, end), p, "_avg");

    if options.TimingRuns > 0
        clear out
        res.exec_time_main = res.exec_time;
        res.exec_times = timing_runs(simIn, options.TimingRuns);
        res.exec_time = mean(res.exec_times);
        res.exec_time_std = std(res.exec_times);
        fprintf("    execution over %d timing runs: %.3f +- %.3f s (min %.3f, max %.3f)\n", ...
                options.TimingRuns, res.exec_time, res.exec_time_std, min(res.exec_times), max(res.exec_times));
    end
end

function t = timing_runs(simIn, n)
%TIMING_RUNS Execution wall time of n runs of simIn [s]; a sample over 1.25x the median of the
%   others is run again, up to 3 times.
    t = zeros(n, 1);
    for k = 1:n
        t(k) = exec_once(simIn);
    end
    if n < 3
        return
    end
    for k = 1:n
        for retry = 1:3
            if t(k) <= 1.25*median(t([1:k-1, k+1:n]))
                break
            end
            fprintf("    timing run %d: %.3f s (median %.3f s): run again\n", k, t(k), median(t));
            t(k) = exec_once(simIn);
        end
    end
end

function t = exec_once(simIn) %#ok<INUSD> (used inside evalc)
%EXEC_ONCE Execution wall time of one run of simIn [s] (progress messages suppressed).
    out = [];
    evalc('out = sim(simIn);');
    t = out.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
end

function s = bus_voltages(s, V_load, p, suffix)
%BUS_VOLTAGES s.V_LV<suffix>, s.V_HV<suffix>: the load side is the GSSAM output V_load,
%   the source side its constant value (same length).
    [source_side, load_side] = bus_sides(p);
    s.("V_" + load_side + suffix) = V_load;
    s.("V_" + source_side + suffix) = source_voltage(p)*ones(size(V_load));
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

function win = expint_dense_output(t_k, x_k, d_k, u_k, du_k, p, gssam_p, pts_per_T)
%EXPINT_DENSE_OUTPUT Exact waveforms between the steps of the GSSAM_expint plant.
%   win = EXPINT_DENSE_OUTPUT(t_k, x_k, d_k, u_k, du_k, p, gssam_p, pts_per_T) takes
%   the states x_k (n_k x n), latched duties d_k (n_k x n_phases), inputs u_k and
%   input changes du_k = u[k] - u[k-1] (n_k x 3) saved at the step instants t_k
%   inside the comparison windows and evaluates, inside every step (0 <= tau < h),
%
%       x(t_k + tau) = Phi(tau)*x_k + G0(tau)*u_k + G1(tau)*du_k
%
%   with the input the model assumes over the step, u(t_k + s) = u_k + (s/h)*du_k:
%   the same Van Loan formula as the model's step, at tau instead of h
%   (A, B = gssam_ss(d_k)). Then y = C(t)*x as in the block "GSSAM outputs".
%   About pts_per_T points per PWM period. Returns win.t, win.IL, win.V_LV, win.V_HV.

    h = gssam_p.h;
    n = gssam_p.n;
    m = size(u_k, 2);
    n_sub = max(1, ceil(pts_per_T*h/p.T));
    tau = (0:n_sub - 1)*h/n_sub;

    t_k = t_k(:);
    n_k = numel(t_k);
    [d_u, ~, which] = unique(d_k, 'rows');

    X = zeros(n_k*n_sub, n);
    t = reshape(t_k.' + tau.', [], 1);              % step by step, n_sub points each
    for i = 1:size(d_u, 1)
        [A, B] = gssam_ss(d_u(i, :).', gssam_p.L, gssam_p.C, gssam_p.R_L, gssam_p.R_load, gssam_p.T, gssam_p.t_delay);
        steps = find(which == i);
        for j = 1:n_sub
            M = zeros(n + 2*m);
            M(1:n, 1:n) = A*tau(j);
            M(1:n, n+1:n+m) = B*tau(j);
            M(n+1:n+m, n+m+1:end) = tau(j)/h*eye(m);
            E = expm(M);
            rows = (steps - 1)*n_sub + j;
            X(rows, :) = x_k(steps, :)*E(1:n, 1:n).' + u_k(steps, :)*E(1:n, n+1:n+m).' ...
                         + du_k(steps, :)*E(1:n, n+m+1:end).';
        end
    end

    nb = gssam_p.n_basis;
    w = 2*pi/p.T;
    basis = ones(numel(t), nb);
    for k = 1:(nb - 1)/2
        basis(:, 2*k) = cos(k*w*t);
        basis(:, 2*k + 1) = sin(k*w*t);
    end
    y = zeros(numel(t), p.n_phases + 1);
    for i = 1:p.n_phases + 1
        y(:, i) = sum(X(:, (1:nb) + nb*(i - 1)).*basis, 2);
    end
    win.t = t;
    win.IL = y(:, 1:p.n_phases);
    win = bus_voltages(win, y(:, end), p, "");
end
