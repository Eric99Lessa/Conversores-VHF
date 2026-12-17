function res = simulate_converter(p, options)
%SIMULATE_CONVERTER Simulate the converter, any plant: every converter simulation goes through here.
%   res = SIMULATE_CONVERTER(p) runs the exact switched model (plant "PWL", the default since 2026-12-16:
%   faster than GSSAM_expint at its orders and accurate in DCM, plants page *Choice*, user); Plant=
%   chooses the Plant variant (workspace string plant):
%     "Simscape"      switching model, Simscape Electrical, on half_bridge_3ph (IGBT + antiparallel
%                     diode legs): the hardware. Solver: the model's own (ode23t)
%     "SPS"           the same power stage with Specialized Power Systems blocks (half_bridge_3ph_sps)
%     "GSSAM"         harmonic model of order Order (gssam_matrices), continuous, variable-step ode45
%     "GSSAM_expint"  the same with the exact discrete step (exponential integrator, block State
%                     update / Exact step), fixed step h = T/p.expint_spp (T/3): fixed-step discrete
%                     solver (the Controller and the Sensors are discrete too)
%     "PWL"           exact event-driven switched model (Matlab/dcm: pwl_state, pwl_step, compiled
%                     in the block): the piecewise-linear circuit with ideal-diode conduction states,
%                     zero-current (DCM) intervals and the dead time, solved by matrix exponentials
%                     between the gate edges and the current zero crossings; sampled every p.T_sensor
%                     (fixed-step discrete solver). Within 0.4 mA of Simscape in the DCM study; about
%                     as fast as GSSAM_expint (plant_models/run_plant_study). IGBTs and diodes as
%                     resistances (R_closed, R_open) and VD; the IGBT delays as the gates'
%                     shift and pulse extension (igbt_timing)
%     "Triangle"      averaged model (4 states: the phase-current means and the load-side voltage)
%                     with the switching ripple of the known period shapes (Matlab/triangle:
%                     tri_step, compiled in the block): a triangle per phase current, its closed-form
%                     integrals for the bus voltage, y = C(t, d) x; CCM or DCM per phase (Sun et
%                     al.'s duty constraint), a jump map at the duty latches (one phase every T/3,
%                     as GSSAM_expint); exact step every p.T_sensor (fixed-step discrete). No dead
%                     time (as GSSAM_expint: the Controller's compensation is off)
%     "GSSAM_DCM"     harmonic model of order Order with one indicator function per conduction
%                     interval (dcm_phase_matrices): DCM and dead time, A rebuilt from the state
%                     every T/3 (DCMPredictor), exact step every p.T_sensor (fixed-step discrete;
%                     gssam_dcm_step, compiled: Taylor on the state for new intervals, cached
%                     propagators for repeated ones, p.dcm_quantum the key rounding)
%     "CasADi"        no Simulink: the firmware controller (control_task, the code of the model's
%                     Controller) in a MATLAB loop, one control period per iteration, on the
%                     averaged model (order 0 of interleavedConverterModel) + the sensor RC filters,
%                     integrated by CasADi (CVODES) with the duty held (see casadi_run below)
%   All but CasADi are the Plant variants of simulink/interleaved_3ph_converter.slx (GSSAM,
%   GSSAM_expint and GSSAM_DCM share the GSSAM variant: State update ode45 / Exact step / DCM step).
%   GSSAM_DCM and PWL: every source and load circuit and LoadCurrent, through the GSSAM's inputs
%   (GSSAM_DCM: its initial steady state with the resistor p.R_load; PWL: the resistor stays in
%   the model with a resistor load, a ZIP load or LoadCurrent is its input I_load). Dead time: modelled per edge by Simscape, SPS, PWL, Triangle and GSSAM_DCM; by GSSAM / GSSAM_expint
%   and CasADi as a duty correction (CCM, igbt_timing gssam_ext, since 2026-12-15), so the GSSAM's T/3 instants stay the
%   only switching and duty events (the reason they were built without it; adding it there
%   changes every GSSAM result).
%   The converter comes from p (converter_params, converter_mode): p.converter "Boost" (only the
%   low IGBTs), "Buck" (only the high IGBTs) or "Bidirectional" (both IGBTs of each leg, d_top =
%   1 - d, dead time p.t_dead): workspace strings gating "Low" | "High" | "Complementary", the
%   firmware's PWM modes; and the circuit on each side, p.lv_circuit / p.hv_circuit (workspace
%   strings lv_side, hv_side), whose source side sets the power flow (Boost: source on LV, Buck:
%   on HV, Bidirectional: either; on HV simulation only).
%
%   Every run starts in the periodic steady state of duty p.d0 (from the GSSAM: of order
%   p.ic_order for a switching plant, evaluated at t = 0, see below; of order Order for a GSSAM
%   plant) and applies the duty command: p.duty_profile (duty_profiles, e.g. the step of the
%   GSSAM study), or p.d0 held for the whole run.
%   Common results: res.plant, res.ctrl (Controller settings used), res.sim_time (wall time of
%   sim() [s] = init_time + exec_time + overhead), res.init_time (compile), res.exec_time (solver).
%
%   Switching plants:
%     res.t, res.IL (n_t x n_phases), res.V_LV, res.V_HV (bus voltages), res.I_load (current in
%     the load resistor, measured), res.adc: what the controller sees (ADC samples every
%     p.T_ctrl, adc bus): res.adc.t, .IL (as measured: LV -> switch node), .LV, .HV.
%     The initial state is the instantaneous value at t = 0 of each inductor current and of the
%     load-side bus voltage, from the GSSAM of order p.ic_order (12). Starting every phase at the
%     average current instead leaves a per-phase DC offset that decays only with L/R_L; a low
%     order rounds off the corner of the current triangle at t = 0 (order 3: IL 0.09 A low in
%     Bidirectional, whose period starts at the peak), which also leaves an offset of the
%     average. SPS starts at t = p.T_ctrl (see below); res.t starts there.
%
%   CasADi plant: res.t (every p.T_ctrl), res.IL, res.V_LV, res.V_HV, res.adc as the switching
%     plants, plus res.duty (main-switch duty, N x n_phases), res.IL_ref (reference applied) and
%     the controller's estimates at each period (control_task outputs, N rows): res.x_est
%     (observer state), res.theta_load ([G, IDC]), res.theta_sys ([R_L per phase, VD per phase]).
%     p sets the plant; the controller uses its own ctrl, so a plant different from the
%     controller's nominal values is p with other R_L, VD and ctrl = controller_settings(p_nominal).
%     ADC noise from p.var_* (0: off) with a fixed seed, as the model's sensor_noise.
%     The averaged model has the inductor resistance and the diode drop, not the device
%     resistances, the gate delay or the dead time (the controller runs with t_dead = 0). Only
%     the Controller option applies (no SimulationInputOnly, LoadCurrent or TimingRuns).
%
%   GSSAM plants (Order=N, default gssam_order(plant, p.converter): 6-39, the order studies of 2026-12-16):
%     res.t, res.IL, res.V_LV, res.V_HV
%                    instantaneous inductor currents (n_t x n_phases) and bus voltages,
%                    computed in the model (block "GSSAM outputs": y = C(t)*x), saved every
%                    p.log_decimation solver steps (whole run). The load-side voltage is the
%                    GSSAM state; the source side is constant (source_voltage(p)), see bus_sides
%     res.win.t, .IL, .V_LV, .V_HV
%                    the same at every solver step, only inside the windows gssam_windows(p).log
%                    (comparison windows). GSSAM_expint rebuilds them exactly between the steps
%                    (expint_dense_output, about p.expint_dense_pts points per period);
%                    res.win.y_steps keeps the model's own y at the step instants
%     res.t_dc, res.IL_avg, res.V_LV_avg, res.V_HV_avg
%                    averaged values (DC states, order 0), saved every p.log_decimation_dc steps
%                    (GSSAM_expint: only at its steps h, where the logged mean updates)
%     res.adc as the switching plants (the controller's ADC samples)
%     res.order, res.n_basis, res.n_states, res.load, res.solver
%   The harmonic states x themselves are not saved: at high orders the solver takes ~10^6 steps
%   and x has up to 84 elements (order 10), ~1 GB per run.
%   The blocks "GSSAM matrices" (ode45) and "GSSAM step" (expint) evaluate
%   gssam_matrices(d, gssam_p.order, gssam_p) as MATLAB code at each duty update. The GSSAM gets
%   the duty of its switching function u from the Controller's gate duties, without dead-time
%   compensation (t_dead = 0).
%
%   Options:
%   DCMPredictor= GSSAM_DCM: how each phase's conduction intervals are found at its pulse start:
%     "edge" (default: from the waveform's current there, closed-form integration of the period),
%     or "ccm" (no DCM: the GSSAM's assumption, with the dead time; order 0 is the averaged model).
%     The "average" predictor and DCMSubsteps were removed on 2026-12-16 (user).
%   PWL starts at the same state as Simscape (the GSSAM's CCM waveforms at t = 0); GSSAM_DCM at its
%   "ccm" steady state (dcm_steady_state); Triangle at its averaged model's CCM steady state
%   (tri_steady_state). Results: PWL and Triangle as the switching plants (res.t every
%   T_sensor), GSSAM_DCM as the GSSAM plants (res.win: y at every sample inside the windows).
%   ControllerCode= "MATLAB" (default: control_task.m, the simulation's controller) or "Firmware" (any
%     plant; sets ctrl.code = 1, and control_task passes each period on): the firmware's own C code
%     (Firmware/main/control_step.c as a MEX, converter_control/controller/firmware/firmware_control_task),
%     with the gains, model values and noise
%     settings of ctrl; what the firmware lacks (other observers, Kalman load identification, prefilter,
%     bumpless start, ...) is warned and ignored. res.controller_code says which ran. With
%     SimulationInputOnly, run "clear firmware_control_task" before each sim of the returned input.
%   Controller=ctrl: the model's Controller settings (controller_settings; default open loop,
%     the duty command above). With a closed-loop ctrl the current reference follows
%     ctrl.IL_ref_profile, whose first value ctrl.IL_ref0 is set here to the average phase
%     current of the initial steady state (bumpless start).
%   SimulationInputOnly=true: return the Simulink.SimulationInput, with every variable set,
%     without simulating (e.g. for audit_simulink_model's algebraic-loop check).
%   LoadCurrent=struct('t', t, 'I', I_load) (GSSAM, PWL and Triangle plants; an error with the others): the load is the current I_load(t)
%     (an input of the GSSAM, e.g. measured in the switching model) instead of the resistor
%     p.R_load, which is removed from A(d) (R_load = Inf). The initial state is the steady state
%     at duty p.d0 with the current I_load(0). Default (empty struct): resistor p.R_load.
%   Side circuits (p.lv_circuit / p.hv_circuit other than the DC source and the resistor:
%     "Generator" | "Variac", "ZIP", from converter_params(..., LV=, HV=); SideCircuits=true
%     forces them with the DC source and the resistor too): the
%     Simscape and SPS plants connect them to their buses (LV side / HV side, the shared
%     simulink/side_circuit.slx, domain "Simscape" / "SPS"; the SPS ZIP load sees the bus voltage
%     through the lag p.sps_zip_tau, which breaks the algebraic loop of the SPS network).
%     A GSSAM plant connects them through its inputs (Plant / GSSAM / Inputs u / Circuits): the
%     source-side circuit, with the bus capacitor, carries the current the converter delivers to
%     it (from the GSSAM state, ripple included) and gives V_src; the load-side circuit is driven
%     at the GSSAM's V_load(t) (ripple included) and gives I_load (the resistor leaves A(d)); both
%     enter the GSSAM as their averages over each GSSAM step (GSSAM_DCM: over each sample T_sensor,
%     as PWL below; until 2026-12-15 over T/3, #76). The GSSAM keeps its own step.
%     The PWL and Triangle plants connect the same source side (Source bus, the shared file source_bus.slx), driven by
%     its samples every T_sensor; its V_src is that circuit's average over the last sample T_sensor,
%     held over the next one (one sample behind; until 2026-12-15 over h = T/3, one step behind: 19 us late,
%     0.4 A RMS with the variac, #49); its resistor load stays in the PWL (Triangle) model; a ZIP load is its I_load the same way.
%     Start of an AC source: its bus capacitor and the GSSAM's initial state at p.V_src_start (the
%     loaded mean bus voltage at p.d0, from the open-loop pre-runs of loaded_start) if p has it, else
%     at source_voltage(p) (the rectifier's no-load voltage: the source then settles for ~20 ms).
%     Its Simscape blocks (winding currents, rectifier, GSSAM plant: bus capacitor) start from
%     p.src_op if p has it (Simscape and GSSAM plants; loaded_start: the state at the end of its
%     pre-run, a whole number of AC periods long, so the source's angle matches t = 0), else at
%     zero winding current (a ~4 A dip of the phase current over the first AC periods).
%     SourceOperatingPoint=true: res.src_op = that state at p.t_end (Simscape logging on).
%     SideSolver= the circuits' solver: "Variable" (default; global ode23t, MaxStep
%     T/p.side_circuit_spp, steps down at the diode commutations) or "Fixed" (Simscape local solver,
%     backward Euler, step T/p.side_circuit_spp; p.side_circuit_spp default 30, a multiple of
%     p.expint_spp). The CasADi plant has their averaged models (casadi_plant: the ZIP law of the
%     load voltage; the generator + rectifier as an averaged 3-phase diode bridge with commutation
%     overlap, continuous conduction, its no-load voltage ~0.95 of the switching models'). Without
%     circuits a GSSAM plant runs as before
%     (constant V_src, resistor in A(d) or LoadCurrent): saved runs unchanged.
%     LogWindows= GSSAM plants: [t_start t_end] rows where y is saved at every step (res.win),
%     in place of gssam_windows(p).log; [0 p.t_end] keeps the ripple of the whole run (lower
%     p.expint_dense_pts for long runs). res.est (controller_results): what the controller used
%     every control period (IL, V_LV, V_HV, IL_ref) and its duty, for every plant.
%   MaxRunTime (GSSAM plants): limit on the execution wall time in seconds (Simulink TimeOut;
%     compile time is not counted). Default: from p.max_run_time = [limit at order 1, limit at
%     order 10], linear in the order, at least 60 s (NaN: that default). A run that hits it stops with the error
%     simulate_converter:timeout.
%   TimingRuns=N > 0: after the run, simulate the same input N more times (outputs discarded)
%     only to time the execution, which varies run to run by more than the difference between
%     close orders. A sample over 1.25x the median of the others is run again (up to 3 times; a
%     memory or OS hiccup). res.exec_times = the N samples [s], res.exec_time = their mean,
%     res.exec_time_std, res.exec_time_main = the main run's (it includes first-call costs:
%     the first run of a MATLAB session takes several times longer). Default 0: one run.
%   Cache (default true): a Simscape / SPS run is saved in Matlab/reference_runs/ (run_cache:
%     key = p without the GSSAM-only fields, the options that change the result, a hash of the
%     plants' subsystem files, dictionaries and, in closed loop, the controller code) and a later
%     call with the same key loads it instead of simulating (res.cache_loaded, res.cache_name;
%     its sim / exec times are the saved run's). Not with SimulationInputOnly, TimingRuns or
%     p.src_op. Refresh=true simulates and saves again: after a change of the Simscape / SPS
%     variants inside interleaved_3ph_converter.slx, of simulate_converter itself, or of the
%     Controller's open-loop path, which the key does not see (run_cache).

    arguments
        p (1,1) struct
        options.Plant (1,1) string = "PWL"   % one of plant_names (checked below); GSSAM_expint until 2026-12-16
        options.DCMPredictor (1,1) string {mustBeMember(options.DCMPredictor, ["ccm", "edge"])} = "edge"
        options.Order (1,1) double = NaN   % NaN: gssam_order (36 on 2026-12-15, 12 before, #3)
        options.Controller struct = struct([])
        options.ControllerCode (1,1) string {mustBeMember(options.ControllerCode, ["MATLAB", "Firmware"])} = "MATLAB"
        options.SimulationInputOnly (1,1) logical = false
        options.LoadCurrent (1,1) struct = struct()
        options.TimingRuns (1,1) double {mustBeInteger, mustBeNonnegative} = 0
        options.MaxRunTime (1,1) double = NaN
        options.SideCircuits (1,1) logical = false
        options.SideSolver (1,1) string {mustBeMember(options.SideSolver, ["Variable", "Fixed"])} = "Variable"
        options.LogWindows (:,2) double = zeros(0, 2)
        options.SourceOperatingPoint (1,1) logical = false
        options.Cache (1,1) logical = true
        options.Refresh (1,1) logical = false
    end
    mustBeMember(options.Plant, plant_names());   % the plants (plant_names: one list, also run_plant_study)

    % Simscape / SPS: a saved run with the same key (run_cache) instead of simulating
    cached = options.Cache && ismember(options.Plant, ["Simscape", "SPS"]) && ~options.SimulationInputOnly ...
             && options.TimingRuns == 0 && ~isfield(p, 'src_op');
    if cached && ~options.Refresh
        [res, file] = run_cache("load", p, options);
        if ~isempty(res)
            [~, res.cache_name] = fileparts(file);
            res.cache_loaded = true;
            fprintf("  %s: loading saved run %s\n", options.Plant, res.cache_name);
            return
        end
    end
    p_key = p;                                    % the key is the caller's p (changed below)

    plant = options.Plant;
    src_op = [];                                  % applied below (not a model parameter of p)
    if isfield(p, 'src_op')
        src_op = p.src_op;
        p = rmfield(p, 'src_op');
    end
    if ~isfield(p, 'adc_mode')                    % runs saved before 2026-12-08
        p.adc_mode = "Burst";  p.f_dma = 40e3;
    end
    if plant == "CasADi" && p.adc_mode ~= "Burst"
        error("simulate_converter:adc", "Plant ""CasADi"" samples like the burst only (p.adc_mode = ""Burst"").");
    end
    p.T_dma_scan = 1/(p.f_dma*(p.n_phases + 2));   % DMA: one conversion (one channel) per T_dma_scan
    [src_side, ~, src_circuit, load_circuit] = bus_sides(p);
    circuits = options.SideCircuits || src_circuit ~= "DC" || load_circuit ~= "Resistor";
    if circuits && startsWith(plant, "GSSAM") && ~isempty(fieldnames(options.LoadCurrent))
        error("simulate_converter:sideCircuit", "LoadCurrent and the side circuits both set the load.");
    end
    if plant == "CasADi"
        if options.SimulationInputOnly || options.TimingRuns > 0 || ~isempty(fieldnames(options.LoadCurrent))
            error("simulate_converter:casadi", "Plant ""CasADi"" takes only the Controller option.");
        end
        ctrl = options.Controller;
        if isempty(ctrl)
            ctrl = controller_settings(p);             % open loop
        end
        ctrl.code = double(options.ControllerCode == "Firmware");
        res = casadi_run(p, ctrl, circuits);
        return
    end
    if startsWith(plant, "GSSAM")
        if isnan(options.Order)
            options.Order = gssam_order(plant, p.converter);
        end
        mustBeInteger(options.Order);  mustBeNonnegative(options.Order);
    end
    max_run_time = options.MaxRunTime;
    if isnan(max_run_time)
        lim_order = options.Order;
        if isnan(lim_order), lim_order = 36; end   % plants without an order: the limit they had at the old default 36
        max_run_time = max(60, interp1([1 10], p.max_run_time, lim_order, "linear", "extrap"));
    end
    gssam = startsWith(plant, "GSSAM");
    expint = plant == "GSSAM_expint";
    gssam_dcm = plant == "GSSAM_DCM";
    sampled = ismember(plant, ["PWL", "Triangle"]);   % one block call every T_sensor
    if gssam_dcm && options.DCMPredictor == "edge" && options.Order == 0
        error("simulate_converter:dcm", "The ""edge"" predictor needs the waveform (Order >= 1).");
    end
    if ~(gssam || sampled) && ~isempty(fieldnames(options.LoadCurrent))
        % #67: the Simscape / SPS plants have no current-load input (they ran with the resistor removed)
        error("simulate_converter:loadCurrent", "LoadCurrent needs a GSSAM, PWL or Triangle plant, not ""%s"".", plant);
    end
    order = p.ic_order;
    if gssam
        order = options.Order;
    end
    n_basis = 1 + 2*order;
    n_states = n_basis*(p.n_phases + 1);

    % gssam_matrices arguments, numeric only (a Simulink parameter): the leg (gssam_leg: source
    % side, current direction, which IGBT u drives) and C, the load-side bus capacitance
    % Pulse delay: gate driver, plus the dead time's shift of the Bidirectional with the source on
    % LV (p.t_dead_shift,
    % converter_params: the compensated switching plant's low pulse starts t_dead late in CCM)
    % IGBT switching delays (igbt_timing): u's pulse starts tm.gssam_delay after the PWM edge and is
    % tm.gssam_ext*T longer (Duty of u adds gssam_p.d_ext); GSSAM_DCM and Triangle: in their gates (dcm_leg, tri_p)
    tm = igbt_timing(p);
    t_delay = tm.gssam_delay;
    if isfield(p, 't_dead_shift') && ~gssam_dcm && plant ~= "Triangle"   % GSSAM_DCM, Triangle: the dead time is in their model
        t_delay = t_delay + p.t_dead_shift;
    end
    gssam_p = struct('order', order, ...
                     'L', p.L, 'C', load_capacitance(p), 'ESR', p.ESR, 'R_L', [p.R_L, p.R_closed, p.R_open], 'R_load', p.R_load, 'T', p.T, 't_delay', t_delay, ...
                     'n', n_states, 'n_basis', n_basis, 'n_phases', p.n_phases);
    gssam_p.d_ext = tm.gssam_ext*(~gssam_dcm);     % duty extension of u (Duty of u; GSSAM_DCM: in its gates)
    gssam_p.h = p.T/p.expint_spp;                  % exact step (Exact step choice)
    gssam_p.T_phase = p.T/p.n_phases;              % per-phase duty latch and matrix update
    leg = gssam_leg(p);
    gssam_p.src_lv = leg.src_lv;                    % source on LV (state V_HV) or on HV (state V_LV)
    gssam_p.i_dir = leg.i_dir;                      % current states i_dir*IL
    gssam_p.u_low = leg.u_low;                      % u is the low IGBT (else the high one)
    gssam_p.u_src = [source_voltage(p); p.VD];      % constant inputs [V_src; VD]
    gssam_p.VD = p.VD;
    gssam_p.vi_ratio = p.VI/p.VD;                   % IGBT threshold on the VD input (gssam_matrices, converter_params)
    if (sampled || gssam_dcm) && ~isfield(p, 'pwl_src_step')
        % PWL / Triangle (#49) and GSSAM_DCM (#76): their source circuits' V_src (and a ZIP load's I_load)
        % are averaged over the last sample, not over the last GSSAM step: they step every T_sensor, and
        % with T/3 they lagged the variac's 360 Hz ripple by T/3 + T_sensor (19 us; 0.23 A RMS in
        % boost_variac). GSSAM_DCM's phase starts stay every T_phase (gssam_dcm_step)
        gssam_p.h = p.T_sensor;
    elseif sampled || gssam_dcm
        gssam_p.h = p.pwl_src_step;                 % test hook: the old T/3 average
    end
    gssam_p.inv_h = 1/gssam_p.h;                    % step average of the side circuits' signals

    % Load of a GSSAM plant: resistor R_load (I_load = 0), or current I_load(t) with R_load removed
    current_load = (gssam || sampled) && ~isempty(fieldnames(options.LoadCurrent));
    I0 = 0;
    I_load_ts = timeseries([0; 0], [0; p.t_end]);
    if current_load
        gssam_p.R_load = Inf;
        lc = options.LoadCurrent;
        [t_lc, i_lc] = unique(lc.t(:));                   % From Workspace needs increasing time
        I_load_ts = timeseries(lc.I(i_lc), t_lc);
        I0 = interp1(t_lc, lc.I(i_lc), 0);
    end

    % Start in the periodic steady state of the initial duty, at the source bus's start voltage
    % u's duty: the written one (p.d0 plus the dead-time compensation, i_dir*t_comp/T: D_bot = d + sign(IL)*t_comp/T)
    % plus the duty correction of the delays and the dead time
    d_u0 = p.d0 + leg.i_dir*tm.t_comp/p.T + tm.gssam_ext;
    [A, B] = gssam_matrices(min(max(d_u0, 0), 1)*ones(p.n_phases, 1), order, gssam_p);
    x0 = -A\(B*[start_voltage(p); p.VD; I0]);
    if gssam_dcm
        % GSSAM_DCM: its own matrices (conduction intervals; dead time with the Controller's
        % compensation in CCM), the GSSAM's states, read by the same output blocks
        gssam_p.T_sensor = p.T_sensor;
        gssam_p.dcm = dcm_leg(p);
        gssam_p.dcm_predictor = find(["ccm", "edge"] == options.DCMPredictor);
        % propagator cache key: interval positions rounded to T*2^-30 (5e-14 s at 20 kHz), well above
        % the rounding of t mod T, so that a periodic steady state repeats its keys (gssam_dcm_step;
        % effect on the currents < 0.2 uA, 2026-12-11); p.dcm_quantum overrides it (0: exact keys)
        gssam_p.dcm_quantum = 2^-30*p.T;
        if isfield(p, 'dcm_quantum')
            gssam_p.dcm_quantum = p.dcm_quantum;
        end
        gssam_p.dcm.V_src = start_voltage(p);       % its steady state at the source bus's start voltage
        x0 = dcm_steady_state(p, gssam_p.dcm, order);
        if current_load || circuits
            gssam_p.dcm.R_load = Inf;                 % the load is the input I_load (started with the resistor)
        end
    end

    ctrl = options.Controller;
    if isempty(ctrl)
        ctrl = controller_settings(p);                 % open loop
    end
    ctrl.code = double(options.ControllerCode == "Firmware");   % control_task.m or the firmware's C code
    [simIn, ctrl] = simulation_input(p, plant, ctrl, x0, n_basis);
    if sampled || gssam_dcm
        % sampled every T_sensor (the Sensors' step): fixed-step discrete solver
        simIn = simIn.setModelParameter("SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
            "FixedStep", num2str(p.T_sensor, 17));
    end
    if plant == "PWL"
        % the exact switched model starts where Simscape does: the GSSAM's (CCM) waveforms at t = 0
        pwl_p = dcm_leg(p);
        [IL0, V_load0] = waveforms_at_t0(x0, n_basis, p.n_phases);
        pwl_p.x0 = [gssam_p.i_dir*IL0(:); V_load0];
        pwl_p.T_sensor = p.T_sensor;
        pwl_p.ns = 1;                                    % one sample per call (the block's step T_sensor)
        pwl_p.V_src = start_voltage(p);                  % source bus at t = 0 (then the Source bus input)
        if current_load || load_circuit == "ZIP"
            % the load is the Source bus's I_load (LoadCurrent's I_load_ts, or the ZIP load-side
            % circuit's average over each h, held over the next), not the resistor
            pwl_p.current_load = 1;
            pwl_p.R_load = Inf;
            pwl_p.I_load0 = I0;
            if ~current_load
                pwl_p.I_load0 = V_load0/p.R_load;        % ZIP: its power is the resistor's at the start
            end
        end
        simIn = simIn.setVariable("pwl_p", pwl_p);
        solver_str = sprintf("exact event-driven, sampled every T/%d", p.sensor_spp);
    end
    if plant == "Triangle"
        % averaged model + period shapes (tri_step), same pulse delay as the GSSAM plants; starts at
        % its CCM steady state at the source bus's start voltage (the means Simscape and PWL start at)
        tri_p = tri_params(p, tm.start);
        tri_p.T_sensor = p.T_sensor;
        tri_p.V_src = start_voltage(p);
        tri_p.d_ext = tm.t_ext/p.T;                % single switch: the pulse extension (tri_step adds it)
        d_tri0 = min(p.d0 + tri_p.d_ext*(p.d0 > 0), 1);
        if converter_mode(p).gating == "Complementary"
            tri_p.t_dead = tm.t_dead;              % effective per-edge dead time (tri_dead_time); the Controller compensates
        end
        if current_load || load_circuit == "ZIP"
            % the load is the Source bus's I_load (as the PWL), not the resistor
            I_tri0 = I0;
            if ~current_load
                I_tri0 = tri_steady_state(tri_p, d_tri0).'*[zeros(p.n_phases, 1); 1/p.R_load];   % ZIP: the resistor's current at the start
            end
            tri_p.current_load = 1;
            tri_p.R_load = Inf;
            tri_p.I_load0 = I_tri0;
        end
        tri_p.x0 = tri_steady_state(tri_p, d_tri0);
        simIn = simIn.setVariable("tri_p", tri_p);
        solver_str = sprintf("averaged model + period shapes, sampled every T/%d", p.sensor_spp);
    end

    if (gssam || sampled) && circuits
        % Side circuits (Inputs u / Circuits): the GSSAM gives them V_load(t) and the current it
        % draws from the source bus (ripple included); they give back the averages over each
        % GSSAM step of the source voltage and the load current. The resistor leaves A(d).
        % PWL / Triangle (Source bus: source_bus.slx, Circuits): the same source side, driven by the PWL
        % samples; its resistor stays in the PWL model (the load side's I_load is used only with ZIP)
        X0 = reshape(x0, n_basis, p.n_phases + 1);
        I_load0 = X0(1, end)/gssam_p.R_load;
        if gssam
            gssam_p.R_load = Inf;
        end
        simIn = simIn.setVariable("gssam_inputs", "Circuits");
        simIn = simIn.setVariable("side_avg_ic", -[start_voltage(p); I_load0]*gssam_p.h);
        side_spp = 30;
        if isfield(p, 'side_circuit_spp')
            side_spp = p.side_circuit_spp;
        end
        if mod(side_spp, p.sensor_spp) ~= 0
            error("simulate_converter:step", "p.side_circuit_spp = %d must be a multiple of p.sensor_spp = %d.", ...
                  side_spp, p.sensor_spp);
        end
        if mod(side_spp, p.expint_spp) ~= 0
            error("simulate_converter:step", "p.side_circuit_spp = %d must be a multiple of p.expint_spp = %d.", ...
                  side_spp, p.expint_spp);
        end
        side_step = num2str(p.T/side_spp, 17);
    end
    if sampled
        % its Source bus reads gssam_p (u_src, the step h, VD) and I_load_ts, as the GSSAM's inputs
        simIn = simIn.setVariable("gssam_p", gssam_p);
        simIn = simIn.setVariable("I_load_ts", I_load_ts);
        if circuits
            circ = "interleaved_3ph_converter/Plant/" + plant + "/Source bus/Source/Circuits/";
            if options.SideSolver == "Fixed"
                for sc = ["Solver source side", "Solver load side"]
                    simIn = simIn.setBlockParameter(char(circ + sc), 'UseLocalSolver', 'on');
                    simIn = simIn.setBlockParameter(char(circ + sc), 'LocalSolverSampleTime', char(side_step));
                end
                simIn = simIn.setModelParameter("FixedStep", side_step);
                solver_str = solver_str + sprintf(", side circuits local solver T/%d", side_spp);
            else
                simIn = simIn.setModelParameter("SolverType", "Variable-step", "Solver", "ode23t", ...
                                                "RelTol", num2str(p.rel_tol), "AbsTol", num2str(p.abs_tol), ...
                                                "MaxStep", side_step);
                solver_str = solver_str + sprintf("; ode23t (side circuits), RelTol %g, MaxStep T/%d", ...
                                                  p.rel_tol, side_spp);
            end
        end
    end
    if gssam
        simIn = simIn.setVariable("gssam_p", gssam_p);
        simIn = simIn.setVariable("x0", x0);
        simIn = simIn.setVariable("I_load_ts", I_load_ts);
        t_change = [];                            % ripple logged around the first change
        if ctrl.mode ~= 0
            t_change = ctrl.IL_ref_profile.t(2);  %   closed loop: of the reference
        elseif isfield(p, 'duty_profile') && numel(p.duty_profile.t) > 1
            t_change = p.duty_profile.t(2);       %   open loop: of the duty
        end
        windows = gssam_windows(p, t_change);
        if ~isempty(options.LogWindows)
            windows.log = options.LogWindows;     % e.g. [0 p.t_end]: the ripple over the whole run
        end
        simIn = simIn.setVariable("log_windows", windows.log);
        simIn = simIn.setModelParameter("TimeOut", max_run_time);
        if gssam_dcm
            solver_str = sprintf("DCM exact step, sampled every T/%d, predictor %s", ...
                                 p.sensor_spp, options.DCMPredictor);
        elseif expint
            % Every phase takes its duty (i-1)*T/n_phases after an update: on a step boundary
            if mod(p.expint_spp, p.n_phases) ~= 0
                error("simulate_converter:step", "p.expint_spp = %d must be a multiple of n_phases = %d.", ...
                      p.expint_spp, p.n_phases);
            end
            % fixed-step discrete solver: base step T_sensor (the Sensors filter the ripple of y, as
            % with the switching plants); the state update keeps its step h, a multiple of it
            if mod(p.sensor_spp, p.expint_spp) ~= 0
                error("simulate_converter:step", "p.sensor_spp = %d must be a multiple of p.expint_spp = %d.", ...
                      p.sensor_spp, p.expint_spp);
            end
            simIn = simIn.setModelParameter("SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
                "FixedStep", num2str(p.T_sensor, 17));
            solver_str = sprintf("exact step T/%d", p.expint_spp);
        else
            simIn = simIn.setModelParameter("SolverType", "Variable-step", "Solver", "ode45", ...
                                            "RelTol", num2str(p.rel_tol), "AbsTol", num2str(p.abs_tol), ...
                                            "MaxStep", num2str(p.max_step, 17));
            solver_str = sprintf("ode45, RelTol %g, AbsTol %g, MaxStep T/%g", p.rel_tol, p.abs_tol, p.T/p.max_step);
        end
        if circuits
            % Side circuits: their own fixed step T/side_spp (Simscape local solver, backward
            % Euler; the model's base step), or the global variable-step solver ode23t (step down
            % at the diode commutations, at most T/side_spp to follow the ripple). The GSSAM keeps
            % its own step either way (exact step: discrete blocks at h)
            circ = "interleaved_3ph_converter/Plant/GSSAM/Inputs u/Circuits/";
            if options.SideSolver == "Fixed"
                for sc = ["Solver source side", "Solver load side"]
                    simIn = simIn.setBlockParameter(char(circ + sc), 'UseLocalSolver', 'on');
                    simIn = simIn.setBlockParameter(char(circ + sc), 'LocalSolverSampleTime', char(side_step));
                end
                if expint
                    simIn = simIn.setModelParameter("FixedStep", side_step);
                end
                solver_str = solver_str + sprintf(", side circuits local solver T/%d", side_spp);
            else
                simIn = simIn.setModelParameter("SolverType", "Variable-step", "Solver", "ode23t", ...
                                                "RelTol", num2str(p.rel_tol), "AbsTol", num2str(p.abs_tol), ...
                                                "MaxStep", side_step);
                solver_str = sprintf("ode23t (side circuits), RelTol %g, MaxStep T/%d", p.rel_tol, side_spp);
            end
        end
    else
        if isfield(p, 'sw_rel_tol')                   % runs saved before: the model's own RelTol 1e-4
            simIn = simIn.setModelParameter("RelTol", num2str(p.sw_rel_tol), "AbsTol", num2str(p.sw_abs_tol));
        end
        if isfield(p, 'sw_log_spp')                   % denser log (#4): the solver's interpolation on a T/sw_log_spp
            t_change = [];                             %   grid inside the comparison windows (gssam_windows.log,
            if ctrl.mode ~= 0                          %   as the GSSAM's y_win); the whole run on that grid
                t_change = ctrl.IL_ref_profile.t(2);   %   ran out of memory in the long source runs
            elseif isfield(p, 'duty_profile') && numel(p.duty_profile.t) > 1
                t_change = p.duty_profile.t(2);
            end
            wl = gssam_windows(p, t_change).log;
            t_start = (plant == "SPS")*p.T_ctrl;       % the run's start (SPS: T_ctrl, below)
            dt = p.T/p.sw_log_spp;
            t_out = [];
            for k = 1:size(wl, 1)
                t_out = [t_out, max(wl(k, 1), t_start):dt:min(wl(k, 2), p.t_end)]; %#ok<AGROW>
            end
            simIn = simIn.setModelParameter("OutputOption", "AdditionalOutputTimes", ...
                "OutputTimes", mat2str(unique(t_out), 17));
        end
        if plant == "SPS"
            % SPS: its switch logic places an event at the start (the initial currents move to the
            % diodes), ~1e-30 s after t = 0, which the PWM blocks' phase delays (MCPWM) reject. The
            % model is periodic in T_ctrl (a multiple of T) and starts in the periodic steady state,
            % so the SPS run starts at t = p.T_ctrl: same PWM phases, controller samples and duty
            % step; res.t starts at p.T_ctrl.
            simIn = simIn.setModelParameter("StartTime", num2str(p.T_ctrl, 17));
        end
    end

    if ~isempty(src_op) && plant ~= "SPS"
        % The AC source's Simscape blocks start from a stored state (loaded_start): winding currents,
        % rectifier and (GSSAM plant) bus capacitor, instead of zero currents at V_src0
        roots = source_op_roots(plant, src_side);
        op = set(simscape.op.OperatingPoint, roots(1), src_op.circuit);
        if numel(roots) > 1 && ~isempty(src_op.C_src)
            op = set(op, roots(2), src_op.C_src);
        end
        simIn = simIn.setVariable("src_op", op);
        simIn = simIn.setModelParameter("SimscapeUseOperatingPoints", "on", "SimscapeOperatingPoint", "src_op");
    end
    if options.SourceOperatingPoint
        simIn = simIn.setModelParameter("SimscapeLogType", "all");   % the log keeps its last points: enough for t_end
    end

    if plant ~= "SPS" && any(ismember([p.lv_circuit, p.hv_circuit], setdiff(source_circuits(), "DC")))
        % AC source (#77): the Simscape diode bridge (the Simscape plant's, or the averaged plants' source
        % circuit) chatters at its zero crossings (stops at t ~ 0 with the datasheet Vf); adaptive location
        % gets through and leaves runs that already ran unchanged to the digit. SPS: its own diodes, no chatter
        simIn = simIn.setModelParameter("ZeroCrossAlgorithm", "Adaptive");
    end

    if options.SimulationInputOnly
        res = simIn;     % set up, not run
        return
    end

    if gssam
        fprintf("  GSSAM order %d (%d states, %s): simulating %.2f s (limit %.0f s)...\n", ...
                order, n_states, solver_str, p.t_end, max_run_time);
    elseif sampled
        fprintf("  %s model (%s, %s): simulating %.2f s...\n", plant, run_name(p), solver_str, p.t_end);
    else
        fprintf("  Switching model (%s, %s): simulating %.2f s at f_sw = %.0f kHz...\n", ...
                plant, run_name(p), p.t_end, p.f_sw/1e3);
    end
    reload_if_impedance_changed(p);
    clear firmware_control_task   % ControllerCode "Firmware": its C state restarts (control_task's persistents
                                  % restart with the model)
    t_sim = tic;
    out = sim(simIn);
    res.sim_time = toc(t_sim);
    timing = out.SimulationMetadata.TimingInfo;
    res.init_time = timing.InitializationElapsedWallTime;   % compile / code build
    res.exec_time = timing.ExecutionElapsedWallTime;        % solver run
    if gssam
        % Stopped by the time limit? (TimeOut ends the run with a warning, not an error)
        t_last = 0;
        if ismember("y", string(out.who)) && ~isempty(out.y.time)
            t_last = out.y.time(end);
        end
        if t_last < p.t_end - p.T
            error("simulate_converter:timeout", ...
                  "Order %d stopped at t = %.3f s of %.3f s: execution over MaxRunTime = %.0f s " + ...
                  "(compile %.1f s, execution %.1f s).", ...
                  order, t_last, p.t_end, max_run_time, res.init_time, res.exec_time);
        end
    end
    fprintf("    done in %.1f s (compile %.1f s, execution %.1f s)\n", res.sim_time, res.init_time, res.exec_time);

    res.plant = plant;
    res.controller_code = options.ControllerCode;
    res.ctrl = ctrl;
    if options.SourceOperatingPoint
        res.src_op = source_operating_point(out.simlog, p.t_end, plant, src_side);
    end
    if gssam
        res = gssam_results(res, out, p, gssam_p, windows, expint);
        res.load = "resistor";
        if current_load
            res.load = "current";
        end
        if circuits
            % Source side: the side circuit's voltage (the GSSAM input V_src, the average over
            % each GSSAM step), from the logged meas, not the constant of p
            res.load = "circuits";
            source_side = bus_sides(p);
            V_src = out.("V_" + source_side);
            f_src = "V_" + source_side;
            res.(f_src) = interp1(V_src.Time, V_src.Data(:), res.t, "previous", "extrap");
            res.(f_src + "_avg") = interp1(V_src.Time, V_src.Data(:), res.t_dc, "previous", "extrap");
            res.win.(f_src) = interp1(V_src.Time, V_src.Data(:), res.win.t, "previous", "extrap");
        end
        res.solver = solver_str;
    else
        res = switching_results(res, out);
    end
    res = controller_results(res, out, p, ctrl);

    if options.TimingRuns > 0
        clear out
        res.exec_time_main = res.exec_time;
        res.exec_times = timing_runs(simIn, options.TimingRuns);
        res.exec_time = mean(res.exec_times);
        res.exec_time_std = std(res.exec_times);
        fprintf("    execution over %d timing runs: %.3f +- %.3f s (min %.3f, max %.3f)\n", ...
                options.TimingRuns, res.exec_time, res.exec_time_std, min(res.exec_times), max(res.exec_times));
    end
    if cached
        res.cache_loaded = false;
        [~, res.cache_name] = fileparts(run_cache("save", p_key, options, res));
    end
end

function reload_if_impedance_changed(p)
%RELOAD_IF_IMPEDANCE_CHANGED Close the loaded model when the AC source's impedance option changes.
%   The source block's impedance_option (ac_source_values: 0 ideal variac, 4 the generator's
%   series R and L) is a compile-time setting: a loaded model run with the other value failed to
%   compile ("Invalid parameter type set at G_parasitic ... Got type string", a generator run
%   right after a variac run, 2026-12-08). The value of the last run is kept in the root's appdata
%   (it survives clear all); unknown (none kept) counts as changed. The next sim loads it again.
    mdl = "interleaved_3ph_converter";
    imp = ac_source_values(p).impedance_option;
    last = getappdata(0, "simulate_converter_impedance_option");
    if bdIsLoaded(mdl) && (isempty(last) || last ~= imp)
        if get_param(mdl, 'Dirty') == "on"
            warning("simulate_converter:dirtyModel", "%s has unsaved changes: not reloaded although the AC " + ...
                    "source's impedance option may have changed (save it if the run fails to compile).", mdl);
        else
            close_system(mdl, 0);
        end
    end
    setappdata(0, "simulate_converter_impedance_option", imp);
end

function res = switching_results(res, out)
%SWITCHING_RESULTS Logged signals of a switching run (Simscape or SPS).
    res.t = out.IL.Time;
    res.IL = squeeze(out.IL.Data);
    if size(res.IL, 1) ~= numel(res.t)
        res.IL = res.IL.';
    end
    res.V_LV = interp1(out.V_LV.Time, squeeze(out.V_LV.Data), res.t);
    res.V_HV = interp1(out.V_HV.Time, squeeze(out.V_HV.Data), res.t);
    res.I_load = interp1(out.I_load.Time, squeeze(out.I_load.Data), res.t);
    res = adc_results(res, out);
end

function res = adc_results(res, out)
%ADC_RESULTS What the controller sees (the logged adc bus, every plant of the model): res.adc.t,
%   .IL (as measured: LV -> switch node), .LV, .HV. With the DMA sampling the bus carries each
%   channel's block of readings: .IL / .LV / .HV are the block means and res.adc.block the blocks
%   (.IL n x M x samples, .LV / .HV M x samples; one column per reading, oldest first).
    res.adc.t = out.adc.LV.Time;
    N = numel(res.adc.t);
    IL = out.adc.IL.Data;  LV = out.adc.LV.Data;  HV = out.adc.HV.Data;
    if numel(LV) > N                              % DMA blocks
        LV = reshape(LV, [], N);  HV = reshape(HV, [], N);
        IL = reshape(IL, [], size(LV, 1), N);     % n x M x N
        res.adc.block = struct('IL', IL, 'LV', LV, 'HV', HV);
        res.adc.IL = squeeze(mean(IL, 2)).';
        res.adc.LV = mean(LV, 1).';
        res.adc.HV = mean(HV, 1).';
        return
    end
    res.adc.IL = squeeze(IL);
    if size(res.adc.IL, 1) ~= N
        res.adc.IL = res.adc.IL.';
    end
    res.adc.LV = squeeze(LV);
    res.adc.HV = squeeze(HV);
end

function res = controller_results(res, out, p, ctrl)
%CONTROLLER_RESULTS What the controller used, every control period (Controller's x_est log and
%   duty log), in res.est, the same struct for every plant (casadi_run fills it too):
%     t            update instants
%     IL           phase currents the laws used: the ADC samples, or the observer's estimate when
%                  it is on (x_est), in the results' direction (source -> load: ctrl.ref_sign
%                  times the control direction)
%     V_LV, V_HV   bus voltages the laws used
%     D_bot, D_top the duties written (after the limits and the dead-time compensation)
%     duty         the switched IGBT's duty: D_top in the buck mode (pwm_mode 1), D_bot otherwise
%     IL_ref       the reference per phase (results' direction): ctrl.IL_ref_profile at est.t
    n = p.n_phases;
    est.t = out.x_est.Time(:);
    X = as_rows(out.x_est.Data, numel(est.t));
    est = controller_estimate(est, X, n, ctrl);
    est.D_bot = as_rows(out.duty.D_bot.Data, numel(est.t));
    est.D_top = as_rows(out.duty.D_top.Data, numel(est.t));
    est.duty = est.D_bot;
    if converter_mode(p).pwm_mode == 1
        est.duty = est.D_top;
    end
    res.est = est;
end

function est = controller_estimate(est, X, n, ctrl)
%CONTROLLER_ESTIMATE Currents, voltages and reference of res.est from the controller's x_est
%   (rows: [IL (control direction); V_LV; V_HV; ...]) at the instants est.t.
    est.IL = ctrl.ref_sign*X(:, 1:n);
    est.V_LV = X(:, n + 1);
    est.V_HV = X(:, n + 2);
    est.IL_ref = reference_at(ctrl, est.t);
end

function res = gssam_results(res, out, p, gssam_p, windows, expint)
%GSSAM_RESULTS Logged signals of a GSSAM run (y, y_win, y_dc; expint_win for the exact step).
    res.order = gssam_p.order;
    res.n_basis = gssam_p.n_basis;
    res.n_states = gssam_p.n;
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
        n = gssam_p.n;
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
    if expint
        % y_dc is logged every T_sensor but the exact step updates it once per step h (held in
        % between): keep the step instants, so interp1 reads the mean, not a staircase (#57)
        on_step = abs(res.t_dc/gssam_p.h - round(res.t_dc/gssam_p.h)) < 1e-6;
        res.t_dc = res.t_dc(on_step);
        y_dc = y_dc(on_step, :);
    end
    res.IL_avg = y_dc(:, 1:p.n_phases);
    res = bus_voltages(res, y_dc(:, end), p, "_avg");
    res = adc_results(res, out);
end

function [simIn, ctrl] = simulation_input(p, plant, ctrl, x0, n_basis)
%SIMULATION_INPUT Simulink.SimulationInput of simulink/interleaved_3ph_converter.slx.
%   [simIn, ctrl] = SIMULATION_INPUT(p, plant, ctrl, x0, n_basis) sets the variables
%   every plant needs:
%     plant      "Simscape" | "SPS" | "PWL" | "Triangle" | "GSSAM" | "GSSAM_expint" | "GSSAM_DCM" (the Plant
%                variant; the three GSSAM plants share Plant / GSSAM, its State update variant)
%     lv_side, hv_side
%                what each bus is connected to (the LV side / HV side variants of the
%                switching plants), from p.lv_circuit / p.hv_circuit: "Source" (ideal DC
%                source, "DC"), "Generator" (3-phase generator + diode rectifier),
%                "Variac" (the same circuit fed by the grid through a variac), "Load"
%                (resistor p.R_load, "Resistor") or "ZIP" (ZIP load)
%     ac_source, zip_load
%                block values of those circuits (always set): ac_source.V_ll_rms (line-line RMS
%                voltage), .f [Hz], .R, .L (per phase) of the 3-phase source behind the
%                rectifier (ac_source_values: generator or variac); zip_load.V0, .P0, .z, .i,
%                .p (fractions), .V_min, .w_sps
%     gating     "Low" | "High" | "Complementary": the MCPWM variant, the firmware's three PWM
%                modes (PWM_MODE_BOOST drives the low IGBTs, PWM_MODE_BUCK the high ones,
%                PWM_MODE_COMPLEMENTARY both), from p (gssam_leg: which IGBT u drives)
%     pwm_mode   the Controller's mode (converter_mode), the firmware's PWM mode: 0 boost, 1 buck,
%                2 complementary (either flow; the load side is ctrl.load_hv)
%     ctrl       Controller settings (controller_settings); ctrl.IL_ref0 (the first value of
%                ctrl.IL_ref_profile) is set here to the average phase current of the initial
%                state (bumpless closed-loop start)
%     IL_ref_profile
%                current reference per phase (block IL_ref, From Workspace, held between
%                points): ctrl.IL_ref_profile
%     t_dead     dead time of the complementary gates (p.t_dead, the MCPWM's) for a plant that models it
%                (Simscape, SPS, PWL, Triangle, GSSAM_DCM) with complementary gating; 0 for the GSSAM
%                and GSSAM_expint plants (no dead time in the model)
%     t_dead_comp
%                the block Dead-time compensation (outside the Controller): igbt_timing(p).t_comp, the
%                effective dead time (p.t_dead minus the IGBT delay difference, 1.42 us) in the
%                complementary gating with p.dead_time_comp, else 0 (off)
%     T_pwm      PWM period (PWM_Shifter, dead-time compensation)
%     duty_profile
%                duty command of the main switch (block Duty, From Workspace, held between
%                points): p.duty_profile = struct('t', t, 'd', d) (t column [s], d one row per
%                time, 1 or n_phases columns; duty_profiles) if p has it, else p.d0
%     IL0, V_LV0, V_HV0
%                initial values (inductor currents as measured, LV -> switch node; bus voltages;
%                sensor filters) from the GSSAM state x0 (current states i_dir*IL) (n_basis = 2*order + 1): its waveforms at t = 0 for a
%                switching plant; its DC states for a GSSAM plant, whose Sensors filter the
%                averaged outputs (there they only set the sensor filters)
%   and links the component dictionaries of p at their nominal values.
%   simulate_converter adds the plant-specific variables and settings.

    arguments
        p (1,1) struct
        plant (1,1) string {mustBeMember(plant, ["Simscape", "SPS", "PWL", "Triangle", "GSSAM", "GSSAM_expint", "GSSAM_DCM"])}
        ctrl (1,1) struct
        x0 (:,1) double
        n_basis (1,1) double {mustBeInteger, mustBePositive}
    end

    mode = converter_mode(p);
    if p.n_phases ~= 3 || p.switch_mode ~= double(mode.gating == "Complementary" && mode.flow == "Buck")
        error("simulate_converter:unsupported", ...
              "interleaved_3ph_converter is 3-phase, with switch_mode 0 (NO), or 1 (NC) in the " + ...
              "Bidirectional with the source on HV (GSSAM described by the low IGBT).");
    end
    t_dead = 0;
    if mode.gating == "Complementary" && ismember(plant, ["Simscape", "SPS", "PWL", "Triangle", "GSSAM_DCM"])
        t_dead = p.t_dead;
    end
    t_dead_comp = igbt_timing(p).t_comp;   % every plant models the dead time (GSSAM: as a duty, gssam_ext)

    % Initial values (source side: its constant voltage): the GSSAM waveforms at t = 0 for a
    % switching plant; the DC states for a GSSAM plant (its Sensors filter the averaged outputs)
    X0 = reshape(x0, n_basis, p.n_phases + 1);
    if ismember(plant, ["Simscape", "SPS", "PWL", "Triangle"])
        [IL0, V_load0] = waveforms_at_t0(x0, n_basis, p.n_phases);
    else
        IL0 = X0(1, 1:p.n_phases);
        V_load0 = X0(1, end);
    end
    ctrl = with_initial_reference(ctrl, mean(X0(1, 1:p.n_phases)));   % average phase current (GSSAM sign)
    leg = gssam_leg(p);
    IL0 = leg.i_dir*IL0;                              % as measured: LV -> switch node
    [source_side, load_side] = bus_sides(p);
    V0.(source_side) = start_voltage(p);
    V0.(load_side) = V_load0;

    use_components(p);                % components.sldd -> the component dictionaries of p
    component_deviation("nominal");   % every phase at the nominal values, as in the GSSAM
    simIn = Simulink.SimulationInput("interleaved_3ph_converter");
    simIn = simIn.setVariable("p", p);
    simIn = simIn.setVariable("plant", plant);
    variant = dictionary(["DC", "Resistor"], ["Source", "Load"]);   % the model's variant names
    for s = ["LV", "HV"]
        side.(s) = p.(lower(s) + "_circuit");
        if isKey(variant, side.(s))
            side.(s) = variant(side.(s));
        end
    end
    simIn = simIn.setVariable("lv_side", side.LV);
    simIn = simIn.setVariable("hv_side", side.HV);
    simIn = simIn.setVariable("source_circuit", side.(source_side));   % GSSAM plant: the side
    simIn = simIn.setVariable("load_circuit", side.(load_side));       %   circuits by role
    simIn = simIn.setVariable("V_src0", start_voltage(p));   % source bus capacitor
    simIn = simIn.setVariable("gssam_inputs", "Constant");            % simulate_converter: "Circuits"
    simIn = simIn.setVariable("side_avg_ic", [0; 0]);
    simIn = simIn.setVariable("ac_source", ac_source_values(p));
    % Bus capacitor ESR [LV HV] of the Simscape / SPS power stage: p.ESR, except on a bus fed by a rectifier
    % (Generator, Variac), where it stalls Simscape's solver (user, 2026-12-15: none there; findings *ESR option 5*)
    simIn = simIn.setVariable("ESR_bus", p.ESR*~ismember([p.lv_circuit, p.hv_circuit], ["Generator", "Variac"]));
    simIn = simIn.setVariable("zip_load", zip_load_values(p, V_load0));
    gating = "Complementary";
    if mode.gating == "Single"
        gating = ["High", "Low"];
        gating = gating(1 + leg.u_low);
    end
    simIn = simIn.setVariable("gating", gating);
    simIn = simIn.setVariable("pwm_mode", mode.pwm_mode);
    if ctrl.adc_block ~= 1 + (p.adc_mode == "DMA")*(round(p.f_dma*p.T_ctrl) - 1)
        error("simulate_converter:adc", "ctrl was built for another p.adc_mode: controller_settings(p, ...) with this p.");
    end
    % ctrl is a tunable parameter of the Controller (a new value needs no code rebuild while
    % the field sizes stay the same): no text fields there (control_task does not read them)
    simIn = simIn.setVariable("ctrl", rmfield(ctrl, ["name", "observer_name"]));
    simIn = simIn.setVariable("adc_mode", p.adc_mode);   % Sensors: ADC sampling variant
    simIn = simIn.setVariable("t_dead", t_dead);
    simIn = simIn.setVariable("t_dead_comp", t_dead_comp);
    simIn = simIn.setVariable("T_pwm", p.T);
    simIn = simIn.setVariable("duty_profile", duty_profile_of(p));
    simIn = simIn.setVariable("IL_ref_profile", from_workspace(ctrl.IL_ref_profile.t, ...
                                                               ctrl.IL_ref_profile.v, p.n_phases));
    simIn = simIn.setVariable("IL0", IL0);
    simIn = simIn.setVariable("V_LV0", V0.LV);
    simIn = simIn.setVariable("V_HV0", V0.HV);
end

function z = zip_load_values(p, V_load0)
%ZIP_LOAD_VALUES Parameters of the ZIP load block from p.zip: V0 / P0 NaN take the initial
%   load-side voltage (DC) and the power of the resistor p.R_load there. Without a ZIP load:
%   placeholder values (the block is then inactive).
    z = struct('V0', 1, 'P0', 0, 'z', 1, 'i', 0, 'p', 0, 'V_min', 0.5, 'w_sps', 1);
    [~, ~, ~, load_circuit] = bus_sides(p);
    if load_circuit ~= "ZIP"
        return
    end
    V0 = p.zip.V0;
    if isnan(V0)
        V0 = mean(V_load0);
    end
    P0 = p.zip.P0;
    if isnan(P0)
        P0 = V0^2/p.R_load;
    end
    z = struct('V0', V0, 'P0', P0, 'z', p.zip.fractions(1), 'i', p.zip.fractions(2), ...
               'p', p.zip.fractions(3), 'V_min', p.zip.V_min_frac*V0, 'w_sps', 1/p.sps_zip_tau);
end

function prof = duty_profile_of(p)
%DUTY_PROFILE_OF From Workspace structure of the duty command (held between the points).
    prof = from_workspace(0, p.d0, p.n_phases);       % no profile: p.d0 for the whole run
    if isfield(p, 'duty_profile')
        prof = from_workspace(p.duty_profile.t, p.duty_profile.d, p.n_phases);
    end
end

function prof = from_workspace(t, v, n)
%FROM_WORKSPACE From Workspace structure of a profile: t points, v one row per point (1 or n columns).
    prof.time = t(:);
    prof.signals.values = v.*ones(1, n);
    prof.signals.dimensions = n;
end

function ctrl = with_initial_reference(ctrl, IL_ref0)
%WITH_INITIAL_REFERENCE The reference starts at the initial state's current (bumpless start).
    ctrl.IL_ref0 = IL_ref0;
    ctrl.IL_ref_profile.v(1, :) = IL_ref0;
end

function ref = reference_at(ctrl, t)
%REFERENCE_AT Current reference per phase at the instants t (rows), held between the profile's points.
    i = discretize(t(:), [ctrl.IL_ref_profile.t; Inf]);   % last point at or before t
    ref = ctrl.IL_ref_profile.v(i, :);
end

function [IL, V_load] = waveforms_at_t0(x, n_basis, n_phases)
%WAVEFORMS_AT_T0 Instantaneous IL (1 x n_phases) and load-side bus voltage at t = 0 from the GSSAM state x.
%   Each signal is X_0 + sum_n X_cn cos(0) + X_sn sin(0): the DC coefficient plus every
%   cosine coefficient (states ordered [X_0, X_c1, X_s1, X_c2, ...] per signal).
    X = reshape(x, n_basis, n_phases + 1);
    signals = X(1, :) + sum(X(2:2:end, :), 1);
    IL = signals(1:n_phases);
    V_load = signals(end);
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
    clear firmware_control_task   % C state restarts (ControllerCode "Firmware")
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
        error("simulate_converter:logging", "Logged signal has %d rows, expected %d (one per time step).", size(v, 1), n_t);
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
%   (A, B = gssam_matrices(d_k)). Then y = C(t)*x as in the block "GSSAM outputs" (the bus voltage
%   with the ESR: gssam_bus).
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
        [A, B] = gssam_matrices(d_u(i, :).', gssam_p.order, gssam_p);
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
    if gssam_p.ESR > 0                              % bus voltage v_C + ESR*i_C, as the block (gssam_bus)
        step = repelem((1:n_k).', n_sub);
        I_load = u_k(step, 3) + repmat(tau(:)/h, n_k, 1).*du_k(step, 3);
        for q = 1:numel(t)
            y(q, end) = gssam_bus(t(q), reshape(X(q, :), nb, []), d_k(step(q), :), I_load(q), gssam_p);
        end
    end
    win.t = t;
    win.IL = y(:, 1:p.n_phases);
    win = bus_voltages(win, y(:, end), p, "");
end

function res = casadi_run(p, ctrl, circuits)
%CASADI_RUN The firmware controller on the CasADi averaged plant, one control period per step.
%   ctrl.code 1: control_task passes each period to the firmware's C code (firmware_control_task).
%   Each period k: ADC = sensor filter outputs + noise; control_task(d_cmd, IL_ref, ADC) ->
%   D_bot, D_top; one CVODES step of p.T_ctrl with the model input u held. The duty command
%   d_cmd follows p.duty_profile or p.d0 (duty_profile_of, as the model's block Duty); the
%   reference follows ctrl.IL_ref_profile from ctrl.IL_ref0 (the initial state's mean current),
%   as the model's block IL_ref. The run starts in the averaged steady state of the duty command
%   at t = 0.
    setup_casadi();
    mode = converter_mode(p);
    converter = run_name(p);
    fprintf("  CasADi plant (%s): building the averaged model...\n", converter);
    t_run = tic;
    prof = duty_profile_of(p);
    d_cmd_at = @(t) prof.signals.values(find(prof.time <= t, 1, 'last'), :).';   % held between points
    cp = casadi_plant(mode, p, circuits, d_cmd_at(0));
    res.init_time = toc(t_run);
    n = cp.n;  Ts = p.T_ctrl;
    pwm_mode = mode.pwm_mode;

    % Initial state: steady state of the duty command at t = 0 (the duty of the model input u), as the
    % plant sees it: the compensation (complementary, its sign the power flow's) and the IGBT delays (#75)
    tm0 = igbt_timing(p);
    u0 = d_cmd_at(0);
    if pwm_mode == 2
        u0 = u0 + (1 - 2*(mode.flow == "Buck"))*tm0.t_comp/p.T;
    end
    x = cp.x0(min(max(u0 + tm0.gssam_ext*(u0 > 0), 0), 1));
    ctrl = with_initial_reference(ctrl, mean(x(1:n)));   % control direction = GSSAM sign
    sd = struct('IL', sqrt(p.var_IL/p.adc_samples), 'LV', sqrt(p.var_LV/p.adc_samples), ...
                'HV', sqrt(p.var_HV/p.adc_samples));   % std of the averaged ADC reading
    rng(1);                               % fixed seed, as the model's noise blocks

    N = round(p.t_end/Ts);
    t = (0:N).'*Ts;
    X = zeros(N + 1, numel(x));  X(1, :) = x.';
    VB = zeros(N + 1, 1);  VB(1) = full(cp.v_bus(x(1:cp.i_sens(1) - 1), d_cmd_at(0)));   % load-side bus voltage
    Z = zeros(N, n + 2);                  % ADC samples [IL (measured direction), V_LV, V_HV]
    D = zeros(N, n);                      % duty of the main switch
    REF = zeros(N, size(ctrl.IL_ref_profile.v, 2));
    XE = [];  TL = zeros(N, 2);  TS = zeros(N, 2*n);
    clear control_task firmware_control_task   % reset the controller state (persistent variables, C state)
    % dead time and IGBT delays as the GSSAM plants (#75): the compensation block's duties (off unless
    % p.dead_time_comp), then the switched duty extended by igbt_timing's gssam_ext (CCM)
    tm = igbt_timing(p);
    u_plant = @(D_bot, D_top) min(max(cp.u_of(D_bot, D_top) + tm.gssam_ext*(cp.u_of(D_bot, D_top) > 0), 0), 1);
    fprintf("  CasADi plant (%s): simulating %.3f s (%d control periods)...\n", converter, p.t_end, N);
    t_exec = tic;
    for k = 1:N
        tk = t(k);
        IL_adc = cp.sign_meas*x(cp.i_sens(1:n)) + sd.IL*randn(n, 1);
        V.(cp.load_side) = x(cp.i_sens(n + 1)) + sd.(cp.load_side)*randn;
        V.(cp.source_side) = cp.V_src + sd.(cp.source_side)*randn;
        if cp.src_state
            V.(cp.source_side) = x(cp.i_sens(n + 2)) + sd.(cp.source_side)*randn;
        end
        ref = reference_at(ctrl, tk);
        [D_bot, D_top, xe, ~, tl, ts] = control_task(d_cmd_at(tk), (ref.*ones(1, n)).', V.LV, V.HV, IL_adc, ...
                                                     pwm_mode, ctrl);
        if k == 1
            XE = zeros(N, numel(xe));
        end
        XE(k, :) = xe(:).';  TL(k, :) = tl(:).';  TS(k, :) = ts(:).';   %#ok<AGROW> (XE allocated at k = 1)
        [D_bot, D_top] = dead_time_compensation(D_bot, D_top, IL_adc, pwm_mode, tm.t_comp, p.T, ctrl);
        r = cp.F('x0', x, 'p', u_plant(D_bot, D_top));
        x = full(r.xf);
        X(k + 1, :) = x.';
        VB(k + 1) = full(cp.v_bus(x(1:cp.i_sens(1) - 1), u_plant(D_bot, D_top)));
        Z(k, :) = [IL_adc.', V.LV, V.HV];
        D(k, :) = (pwm_mode ~= 1)*D_bot.' + (pwm_mode == 1)*D_top.';   % switched IGBT: d_top in the buck
        REF(k, :) = ref;
    end
    res.exec_time = toc(t_exec);
    res.sim_time = toc(t_run);
    fprintf("    done in %.1f s (model build %.1f s, execution %.1f s)\n", res.sim_time, res.init_time, res.exec_time);

    res.plant = "CasADi";
    codes = ["MATLAB", "Firmware"];
    res.controller_code = codes(1 + ctrl.code);
    res.ctrl = ctrl;
    res.t = t;
    res.IL = X(:, 1:n);
    res = bus_voltages(res, VB, p, "");
    if cp.src_state
        res.("V_" + cp.source_side) = X(:, n + 2);      % source bus: a state with a generator
    end
    res.adc.t = t(1:N);
    res.adc.IL = Z(:, 1:n);
    res.adc.LV = Z(:, n + 1);
    res.adc.HV = Z(:, n + 2);
    res.duty = D;
    res.IL_ref = REF;
    res.x_est = XE;
    est.t = t(1:N);                           % what the controller used (as controller_results)
    est = controller_estimate(est, XE, n, ctrl);
    est.IL_ref = REF;
    est.duty = D;
    res.est = est;
    res.theta_load = TL;
    res.theta_sys = TS;
end

function plant = casadi_plant(mode, p, circuits, u0)
%CASADI_PLANT Averaged model of the interleaved converter + side circuits + sensor RC filters,
%   as CasADi functions, for casadi_run.
%   plant = CASADI_PLANT(mode, p, circuits, u0), mode = converter_mode(p), p from converter_params /
%   current_test_point (component values from the data dictionaries), circuits: the side circuits
%   of p (p.lv_circuit / p.hv_circuit) are modelled, u0: the initial duty of u (sizes the
%   ZIP load when p.zip.V0 / P0 are NaN, as simulate_converter does for the other plants).
%
%   Model: interleavedConverterModel(n, 0, ...) (order 0 = the averaged model, the same
%   symbolic model as the GSSAM), with the inductor resistance R_L and the diode drop VD, plus the
%   other device drops of the GSSAM, averaged over the period (user, 2026-12-15, #73): the IGBT
%   threshold p.VI and the switch resistances (IGBT p.R_closed, diode p.R_open) weighted by the
%   conducting IGBT's duty a (u, or 1 - u for the Bidirectional with the source on HV):
%   L dz/dt -= a*(VI + R_closed*z) + (1 - a)*R_open*z. No dead time and no IGBT delays (#75).
%   The model of the power flow mode.flow (source on LV: "Boost", on HV: "Buck"); Bidirectional:
%   u = low IGBT (source on HV: switch_mode = 1, NC; on LV: 0, as the single-switch boost).
%   Side circuits, averaged:
%     load    resistor p.R_load, or ZIP (zip_current of the load voltage; the resistor removed)
%     source  constant voltage, or a 3-phase source + diode rectifier (LV; generator or variac,
%             ac_source_values) with the source bus capacitor C dV_src/dt = I_g - (current the
%             converter draws: sum(IL) on LV, sum(d_hv.*IL) on HV). The bridge's DC current I_g:
%             with source inductance (generator), the averaged bridge in continuous conduction:
%             2*L dI_g/dt = E - R_eq*I_g - V_src, E = 3*sqrt(2)/pi*V_LL,rms - 2*Vf, R_eq =
%             3/pi*w*L (commutation overlap) + 2*R + 2*R_on, I_g >= 0 (the diodes block). At light
%             load the bridge conducts in short pulses near the peak, which this model does not
%             describe: its no-load voltage is E (~0.95 of the peak), the switching models'
%             approaches the peak. Variac (its L left out: peak charging, the load far below the
%             short-circuit current): peak charging with the
%             capacitor's ripple (rectifier_peak_ideal: linear discharge from each pulse peak until
%             the next pulse's envelope catches it up), quasi-static: I_g(V_src) is the inverse of
%             its mean-voltage curve V(I) (with the drop (2*R + 2*R_on)*I), piecewise linear through
%             40 points from 0 A (the peak A - 2*Vf) to past the start of continuous conduction
%             (C*A*w/2), extended linearly beyond (continuous conduction: slope 1/(2*R + 2*R_on));
%             0 above the peak. (Until 2026-12-07: the pulse current through 2*R_on
%             at constant V_src, 0.7-1 V high at 20-40 A against side_circuit.)
%   States x = [xp; xs], xp = [IL (n, GSSAM sign: flow LV -> HV: LV -> switch node, HV -> LV: toward the load);
%   V_load; (generator: V_src; I_g)], xs = the sensor RC filters of every xp (cutoff p.f_sensor,
%   as sensor_noise). The input u (n) is the duty of the model's switching function: Boost and
%   Bidirectional D_bot, Buck D_top.
%
%   plant.F      CasADi integrator over one control period p.T_ctrl (CVODES), input u held
%                (ZOH): r = plant.F('x0', x, 'p', u); x_next = full(r.xf) (two statements:
%                CasADi does not support chaining .xf onto the call)
%   plant.f      CasADi Function x_dot = f(x, u)
%   plant.x0     steady state for a duty u0 (per phase): x = plant.x0(u0)
%   plant.n, plant.source_side, plant.load_side, plant.V_src (constant source voltage, the initial
%   one with a generator), plant.src_state (the source voltage is a state, xp(n + 2)),
%   plant.i_sens (indices of the sensor outputs of xp in x), plant.sign_meas (measured current =
%   sign_meas*state: +1 source on LV, -1 source on HV, as sensor_noise's IL0),
%   plant.u_of(D_bot, D_top) (the model input from the controller's duties).

    import casadi.*
    n = p.n_phases;
    model_conv = mode.flow;
    [src, ld, src_circuit, load_circuit] = bus_sides(p);
    % with the load-side capacitor's ESR: the last state is its own voltage, V_bus the bus voltage
    [X_dot, Vb] = interleavedConverterModel(n, 0, model_conv, p.switch_mode, true, true);
    [X_dot, Vb] = deal(subs(X_dot, sym('T'), p.T), subs(Vb, sym('T'), p.T));   % the pulses' overlaps
    X = sym('X', [n + 1, 1]);  d = sym('d', [n, 1]);
    pars = [sym('L'), sym('R_L'), sym('VD'), sym("C_" + ld), sym("V_" + src), sym('R_load'), sym('I_load'), ...
            sym('R_ESR')];
    f_avg = matlabFunction(X_dot, 'Vars', [{X, d}, num2cell(pars)]);
    v_avg = matlabFunction(Vb, 'Vars', [{X, d}, num2cell(pars)]);
    V_src = source_voltage(p);

    ac = ac_source_values(p);
    gen = circuits && ismember(src_circuit, ["Generator", "Variac"]);
    ind = gen && src_circuit == "Generator";    % bridge current I_g a state (source inductance); the variac's
                                                 %   small L (peak charging, far below I_sc/2) is left out
    zip_on = circuits && load_circuit == "ZIP";
    m = n + 1 + gen + ind;                       % plant states
    % the device drops the symbolic model leaves out (IGBT threshold, switch resistances), per phase on
    % the current in the power-flow direction z; a: the conducting IGBT's duty
    if mode.u_low && model_conv == "Buck"
        a_of = @(u_) 1 - u_;                     % Bidirectional, source on HV: u = low IGBT, the high conducts
    else
        a_of = @(u_) u_;
    end
    drops = @(z, u_) -(a_of(u_).*(p.VI + p.R_closed(:).*z) + (1 - a_of(u_)).*p.R_open(:).*z)/p.L;
    xp = SX.sym('xp', m);
    u = SX.sym('u', n);
    IL = xp(1:n);
    V_load = xp(n + 1);

    % Load: resistor, or ZIP (sized at the resistor's steady state of u0 when V0 / P0 are NaN)
    R_load = p.R_load;
    I_load = 0;
    if zip_on
        g0 = Function('g0', {xp(1:n + 1), u}, {f_avg(xp(1:n + 1), u, p.L, p.R_L, p.VD, ...
                      load_capacitance(p), V_src, p.R_load, 0, p.ESR) + [drops(xp(1:n), u); 0]});
        rf0 = rootfinder('rf0', 'newton', struct('x', xp(1:n + 1), 'p', u, 'g', g0(xp(1:n + 1), u)));
        x_res = steady_state(rf0, u0(:), n, V_src, mode, []);
        % the model without the resistor (an infinite R_load gives Inf/Inf in the generated code)
        [X_dot_i, Vb_i] = interleavedConverterModel(n, 0, model_conv, p.switch_mode, false, true);
        [X_dot_i, Vb_i] = deal(subs(X_dot_i, sym('T'), p.T), subs(Vb_i, sym('T'), p.T));
        pars_i = pars(pars ~= sym('R_load'));
        f_i = matlabFunction(X_dot_i, 'Vars', [{X, d}, num2cell(pars_i)]);
        v_i = matlabFunction(Vb_i, 'Vars', [{X, d}, num2cell(pars_i)]);
        f_avg = @(x_, u_, L_, R_L_, VD_, C_, V_, R_, I_, E_) f_i(x_, u_, L_, R_L_, VD_, C_, V_, I_, E_);
        v_avg = @(x_, u_, L_, R_L_, VD_, C_, V_, R_, I_, E_) v_i(x_, u_, L_, R_L_, VD_, C_, V_, I_, E_);
        zp = zip_load_values(p, x_res(n + 1));
        I_load_of = @(V) zip_current(V, zp);
    else
        I_load_of = @(V) I_load;
    end

    % Source: constant, or 3-phase source + rectifier (states V_src and, with inductance, I_g)
    V_s = V_src;
    ode_src = SX.zeros(0, 1);
    if gen
        V_s = xp(n + 2);
        r = p.components.rectifier;
        R_eq = 3/pi*2*pi*ac.f*ac.L + 2*ac.R + 2*r.R_on;
        if ind
            I_g = xp(n + 3);
            rhs = 3*sqrt(2)/pi*ac.V_ll_rms - 2*r.Vf - R_eq*I_g - V_s;
        else
            C_src = p.("C_" + src);
            A = sqrt(2)*ac.V_ll_rms;
            I_cont = C_src*A*2*pi*ac.f/2;             % continuous conduction from here
            I_tab = [linspace(0, I_cont, 39), 1.5*I_cont];
            V_tab = rectifier_peak_ideal(I_tab, ac.V_ll_rms, ac.f, r.Vf, C_src, 2*ac.R + 2*r.R_on);
            slope = -diff(I_tab)./diff(V_tab);        % [A/V] of each segment, V decreasing
            I_g = slope(1)*fmax(V_tab(1) - V_s, 0);
            for k = 2:numel(slope)                    % piecewise linear: ramps at each break
                I_g = I_g + (slope(k) - slope(k - 1))*fmax(V_tab(k) - V_s, 0);
            end
        end
        if src == "LV"
            I_draw = sum(IL);
        else
            d_hv = u;
            if mode.u_low
                d_hv = 1 - u;
            end
            I_draw = sum(d_hv.*IL);
        end
        ode_src = (fmax(I_g, 0) - I_draw)/p.("C_" + src);
        if ind
            ode_src = [ode_src; if_else((I_g > 0) | (rhs > 0), rhs/(2*ac.L), 0)];
        end
    end
    % The capacitor's ESR: xp(n + 1) is v_C, V_bus the bus voltage (interleavedConverterModel). A ZIP
    % load's current depends on V_bus, itself on that current: two fixed-point passes (weight ESR*dI/dV)
    C_l = load_capacitance(p);
    at = @(fn, I) fn(xp(1:n + 1), u, p.L, p.R_L, p.VD, C_l, V_s, R_load, I, p.ESR);
    I_l = I_load_of(V_load);
    if zip_on
        for it = 1:2
            I_l = I_load_of(at(v_avg, I_l));
        end
    end
    V_bus = at(v_avg, I_l);
    ode_p = [at(f_avg, I_l) + [drops(IL, u); 0]; ode_src];

    xs = SX.sym('xs', m);
    x = [xp; xs];
    wf = 2*pi*p.f_sensor;
    meas_p = [xp(1:n); V_bus; xp(n + 2:end)];     % the sensors see the bus voltage
    ode = [ode_p; wf*(meas_p - xs)];

    plant.f = Function('f', {x, u}, {ode}, {'x', 'u'}, {'x_dot'});
    plant.F = integrator('F', 'cvodes', struct('x', x, 'p', u, 'ode', ode), 0, p.T_ctrl);
    gf = Function('g', {xp, u}, {ode_p});
    rf = rootfinder('rf', 'newton', struct('x', xp, 'p', u, 'g', gf(xp, u)));
    extra = [];
    if gen
        extra = V_src;                           % guess: source at its no-load voltage,
        if ind
            extra = [V_src; n];                  %   1 A per phase
        end
    end
    plant.x0 = @(u0) steady_state(rf, u0(:), n, V_src, mode, extra);
    plant.v_bus = Function('v_bus', {xp, u}, {V_bus});   % the load-side bus voltage (ESR)
    plant.n = n;
    plant.source_side = src;  plant.load_side = ld;  plant.V_src = V_src;
    plant.src_state = gen;
    plant.i_sens = m + (1:m).';
    plant.sign_meas = 1 - 2*(model_conv == "Buck");
    if mode.u_low
        plant.u_of = @(D_bot, D_top) D_bot;     % u = low IGBT (Boost, Bidirectional)
    else
        plant.u_of = @(D_bot, D_top) D_top;     % buck: high IGBT
    end
end

function x = steady_state(rf, u0, n, V_src, mode, extra)
    % initial guess: ideal conversion ratio, current 1 A per phase (u0: duty of u); extra: the
    % guess of the source states (generator), empty without. Returns [xp; xp] (sensor filters at
    % the same values) when extra is given or the model has no source states, xp alone for rf0
    if mode.flow == "Boost"
        V0 = V_src/(1 - mean(u0));               % u = low IGBT
    elseif mode.u_low
        V0 = V_src*(1 - mean(u0));               % Bidirectional, source on HV: u = low IGBT
    else
        V0 = V_src*mean(u0);
    end
    xp = full(rf([ones(n, 1); V0; extra(:)], u0));
    x = [xp; xp];
end

function roots = source_op_roots(plant, source_side)
%SOURCE_OP_ROOTS Paths of the AC source's Simscape blocks in the plant: its side circuit and, in the
%   GSSAM plant, the source bus capacitor (in the switching plants it is in the power stage, started
%   at V_src0).
    if startsWith(plant, "GSSAM")
        roots = "Plant/GSSAM/Inputs u/Circuits/" + ["Source side", "C_src"];
    elseif ismember(plant, ["PWL", "Triangle"])
        roots = "Plant/" + plant + "/Source bus/Source/Circuits/" + ["Source side", "C_src"];
    else
        roots = "Plant/Simscape/" + source_side + " side";
    end
end

function op = source_operating_point(simlog, t, plant, source_side)
%SOURCE_OPERATING_POINT The AC source's state at t (op.circuit, op.C_src: Simscape operating points
%   of source_op_roots), for p.src_op. The winding currents (the source block's series L) are stored
%   as a guess (priority None) by simscape.op.create: raised to High, two of them (the third is set
%   by the star point, i_n = 0).
    if ~startsWith(plant, "GSSAM") && ~ismember(plant, ["Simscape", "PWL", "Triangle"])
        error("simulate_converter:sourceOp", "SourceOperatingPoint: Simscape, PWL, Triangle or GSSAM plants only.");
    end
    all_op = simscape.op.create(simlog, t);
    roots = source_op_roots(plant, source_side);
    op.circuit = get(all_op, roots(1));
    op.C_src = [];
    if numel(roots) > 1
        op.C_src = get(all_op, roots(2));
    end
    w = "Circuit/Generator/AC source/programmable_voltage_source/";   % generator and variac
    for ph = ["i_a", "i_b"]
        v = get(op.circuit, w + ph);
        v.Priority = 'High';
        op.circuit = set(op.circuit, w + ph, v);
    end
end

function V = start_voltage(p)
%START_VOLTAGE Source bus voltage of the initial state: p.V_src_start (an AC source's loaded mean
%   voltage, loaded_start) if set, else source_voltage(p).
    V = source_voltage(p);
    if isfield(p, 'V_src_start')
        V = p.V_src_start;
    end
end
