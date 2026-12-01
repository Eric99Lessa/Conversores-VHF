function res = simulate_switching(p, options)
%SIMULATE_SWITCHING Simulate the switching model: simulink/interleaved_3ph_converter.slx with
%   plant = "Simscape" (default) or "SPS" (Plant=: the same power stage with Specialized Power
%   Systems blocks, half_bridge_3ph_sps). One model for every mode, chosen by the workspace string converter:
%     "Boost"          source on LV, load on HV, low IGBTs switched
%     "Buck"           source on HV, load on LV, high IGBTs switched
%     "Bidirectional"  as Buck, both IGBTs of each leg switched (d_top = d, complementary
%                      gates with dead time p.t_dead), from gssam_params(..., Bidirectional=true)
%   The power stage is simulink/half_bridge_3ph.slx (IGBT + antiparallel diode legs).
%   res = SIMULATE_SWITCHING(p) starts the converter in the periodic steady
%   state of duty p.d0, applies the duty step and returns
%   res.t, res.IL (n_t x n_phases), res.V_LV, res.V_HV (bus voltages), res.I_load
%   (current in the load resistor, measured), res.sim_time, and res.adc: what the controller
%   sees (ADC samples every p.T_ctrl, adc bus): res.adc.t, .IL (as measured: LV -> switch node),
%   .LV, .HV.
%
%   SIMULATE_SWITCHING(p, Controller=ctrl) runs the model's Controller with the settings
%   ctrl of controller_settings (default: open loop, duty step p.d0 -> p.d1). With a
%   closed-loop ctrl the current reference steps at p.t_step from ctrl.IL_ref0, the
%   average phase current of the initial steady state (set here), to ctrl.IL_ref1;
%   res.ctrl keeps the settings used.
%
%   simIn = SIMULATE_SWITCHING(p, SimulationInputOnly=true) returns the Simulink.SimulationInput,
%   with every variable set, without simulating.
%
%   The initial state is the instantaneous value at t = 0 of each inductor
%   current and of the load-side bus voltage, taken from the steady state of the GSSAM of order
%   p.ic_order (12). Starting every phase at the average current
%   instead leaves a per-phase DC offset that decays only with L/R_L; a low order rounds off
%   the corner of the current triangle at t = 0 (order 3: IL 0.09 A low in bidirectional mode,
%   whose period starts at the peak), which also leaves an offset of the average.

    arguments
        p (1,1) struct
        options.Controller struct = struct([])
        options.SimulationInputOnly (1,1) logical = false
        options.Plant (1,1) string {mustBeMember(options.Plant, ["Simscape", "SPS"])} = "Simscape"
    end

    % Initial conditions: periodic steady state at d0, evaluated at t = 0
    info = build_gssam(p.ic_order, p, Verbose=false);
    use_gssam_order(p.ic_order, p);
    d_u = (1 - p.switch_mode)*p.d0 + p.switch_mode*(1 - p.d0);   % duty of the GSSAM u (NC: 1 - d)
    [A, B] = gssam_ss(d_u*ones(p.n_phases, 1), p.L, load_capacitance(p), [p.R_L, p.R_closed, p.R_open], p.R_load, p.T, p.t_gate_delay);
    x0 = -A\(B*[source_voltage(p); p.VD; 0]);
    ctrl = options.Controller;
    if isempty(ctrl)
        ctrl = controller_settings(p);                 % open loop
    end
    [simIn, ctrl] = converter_simulation_input(p, options.Plant, ctrl, x0, info.n_basis);
    converter = simIn.getVariable("converter");
    if isfield(p, 'sw_rel_tol')                       % runs saved before: the model's own RelTol 1e-4
        simIn = simIn.setModelParameter("RelTol", num2str(p.sw_rel_tol), "AbsTol", num2str(p.sw_abs_tol));
    end
    if options.Plant == "SPS"
        % SPS: its switch logic places an event at the start (the initial currents move to the
        % diodes), ~1e-30 s after t = 0, which the PWM blocks' phase delays (MCPWM) reject. The
        % model is periodic in T_ctrl (a multiple of T) and starts in the periodic steady state,
        % so the SPS run starts at t = p.T_ctrl: same PWM phases, controller samples and duty
        % step; res.t starts at p.T_ctrl.
        simIn = simIn.setModelParameter("StartTime", num2str(p.T_ctrl, 17));
    end
    if options.SimulationInputOnly
        res = simIn;     % set up, not run (e.g. for audit_simulink_model's algebraic-loop check)
        return
    end

    fprintf("  Switching model (%s, %s): simulating %.2f s at f_sw = %.0f kHz...\n", ...
            options.Plant, converter, p.t_end, p.f_sw/1e3);
    tic;
    out = sim(simIn);
    res.sim_time = toc;
    timing = out.SimulationMetadata.TimingInfo;
    res.init_time = timing.InitializationElapsedWallTime;   % compile
    res.exec_time = timing.ExecutionElapsedWallTime;        % solver run
    fprintf("    done in %.1f s (compile %.1f s, execution %.1f s)\n", res.sim_time, res.init_time, res.exec_time);

    res.t = out.IL.Time;
    res.IL = squeeze(out.IL.Data);
    if size(res.IL, 1) ~= numel(res.t)
        res.IL = res.IL.';
    end
    res.V_LV = interp1(out.V_LV.Time, squeeze(out.V_LV.Data), res.t);
    res.V_HV = interp1(out.V_HV.Time, squeeze(out.V_HV.Data), res.t);
    res.I_load = interp1(out.I_load.Time, squeeze(out.I_load.Data), res.t);
    res.adc.t = out.adc.LV.Time;
    res.adc.IL = squeeze(out.adc.IL.Data);
    if size(res.adc.IL, 1) ~= numel(res.adc.t)
        res.adc.IL = res.adc.IL.';
    end
    res.adc.LV = squeeze(out.adc.LV.Data);
    res.adc.HV = squeeze(out.adc.HV.Data);
    res.ctrl = ctrl;
end
