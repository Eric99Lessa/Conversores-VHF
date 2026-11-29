function res = simulate_switching(p, options)
%SIMULATE_SWITCHING Simulate the Simscape switching reference of p.converter:
%   simulink/interleaved_boost_switching.slx or interleaved_buck_switching.slx.
%   res = SIMULATE_SWITCHING(p) starts the converter in the periodic steady
%   state of duty p.d0, applies the duty step and returns
%   res.t, res.IL (n_t x n_phases), res.Vout, res.I_load (current in the load
%   resistor, measured), res.sim_time.
%
%   The initial state is the instantaneous value at t = 0 of each inductor
%   current and of Vout, taken from the steady state of the GSSAM of order
%   'ICOrder' (default 3). Starting every phase at the average current
%   instead leaves a per-phase DC offset that decays only with L/R_L.

    arguments
        p (1,1) struct
        options.ICOrder (1,1) double {mustBeInteger, mustBeNonnegative} = 3
    end

    if ~ismember(p.converter, ["Boost", "Buck"]) || p.n_phases ~= 3 || p.switch_mode ~= 0
        error("simulate_switching:unsupported", ...
              "The switching models are 3-phase boost or buck with NO switches only.");
    end
    model = "interleaved_" + lower(p.converter) + "_switching";
    if isfield(p, 'bidirectional') && p.bidirectional
        model = "interleaved_" + lower(p.converter) + "_sync_switching";   % synchronous (build_buck_switching_model)
        if ~isfile(which(model + ".slx"))
            error("simulate_switching:noSync", "%s.slx does not exist.", model);
        end
    end

    % Initial conditions: periodic steady state at d0, evaluated at t = 0
    info = build_gssam(options.ICOrder, p, Verbose=false);
    use_gssam_order(options.ICOrder, p);
    [A, B] = gssam_ss(p.d0*ones(p.n_phases, 1), p.L, p.C, gssam_resistance(p), p.R_load, p.T);
    x0 = -A\(B*[p.Vin; p.VD; 0]);
    ss = struct('t', [0; 1], 'X', [x0.'; x0.'], 'n_basis', info.n_basis);
    [IL0, Vout0] = gssam_waveforms(ss, p, 0);

    use_components(p);       % components.sldd -> the component dictionaries of p
    component_deviation("nominal");   % every phase at the nominal values, as in the GSSAM
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable("p", p);
    if isfield(p, 'sw_rel_tol')                       % runs saved before: the model's own RelTol 1e-4
        simIn = simIn.setModelParameter("RelTol", num2str(p.sw_rel_tol), "AbsTol", num2str(p.sw_abs_tol));
    end
    simIn = simIn.setVariable("IL0", IL0);
    simIn = simIn.setVariable("Vout0", Vout0);

    fprintf("  Switching model (Simscape, %s): simulating %.2f s at f_sw = %.0f kHz...\n", ...
            p.converter, p.t_end, p.f_sw/1e3);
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
    res.Vout = interp1(out.Vout.Time, squeeze(out.Vout.Data), res.t);
    res.I_load = interp1(out.I_load.Time, squeeze(out.I_load.Data), res.t);
end
