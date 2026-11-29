function res = simulate_switching(p, options)
%SIMULATE_SWITCHING Simulate the Simscape switching reference simulink/interleaved_switching.slx.
%   One model for every mode, chosen by the workspace string converter:
%     "Boost"          source on LV, load on HV, low IGBTs switched
%     "Buck"           source on HV, load on LV, high IGBTs switched
%     "Bidirectional"  as Buck, both IGBTs of each leg switched (d_top = d, complementary
%                      gates with dead time p.t_dead), from gssam_params(..., Bidirectional=true)
%   The power stage is simulink/half_bridge_3ph.slx (IGBT + antiparallel diode legs).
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

    bidirectional = isfield(p, 'bidirectional') && p.bidirectional;
    if ~ismember(p.converter, ["Boost", "Buck"]) || p.n_phases ~= 3 || p.switch_mode ~= double(bidirectional)
        error("simulate_switching:unsupported", ...
              "The switching model is 3-phase boost or buck, with switch_mode 0 (NO), or 1 (NC) " + ...
              "in bidirectional mode (GSSAM described by the low IGBT).");
    end
    model = "interleaved_switching";
    converter = p.converter;
    t_dead = 1e-6;                                    % not used outside complementary mode
    if bidirectional
        converter = "Bidirectional";
        t_dead = p.t_dead;
    end

    % Initial conditions: periodic steady state at d0, evaluated at t = 0
    info = build_gssam(options.ICOrder, p, Verbose=false);
    use_gssam_order(options.ICOrder, p);
    d_u = (1 - p.switch_mode)*p.d0 + p.switch_mode*(1 - p.d0);   % duty of the GSSAM u (NC: 1 - d)
    [A, B] = gssam_ss(d_u*ones(p.n_phases, 1), p.L, p.C, [p.R_L, p.R_closed, p.R_open], p.R_load, p.T);
    x0 = -A\(B*[p.Vin; p.VD; 0]);
    [IL0, Vout0] = waveforms_at_t0(x0, info.n_basis, p.n_phases);

    use_components(p);       % components.sldd -> the component dictionaries of p
    component_deviation("nominal");   % every phase at the nominal values, as in the GSSAM
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable("p", p);
    simIn = simIn.setVariable("converter", converter);
    simIn = simIn.setVariable("t_dead", t_dead);
    simIn = simIn.setVariable("T_pwm", p.T);          % PWM_Shifter period
    if isfield(p, 'sw_rel_tol')                       % runs saved before: the model's own RelTol 1e-4
        simIn = simIn.setModelParameter("RelTol", num2str(p.sw_rel_tol), "AbsTol", num2str(p.sw_abs_tol));
    end
    simIn = simIn.setVariable("IL0", IL0);
    simIn = simIn.setVariable("Vout0", Vout0);

    fprintf("  Switching model (Simscape, %s): simulating %.2f s at f_sw = %.0f kHz...\n", ...
            converter, p.t_end, p.f_sw/1e3);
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

function [IL, Vout] = waveforms_at_t0(x, n_basis, n_phases)
%WAVEFORMS_AT_T0 Instantaneous IL (1 x n_phases) and Vout at t = 0 from the GSSAM state x.
%   Each signal is X_0 + sum_n X_cn cos(0) + X_sn sin(0): the DC coefficient plus every
%   cosine coefficient (states ordered [X_0, X_c1, X_s1, X_c2, ...] per signal).
    X = reshape(x, n_basis, n_phases + 1);
    signals = X(1, :) + sum(X(2:2:end, :), 1);
    IL = signals(1:n_phases);
    Vout = signals(end);
end
