function [simIn, ctrl] = converter_simulation_input(p, plant, ctrl, x0, n_basis)
%CONVERTER_SIMULATION_INPUT Simulink.SimulationInput of simulink/interleaved_3ph_converter.slx.
%   [simIn, ctrl] = CONVERTER_SIMULATION_INPUT(p, plant, ctrl, x0, n_basis) sets the variables
%   every plant needs:
%     plant      "Simscape" | "SPS" | "GSSAM" | "GSSAM_expint" (the Plant variant)
%     converter  "Boost" | "Buck" | "Bidirectional" (from p)
%     ctrl       Controller settings (controller_settings); ctrl.IL_ref0 is set here to the
%                average phase current of the initial state (bumpless closed-loop start)
%     t_dead     dead time of the complementary gates (p.t_dead) for a switching plant
%                (Simscape or SPS) in bidirectional mode; 0 for a GSSAM plant (no dead time in the model, so the
%                Controller's dead-time compensation is off)
%     T_pwm      PWM period (PWM_Shifter, dead-time compensation)
%     duty_profile
%                duty command of the main switch (block Duty, From Workspace, held between
%                points): p.duty_profile = struct('t', t, 'd', d) (t column [s], d one row per
%                time, 1 or n_phases columns) if p has it, else the duty step p.d0 -> p.d1 at
%                p.t_step
%     IL0, V_LV0, V_HV0
%                initial values (inductor currents, bus voltages; sensor filters) from the
%                GSSAM state x0 (n_basis = 2*order + 1): its waveforms at t = 0 for a
%                switching plant; its DC states for a GSSAM plant, whose Sensors filter the
%                averaged outputs (there they only set the sensor filters)
%   and links the component dictionaries of p at their nominal values.
%   simulate_switching and simulate_gssam add the plant-specific variables and settings.

    arguments
        p (1,1) struct
        plant (1,1) string {mustBeMember(plant, ["Simscape", "SPS", "GSSAM", "GSSAM_expint"])}
        ctrl (1,1) struct
        x0 (:,1) double
        n_basis (1,1) double {mustBeInteger, mustBePositive}
    end

    bidirectional = isfield(p, 'bidirectional') && p.bidirectional;
    if ~ismember(p.converter, ["Boost", "Buck"]) || p.n_phases ~= 3 || p.switch_mode ~= double(bidirectional)
        error("converter_simulation_input:unsupported", ...
              "interleaved_3ph_converter is 3-phase boost or buck, with switch_mode 0 (NO), or 1 (NC) " + ...
              "in bidirectional mode (GSSAM described by the low IGBT).");
    end
    converter = p.converter;
    t_dead = 0;
    if bidirectional
        converter = "Bidirectional";
        if ismember(plant, ["Simscape", "SPS"])
            t_dead = p.t_dead;
        end
    end

    % Initial values (source side: its constant voltage): the GSSAM waveforms at t = 0 for a
    % switching plant; the DC states for a GSSAM plant (its Sensors filter the averaged outputs)
    X0 = reshape(x0, n_basis, p.n_phases + 1);
    if ismember(plant, ["Simscape", "SPS"])
        [IL0, V_load0] = waveforms_at_t0(x0, n_basis, p.n_phases);
    else
        IL0 = X0(1, 1:p.n_phases);
        V_load0 = X0(1, end);
    end
    ctrl.IL_ref0 = mean(X0(1, 1:p.n_phases));         % average phase current (GSSAM sign)
    [source_side, load_side] = bus_sides(p);
    V0.(source_side) = source_voltage(p);
    V0.(load_side) = V_load0;

    use_components(p);                % components.sldd -> the component dictionaries of p
    component_deviation("nominal");   % every phase at the nominal values, as in the GSSAM
    simIn = Simulink.SimulationInput("interleaved_3ph_converter");
    simIn = simIn.setVariable("p", p);
    simIn = simIn.setVariable("plant", plant);
    simIn = simIn.setVariable("converter", converter);
    simIn = simIn.setVariable("ctrl", ctrl);
    simIn = simIn.setVariable("t_dead", t_dead);
    simIn = simIn.setVariable("T_pwm", p.T);
    simIn = simIn.setVariable("duty_profile", duty_profile_of(p));
    simIn = simIn.setVariable("IL0", IL0);
    simIn = simIn.setVariable("V_LV0", V0.LV);
    simIn = simIn.setVariable("V_HV0", V0.HV);
end

function prof = duty_profile_of(p)
%DUTY_PROFILE_OF From Workspace structure of the duty command (held between the points).
    if isfield(p, 'duty_profile')
        t = p.duty_profile.t(:);
        d = p.duty_profile.d;
        if size(d, 2) == 1
            d = repmat(d, 1, p.n_phases);
        end
    else
        t = [0; p.t_step];
        d = [p.d0; p.d1]*ones(1, p.n_phases);
    end
    prof.time = t;
    prof.signals.values = d;
    prof.signals.dimensions = p.n_phases;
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
