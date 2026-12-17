function [Kp_i, Ki_i, note] = current_control_gains(law, p, V_HV, design)
%CURRENT_CONTROL_GAINS Gains Kp_i, Ki_i of a current-control law, in the controller's
%   convention (Bidirectional PI: low IGBT, measured current direction). law "PI" |
%   "FeedbackLinearization" | "FeedbackLinearizationDiscrete" | "ModelFree" | "ModelFreeDiscrete" (the FL's gains), p from converter_params / current_test_point (the converter
%   p.converter and, for the frequency response, the side circuits), V_HV the HV voltage,
%   design the struct of current_control_test (method of the PI "FrequencyResponse" |
%   "PolePlacement", fc_pi, pi_phase, pi_discrete, ts, zeta, IL_ref). note: text describing
%   the design. Used by current_control_test.
%   Feedback linearization (discrete too; and the model-free law, its closed loop) always by pole placement:
%   the linearized loop is s^2 + Kp_i s + Ki_i, placed by zeta and the settling time ts
%   (Kp_i = 8/ts, Ki_i = 16/(zeta ts)^2); the frequency response is for the PI only.
    if design.method == "PolePlacement" || law ~= "PI"
        ensure_generated();
        switch law
            case "PI"        % depends on dIL_dot/dd = (V_HV + VD)/L (both sides: V_HV)
                g = generated_function("PICurrent", "PICurrent_gains", p.converter);
                gains = g(p.L, p.R_L, p.VD, V_HV, design.ts, design.zeta);
            case {"FeedbackLinearization", "FeedbackLinearizationDiscrete", "ModelFree", "ModelFreeDiscrete"}   % the FL's closed loop
                g = generated_function("FeedbackLinearization", "FeedbackLinearization_gains", p.converter);
                gains = g(design.ts, design.zeta);
        end
        Kp_i = gains(1);  Ki_i = gains(2);
        note = sprintf("pole placement, ts %g s, zeta %g", design.ts, design.zeta);
        return
    end
    % PI by frequency response (PI_design of cascaded_PI_Bacon): ZOH (half sample) + sensor RC
    ext = @(s) exp(-s*p.T_ctrl/2)./(1 + s/(2*pi*p.f_sensor));
    switch law
        case "PI"
            [A, B, C] = currentPlantSmallSignal(p, design.IL_ref);
            wc = 2*pi*design.fc_pi;
            if design.pi_discrete
                % plant + sensor RC (on IL_1), ZOH-discretized at the control period
                n = size(A, 1);  wf = 2*pi*p.f_sensor;  Ts = p.T_ctrl;
                [Ad, Bd] = zoh_discretize([A, zeros(n, 1); wf*C, -wf], [B; 0], Ts);
                Cd = [zeros(1, n), 1];
                G = @(z) Cd*((z*eye(n + 1) - Ad)\Bd);
                PM = rad2deg(angle(G(exp(1j*wc*Ts)))) + 180 + design.pi_phase;
                [Kp_i, Ki_i] = piGainsFrequencyResponse(G, wc, PM, Ts=Ts);
                [~, rho] = piClosedLoopPolesDiscrete(Ad, Bd, Cd, Kp_i, Ki_i, Ts);
                if rho >= 1
                    error("current_control_gains:unstable", ...
                          "%s PI (fc %g Hz, PI phase %g deg) is unstable: max |pole| = %.3f.", ...
                          run_name(p), design.fc_pi, design.pi_phase, rho);
                end
                note = sprintf("discrete frequency response, fc %g Hz, PM %.0f deg, max |pole| %.4f", ...
                               design.fc_pi, PM, rho);
            else
                G = @(s) C*((s*eye(size(A)) - A)\B)*ext(s); % main-switch duty -> phase current
                PM = rad2deg(angle(G(1j*wc))) + 180 + design.pi_phase;
                [Kp_i, Ki_i] = piGainsFrequencyResponse(G, wc, PM);
                note = sprintf("frequency response, fc %g Hz, PM %.0f deg", design.fc_pi, PM);
            end
    end
end

function f = generated_function(group, base, conv)
%GENERATED_FUNCTION Handle to the generated function of conv: <base>.m (same for every
%   converter) or <base>_<conv1>_<conv2>....m (saveDistinctExpressions).
    files = dir(fullfile(generated_dir(group), base + "*.m"));
    for k = 1:numel(files)
        name = erase(string(files(k).name), ".m");
        cases = split(extractAfter(name, strlength(base)), "_");
        if name == base || any(cases == conv)
            f = str2func(name);
            return
        end
    end
    error("current_control_gains:missing", "No %s for %s in %s.", base, conv, generated_dir(group));
end

function d = generated_dir(group)
    d = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), "control_design", "generated", group);
end

function ensure_generated()
%ENSURE_GENERATED Put the generated laws on the path; run their scripts if missing.
    scripts = dictionary(["PICurrent", "FeedbackLinearization"], ...
                         ["script_PICurrentControl", "script_FeedbackLinearization"]);
    for group = keys(scripts).'
        if isempty(dir(fullfile(generated_dir(group), "*.m")))
            fprintf("Generating the %s laws (%s)...\n", group, scripts(group));
            run_script(scripts(group));
        end
        addpath(generated_dir(group));
    end
end

function run_script(name)
    run(which(name));      % in this function's workspace (the scripts start with clear)
end
