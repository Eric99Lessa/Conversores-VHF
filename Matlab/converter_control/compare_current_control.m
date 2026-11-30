%% Compare the current controllers on the switching model
% Runs simulink/interleaved_3ph_converter.slx (simulate_switching) for every converter
% with each current-control law of control_design, as the controller of the
% firmware would run them (Controller > Control logic at f_ctrl, sensors + ADC), each with
% every observer of observers ("None": the ADC samples directly; "Kalman": the firmware's
% Kalman filter; see controller_settings ObserverMethod; the gains do not include it):
%   PI                       controlLawPICurrentExpr / PICurrent_* (control_design/generated)
%   FeedbackLinearization    controlLawFeedbackLinearizationExpr / FeedbackLinearization_*
% Test: each run starts in the open-loop steady state of p.d0; the controller holds the
% current of that state (bumpless start) and the reference steps to IL_ref per phase at
% p.t_step. Operating point: V_LV = 24 V; the load is sized so that the other side is
% about 48 V at IL_ref (boost: source on LV, load on HV; buck / bidirectional: source
% 48 V on HV, load on LV).
% Gains: design.method = "FrequencyResponse" (default) designs both laws with the method of
% external/cascaded_PI_Bacon/PI_design.m (crossover + phase margin,
% piGainsFrequencyResponse) on their own plant, including the ZOH of the controller
% (half a sample) and the sensor RC filter (p.f_sensor):
%   FeedbackLinearization: the linearized loop, 1/s
%   PI: the small-signal duty -> phase current of the averaged model with the load-side
%       capacitor and the load (currentPlantSmallSignal). Its LC resonance (~150-280 Hz)
%       is above what a 1 kHz controller can cross, so the PI must cross well below it and
%       be almost a pure integral (PI phase pi_phase at the crossover) to keep the loop gain
%       below 1 at the resonance; more proportional action makes it unstable.
%       design.pi_discrete = true (default): designed in discrete time, on the plant + sensor
%       filter discretized with ZOH at p.T_ctrl and the Tustin PI of the controller
%       (piGainsFrequencyResponse(..., Ts=p.T_ctrl)); the closed-loop poles are checked
%       (piClosedLoopPolesDiscrete) and an unstable design stops the script. false: the
%       continuous design (ZOH as half a sample of delay).
% "PolePlacement" uses the generated gain functions (ts, zeta), as before.
% Saves metrics.csv, results.mat (runs resampled to 20 points per PWM period) and the
% figures to converter_control/results/<stamp>/.
% To add a controller: a law in current_control_duty, a mode in controller_settings,
% its name in laws below and its gains in law_gains.

clear; clc; close all;
t_total = tic;

%% Settings
laws = ["PI", "FeedbackLinearization"];
convs = ["Boost", "Buck", "Bidirectional"];
V_LV = 24;          % [V] LV side (boost source; buck / bidirectional load side, nominal)
V_HV = 48;          % [V] HV side (buck / bidirectional source; boost load side, nominal)
IL_ref = 5;         % [A] current reference per phase after the step
t_end = 0.3;        % [s] (step at p.t_step = 20 ms; the PI needs ~200 ms to settle)
f_ctrl = 2e3;       % [Hz] control and ADC rate (p.f_ctrl; must divide f_sw)
observers = ["None", "Kalman"];   % "None": ADC sample; or ObserverMethod of controller_settings

design.method = "FrequencyResponse";   % or "PolePlacement"
design.fc_fblin = 100;      % [Hz] crossover, feedback linearization (FrequencyResponse)
design.PM_fblin = 60;       % [deg] phase margin, feedback linearization
design.pi_discrete = true;  %      PI designed in discrete time (continuous: fc_pi = 5 Hz)
design.fc_pi = 100;         % [Hz] crossover, PI
design.pi_phase = -88;      % [deg] PI phase at its crossover (-90 = pure integral)
design.ts = 0.02;           % [s] settling time (PolePlacement)
design.zeta = 0.7;          %     damping (PolePlacement)
design.IL_ref = IL_ref;     % [A] operating point of the PI plant

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));

%% Generated laws and gains (control_design)
ensure_generated();

%% Simulations
% cases: every law with every observer
[obs_grid, law_grid] = meshgrid(observers, laws);
cases = table(law_grid(:), obs_grid(:), 'VariableNames', ["law", "observer"]);
cases = sortrows(cases, "law", "descend");             % PI first
cases.label = cases.law + " (" + replace(cases.observer, "None", "ADC") + ")";
n_c = numel(convs); n_l = height(cases);
res = cell(n_c, n_l);
P = cell(n_c, 1);
k = 0;
for c = 1:n_c
    p = operating_point(convs(c), V_LV, V_HV, IL_ref, f_ctrl);
    p.t_end = t_end;
    P{c} = p;
    for l = 1:n_l
        k = k + 1;
        law = cases.law(l);  obs = cases.observer(l);
        [Kp_i, Ki_i, note] = law_gains(law, convs(c), p, V_HV, design);
        fprintf("[%d/%d] %s, %s: Kp_i = %.4g, Ki_i = %.4g (%s)\n", k, n_c*n_l, convs(c), cases.label(l), Kp_i, Ki_i, note);
        if obs == "None"
            ctrl = controller_settings(p, Mode=law, Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=IL_ref);
        else
            ctrl = controller_settings(p, Mode=law, Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=IL_ref, ...
                                       Observer=true, ObserverMethod=obs);
        end
        res{c, l} = compact_result(simulate_switching(p, Controller=ctrl), p);
    end
end

%% Metrics
rows = table();
for c = 1:n_c
    for l = 1:n_l
        m = step_metrics(res{c, l}, P{c});
        rows = [rows; [table(convs(c), cases.law(l), cases.observer(l), res{c, l}.ctrl.Kp_i, res{c, l}.ctrl.Ki_i, ...
                             'VariableNames', ["converter", "law", "observer", "Kp_i", "Ki_i"]), m]]; %#ok<AGROW>
    end
end
disp(rows);

%% Save and plot
mkdir(results_dir);
writetable(rows, fullfile(results_dir, "metrics.csv"));
settings = struct('laws', laws, 'observers', observers, 'cases', cases, 'convs', convs, ...
                  'V_LV', V_LV, 'V_HV', V_HV, 'IL_ref', IL_ref, 'f_ctrl', f_ctrl, ...
                  'design', design, 't_end', t_end);
save(fullfile(results_dir, "results.mat"), 'res', 'P', 'rows', 'settings', '-v7.3');
bdclose('all');
figs = plot_comparison(res, P, convs, cases.label, IL_ref);
for f = figs
    save_figure_fullscreen(f, fullfile(results_dir, string(f.UserData) + ".png"));
end
fprintf("Results saved to %s\nTotal time: %.1f min\n", results_dir, toc(t_total)/60);

%% Local functions
function p = operating_point(conv, V_LV, V_HV, IL_ref, f_ctrl)
%OPERATING_POINT Parameters of one converter at the test operating point.
    if conv == "Bidirectional"
        p = gssam_params("Buck", Bidirectional=true);   % buck model, both IGBTs switched
    else
        p = gssam_params(conv);
    end
    assert(abs(p.f_sw/f_ctrl - round(p.f_sw/f_ctrl)) < 1e-9, "f_ctrl must divide f_sw.");
    p.f_ctrl = f_ctrl;
    p.T_ctrl = 1/f_ctrl;
    I_total = p.n_phases*IL_ref;
    if p.converter == "Boost"
        p.V_LV = V_LV;                         % source
        p.R_load = V_HV^2/(V_LV*I_total);      % HV ~ V_HV at IL_ref (lossless)
    else
        p.V_HV = V_HV;                         % source
        p.R_load = V_LV/I_total;               % LV ~ V_LV at IL_ref
    end
end

function [Kp_i, Ki_i, note] = law_gains(law, conv, p, V_HV, design)
%LAW_GAINS Gains of a law, in the controller's convention (complementary PI: low IGBT).
    if design.method == "PolePlacement"
        switch law
            case "PI"        % depends on dIL_dot/dd = (V_HV + VD)/L (both sides: V_HV)
                g = generated_function("PICurrent", "PICurrent_gains", conv);
                gains = g(p.L, p.R_L, p.VD, V_HV, design.ts, design.zeta);
            case "FeedbackLinearization"
                g = generated_function("FeedbackLinearization", "FeedbackLinearization_gains", conv);
                gains = g(design.ts, design.zeta);
        end
        Kp_i = gains(1);  Ki_i = gains(2);
        note = sprintf("pole placement, ts %g s, zeta %g", design.ts, design.zeta);
        return
    end
    % Frequency response (PI_design of cascaded_PI_Bacon): ZOH (half sample) + sensor RC
    ext = @(s) exp(-s*p.T_ctrl/2)./(1 + s/(2*pi*p.f_sensor));
    switch law
        case "PI"
            [A, B, C] = currentPlantSmallSignal(conv, p, design.IL_ref);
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
                    error("compare_current_control:unstable", ...
                          "%s PI (fc %g Hz, PI phase %g deg) is unstable: max |pole| = %.3f.", ...
                          conv, design.fc_pi, design.pi_phase, rho);
                end
                note = sprintf("discrete frequency response, fc %g Hz, PM %.0f deg, max |pole| %.4f", ...
                               design.fc_pi, PM, rho);
            else
                G = @(s) C*((s*eye(size(A)) - A)\B)*ext(s); % main-switch duty -> phase current
                PM = rad2deg(angle(G(1j*wc))) + 180 + design.pi_phase;
                [Kp_i, Ki_i] = piGainsFrequencyResponse(G, wc, PM);
                note = sprintf("frequency response, fc %g Hz, PM %.0f deg", design.fc_pi, PM);
            end
        case "FeedbackLinearization"
            G = @(s) ext(s)./s;                              % imposed IL_dot -> IL
            wc = 2*pi*design.fc_fblin;
            PM = design.PM_fblin;
            [Kp_i, Ki_i] = piGainsFrequencyResponse(G, wc, PM);
            note = sprintf("frequency response, fc %g Hz, PM %.0f deg", design.fc_fblin, PM);
    end
    if law == "PI" && conv == "Bidirectional"
        Kp_i = -Kp_i;  Ki_i = -Ki_i;                    % law written for u = 1 - duty_top
    end
end

function r = compact_result(r, p)
%COMPACT_RESULT Resample a switching run to 20 points per PWM period (memory, file size).
    t = (0:p.T/20:r.t(end)).';
    [tu, iu] = unique(r.t, 'last');
    for f = ["IL", "V_LV", "V_HV", "I_load"]
        x = r.(f);
        r.(f) = interp1(tu, x(iu, :), t);
    end
    r.t = t;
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
    error("compare_current_control:missing", "No %s for %s in %s.", base, conv, generated_dir(group));
end

function d = generated_dir(group)
    d = fullfile(fileparts(fileparts(mfilename('fullpath'))), "control_design", "generated", group);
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

function m = step_metrics(r, p)
%STEP_METRICS Step response of the phase-averaged current (PWM-period average).
    T = p.T;
    t = (T:T/4:p.t_end - T).';
    IL_avg = period_average(r.t, r.IL, T, t + T/2);           % centred average, per phase
    I = mean(IL_avg, 2);
    ref0 = r.ctrl.IL_ref0;  ref1 = r.ctrl.IL_ref1;
    t_upd = ceil(p.t_step/p.T_ctrl)*p.T_ctrl;                 % first update with the new reference
    y = (I - ref0)/(ref1 - ref0);                             % normalised step response
    after = t >= t_upd;
    ta = t(after) - t_upd;  ya = y(after);
    rise_10 = ta(find(ya >= 0.1, 1));  rise_90 = ta(find(ya >= 0.9, 1));
    rise_time = NaN;
    if ~isempty(rise_10) && ~isempty(rise_90), rise_time = rise_90 - rise_10; end
    outside = find(abs(ya - 1) > 0.02, 1, 'last');
    settling_time = NaN;
    if isempty(outside), settling_time = 0; elseif outside < numel(ta), settling_time = ta(outside + 1); end
    overshoot = 100*max(0, max(ya) - 1);
    last = t >= p.t_end - 0.01;
    ss_error = mean(I(last)) - ref1;                          % [A] last 10 ms
    pre = t >= 0.005 & t < t_upd;
    pre_error = max(abs(I(pre) - ref0));                      % bumpless start / holding
    phase_spread = max(mean(IL_avg(last, :), 1)) - min(mean(IL_avg(last, :), 1));
    [~, load_side] = bus_sides(p);
    V_load = mean(interp1(r.t, r.("V_" + load_side), t(last)));
    m = table(ref0, rise_time*1e3, settling_time*1e3, overshoot, ss_error, 100*ss_error/ref1, ...
              pre_error, phase_spread, V_load, ...
        'VariableNames', ["IL_ref0_A", "rise_time_ms", "settling_time_ms", "overshoot_pct", ...
                          "ss_error_A", "ss_error_pct", "pre_step_error_A", "phase_spread_A", "V_load_V"]);
end

function figs = plot_comparison(res, P, convs, laws, IL_ref)
%PLOT_COMPARISON Phase-averaged current and load-side voltage of every run.
    colors = lines(numel(laws));
    figs = gobjects(1, 2);
    names = ["current", "voltage"];
    for s = 1:2
        figs(s) = figure('Name', "Current control - " + names(s), 'UserData', names(s));
        tl = tiledlayout(numel(convs), 1, 'TileSpacing', 'compact');
        title(tl, sprintf("Current reference step to %g A per phase (PWM-period averages)", IL_ref));
        for c = 1:numel(convs)
            p = P{c};
            [~, load_side] = bus_sides(p);
            ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
            t = (p.T:p.T/4:p.t_end - p.T).';
            for l = 1:numel(laws)
                r = res{c, l};
                if s == 1
                    y = mean(period_average(r.t, r.IL, p.T, t + p.T/2), 2);
                else
                    y = period_average(r.t, r.("V_" + load_side), p.T, t + p.T/2);
                end
                plot(ax, 1e3*t, y, 'Color', colors(l, :), 'LineWidth', 1.5, 'DisplayName', laws(l));
            end
            if s == 1
                r = res{c, 1};
                ref = r.ctrl.IL_ref0 + (t >= ceil(p.t_step/p.T_ctrl)*p.T_ctrl)*(r.ctrl.IL_ref1 - r.ctrl.IL_ref0);
                plot(ax, 1e3*t, ref, 'k--', 'LineWidth', 1, 'DisplayName', 'Reference');
                ylabel(ax, "I_L (phase mean) [A]");
            else
                ylabel(ax, "V_{" + load_side + "} [V]");
            end
            title(ax, convs(c));
            legend(ax, 'Location', 'southeast');
        end
        xlabel(ax, 't [ms]');
    end
end
