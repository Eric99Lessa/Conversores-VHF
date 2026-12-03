%% Compare the current controllers on the switching model
% Runs simulink/interleaved_3ph_converter.slx (simulate_converter) for every converter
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
% its name in laws below and its gains in current_control_gains.

clear; clc; close all;
t_total = tic;

%% Settings
laws = ["PI", "FeedbackLinearization"];
convs = ["Boost", "Buck"];       % "BoostBidirectional", "BuckBidirectional" too
V_LV = 24;          % [V] LV side (boost source; buck / bidirectional load side, nominal)
V_HV = 48;          % [V] HV side (buck / bidirectional source; boost load side, nominal)
IL_ref = 5;         % [A] current reference per phase after the step
t_end = 0.3;        % [s] (step at p.t_step = 20 ms; the PI needs ~200 ms to settle)
f_ctrl = 2e3;       % [Hz] control and ADC rate (p.f_ctrl; must divide f_sw)
observers = ["None", "Kalman", "LowPass"];   % "None": ADC sample; or ObserverMethod of controller_settings
lowpass_fc = 25;    % [Hz] cutoff of the "LowPass" observer (every signal)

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

%% Simulations
% cases: every law with every observer
[obs_grid, law_grid] = meshgrid(observers, laws);
cases = table(law_grid(:), obs_grid(:), 'VariableNames', ["law", "observer"]);
cases = sortrows(cases, "law", "descend");             % PI first
cases.label = cases.law + " (" + replace(replace(cases.observer, "None", "ADC"), "LowPass", ...
              "LowPass " + lowpass_fc + " Hz") + ")";
n_c = numel(convs); n_l = height(cases);
res = cell(n_c, n_l);
P = cell(n_c, 1);
k = 0;
for c = 1:n_c
    p = current_test_point(convs(c), V_LV, V_HV, IL_ref, f_ctrl);
    p.t_end = t_end;
    P{c} = p;
    for l = 1:n_l
        k = k + 1;
        law = cases.law(l);  obs = cases.observer(l);
        [Kp_i, Ki_i, note] = current_control_gains(law, convs(c), p, V_HV, design);
        fprintf("[%d/%d] %s, %s: Kp_i = %.4g, Ki_i = %.4g (%s)\n", k, n_c*n_l, convs(c), cases.label(l), Kp_i, Ki_i, note);
        if obs == "None"
            ctrl = controller_settings(p, Mode=law, Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=IL_ref);
        else
            ctrl = controller_settings(p, Mode=law, Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=IL_ref, ...
                                       Observer=true, ObserverMethod=obs, LowPassCutoff=lowpass_fc);
        end
        res{c, l} = compact_result(simulate_converter(p, Plant="Simscape", Controller=ctrl), p);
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
                  'V_LV', V_LV, 'V_HV', V_HV, 'IL_ref', IL_ref, 'f_ctrl', f_ctrl, 'lowpass_fc', lowpass_fc, ...
                  'design', design, 't_end', t_end);
save(fullfile(results_dir, "results.mat"), 'res', 'P', 'rows', 'settings', '-v7.3');
bdclose('all');
figs = plot_comparison(res, P, convs, cases.label, IL_ref);
for f = figs
    save_figure_fullscreen(f, fullfile(results_dir, string(f.UserData) + ".png"));
end
fprintf("Results saved to %s\nTotal time: %.1f min\n", results_dir, toc(t_total)/60);

%% Local functions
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
