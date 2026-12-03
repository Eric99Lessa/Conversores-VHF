%% Converter controller on a CasADi averaged plant
% Script in the style of external/cascaded_PI_Bacon/T3_PI_SC.m: the firmware controller
% runs in a loop, one control period per iteration, on a plant integrated with CasADi.
%   Controller: control_task (converter_control/controller), the same code as the
%     Controller > Control logic block of simulink/interleaved_3ph_converter.slx: measurements
%     -> observer (optional) -> plant / load identification (optional) -> current law (open
%     loop, PI or feedback linearization) -> duty clamp. Settings from controller_settings.
%   Gains: current_control_gains (as compare_current_control).
%   Plant: simulate_converter(p, Plant="CasADi"), the averaged model (order 0 of
%     interleavedConverterModel) with the component values of the data dictionaries
%     (converter_params), the load resistor sized for the operating point (current_test_point) and
%     the sensor RC filters (p.f_sensor); one CVODES step per control period with the duty held
%     (ZOH). The loop (ADC -> control_task -> plant step) runs inside simulate_converter.
%   ADC: the filter outputs sampled every p.T_ctrl, plus the ADC noise of sensor_noise
%     (variance p.var_*/p.adc_samples, fixed seed).
% Test as compare_current_control: start in the steady state of duty d0 (bumpless: the
% controller holds that current), the reference steps to IL_ref per phase at p.t_step.
% The averaged plant has no ripple and no dead time (t_dead = 0 for the controller, as the
% GSSAM plants of the Simulink model).

clear; clc; close all;

%% Settings
converter = "Boost";             % "Boost" | "Buck" | "BoostBidirectional" | "BuckBidirectional"
law = "FeedbackLinearization";   % "Open" | "PI" | "FeedbackLinearization"
observer = "None";               % "None" (ADC samples) | "Kalman" | "SavitzkyGolay" | "AlgebraicEstimator" | "LowPass"
plant_id = false;                % plant identification (R_L, VD), firmware observer.c
load_id = false;                 % load identification (G, IDC)
noise = true;                    % ADC noise (p.var_*/p.adc_samples)
V_LV = 24;                       % [V] LV side (boost source; buck / bidirectional load, nominal)
V_HV = 48;                       % [V] HV side (buck / bidirectional source; boost load, nominal)
IL_ref = 5;                      % [A] current reference per phase after the step
f_ctrl = 2e3;                    % [Hz] control and ADC rate
t_end = 0.3;                     % [s]
d0 = 0.4;                        % duty of the main switch before closing the loop (initial state)

design.method = "FrequencyResponse";   % gains (current_control_gains); or "PolePlacement"
design.fc_fblin = 100;      % [Hz] crossover, feedback linearization
design.PM_fblin = 60;       % [deg] phase margin, feedback linearization
design.pi_discrete = true;  %      PI designed in discrete time
design.fc_pi = 100;         % [Hz] crossover, PI
design.pi_phase = -88;      % [deg] PI phase at its crossover
design.ts = 0.02;           % [s] settling time (PolePlacement)
design.zeta = 0.7;          %     damping (PolePlacement)
design.IL_ref = IL_ref;     % [A] operating point of the PI plant

%% Parameters and controller
p = current_test_point(converter, V_LV, V_HV, IL_ref, f_ctrl);   % component values: data dictionaries
p.t_end = t_end;
n = p.n_phases;  Ts = p.T_ctrl;
Kp_i = 0;  Ki_i = 0;  note = "open loop";
if law ~= "Open"
    [Kp_i, Ki_i, note] = current_control_gains(law, converter, p, V_HV, design);
end
fprintf("%s, %s: Kp_i = %.4g, Ki_i = %.4g (%s)\n", converter, law, Kp_i, Ki_i, note);
obs_method = replace(observer, "None", "Kalman");   % not used when the observer is off
ctrl = controller_settings(p, Mode=law, Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=IL_ref, ...
                           Observer=(observer ~= "None"), ObserverMethod=obs_method, ...
                           PlantID=plant_id, LoadID=load_id);

% after the gains and controller_settings, so their design is unchanged
p.d0 = d0;  p.d1 = d0;                % duty command held at d0 (no duty step)
p.var_IL = noise*p.var_IL;  p.var_LV = noise*p.var_LV;  p.var_HV = noise*p.var_HV;   % ADC noise off: 0

%% Closed-loop simulation (one control period per iteration)
res = simulate_converter(p, Plant="CasADi", Controller=ctrl);
ctrl = res.ctrl;                      % with IL_ref0 (the initial state's current)
t = res.t;  N = numel(res.adc.t);
Z = [res.adc.IL, res.adc.LV, res.adc.HV];
D = res.duty;  REF = res.IL_ref;
[~, load_side] = bus_sides(p);
sign_meas = 1 - 2*(p.converter == "Buck");  % measured current = sign_meas*IL (as sensor_noise; orientation)

%% Results
IL = res.IL;  V_load = res.("V_" + load_side);
I_mean = mean(IL, 2);
t_upd = ceil(p.t_step/Ts)*Ts;
after = t >= t_upd;  ta = t(after) - t_upd;
y = (I_mean(after) - ctrl.IL_ref0)/(ctrl.IL_ref1 - ctrl.IL_ref0);
outside = find(abs(y - 1) > 0.02, 1, 'last');
settling_ms = NaN;
if isempty(outside), settling_ms = 0; elseif outside < numel(ta), settling_ms = 1e3*ta(outside + 1); end
overshoot = 100*max(0, max(y) - 1);
ss_error = mean(I_mean(t >= t_end - 0.01)) - ctrl.IL_ref1;
fprintf("Overshoot %.1f %%, settling (2 %%) %.1f ms, steady-state error %.4f A\n", overshoot, settling_ms, ss_error);

f = figure('Name', 'Controller on the CasADi plant', 'Position', [100 100 1100 800]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
title(tl, sprintf("%s, %s (%s), observer %s, f_{ctrl} = %g kHz", converter, law, note, observer, f_ctrl/1e3));
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
stairs(ax, 1e3*t(1:N), sign_meas*mean(Z(:, 1:n), 2), 'Color', [0.7 0.7 0.7], 'DisplayName', 'ADC (phase mean)');
plot(ax, 1e3*t, I_mean, 'LineWidth', 1.5, 'DisplayName', 'I_L (phase mean)');
stairs(ax, 1e3*t(1:N), REF, 'k--', 'DisplayName', 'Reference');
ylabel(ax, 'I_L [A]'); legend(ax, 'Location', 'southeast');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, 1e3*t, V_load, 'LineWidth', 1.5);
ylabel(ax, "V_{" + load_side + "} [V]");
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
stairs(ax, 1e3*t(1:N), D);
ylabel(ax, 'duty (main switch)'); legend(ax, "phase " + ["U" "V" "W"], 'Location', 'southeast');
xlabel(tl, 't [ms]');

results_dir = fullfile(fileparts(mfilename('fullpath')), "results", ...
                       "casadi_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);
save(fullfile(results_dir, "results.mat"), 'res', 'p', 'ctrl', 'converter', ...
     'law', 'observer', 'design', 'note');
exportgraphics(f, fullfile(results_dir, "response.png"), 'Resolution', 110);
fprintf("Results saved to %s\n", results_dir);
