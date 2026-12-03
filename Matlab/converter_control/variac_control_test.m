%% Current-control test with the variac + rectifier source (figures of docs/index.html)
% Boost, exact-step GSSAM plant; source: the 220 V / 60 Hz grid through the 3-phase variac
% (ideal) and the diode rectifier, 12 V at no load (converter_params(..., SourceCircuit="Variac"));
% load resistor 2.5 ohm; control and ADC at 2 kHz; no observer. The run starts in the open-loop
% steady state of p.d0 = 0.58 (about 8 A per phase: the currents stay above zero, where the
% CCM-only GSSAM is valid) and the reference steps to 10 A per phase at p.t_step = 20 ms.
% Both laws, gains of current_control_gains (frequency response, as compare_current_control).
% Writes docs/img/variac_<law>_current.png / _voltage.png and variac_compare_*.png
% (plot_control_results) and saves the runs to results/variac_<stamp>/runs.mat (not tracked).

clear; clc; close all;
here = fileparts(mfilename('fullpath'));

%% Settings
laws = ["PI", "FeedbackLinearization"];
names = ["PI", "Feedback linearization"];
IL_ref = 10;                % [A] reference per phase after the step
f_ctrl = 2e3;               % [Hz] control and ADC rate
design = struct('method', "FrequencyResponse", 'fc_fblin', 100, 'PM_fblin', 60, 'pi_discrete', true, ...
                'fc_pi', 100, 'pi_phase', -88, 'ts', 0.02, 'zeta', 0.7, 'IL_ref', IL_ref);
p = converter_params("Boost", SourceCircuit="Variac");
p.R_load = 2.5;
p.d0 = 0.58;  p.d1 = 0.58;  % open-loop start (the duty command only sets the initial state)
p.f_ctrl = f_ctrl;  p.T_ctrl = 1/f_ctrl;
p.t_end = 0.3;
p.expint_dense_pts = 30;    % ripple rebuilt over the whole run (LogWindows): 30 points per period
V_HV_ref = sqrt(p.n_phases*IL_ref*p.V_LV*p.R_load);   % lossless HV at the reference (PI design point)

%% Runs
runs = cell(1, numel(laws));
for j = 1:numel(laws)
    [Kp, Ki, note] = current_control_gains(laws(j), "Boost", p, V_HV_ref, design);
    ctrl = controller_settings(p, Mode=laws(j), Kp_i=Kp, Ki_i=Ki, IL_ref=IL_ref);
    fprintf("%s (%s): Kp %.4g, Ki %.4g\n", laws(j), note, Kp, Ki);
    runs{j} = simulate_converter(p, Plant="GSSAM_expint", Controller=ctrl, LogWindows=[0 p.t_end]);
end
out_dir = fullfile(here, "results", "variac_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
save(fullfile(out_dir, "runs.mat"), "runs", "p", "laws", "-v7.3");

%% Figures
img = fullfile(here, "docs", "img");
ttl = sprintf("Boost, variac + rectifier (12 V no-load), R_{load} = %g \\Omega, f_{ctrl} = %g kHz (GSSAM)", ...
              p.R_load, f_ctrl/1e3);
t_range = [0.01 0.06];      % [s] around the reference step (20 ms): 18 periods of the 360 Hz ripple
for j = 1:numel(laws)
    plot_control_results(runs(j), names(j), fullfile(img, "variac_" + laws(j)), Title=ttl, TimeRange=t_range);
end
plot_control_results(runs, names, fullfile(img, "variac"), Title=ttl, TimeRange=t_range);
