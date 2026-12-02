%% Converter control: one run of the switching model, saved as the observers' dataset
% Runs simulink/interleaved_3ph_converter.slx (Simscape plant, through simulate_converter) with
% a Controller from controller_settings (default: open loop, duty step p.d0 -> p.d1 at
% p.t_step), plots it and saves data/boost_data.mat, the dataset of the observer tests
% (../observers/):
%   IL_m, LV_m, HV_m   what the controller sees: ADC samples (sensor RC + noise + ZOH) every
%                      Ts = p.T_ctrl, at the times td; IL_m as measured (LV -> switch node)
%   IL, LV, HV, I_load the ideal continuous signals at the times tc (IL and I_load on the
%                      load side, see simulate_converter)
% The comparison of the current-control laws is compare_current_control.m.

clear; close all; clc;
root = currentProject().RootFolder;

%% Settings
converter = "Boost";        % "Boost" or "Buck" (converter_params(..., Bidirectional=true) for complementary)
p = converter_params(converter);
p.t_end = 0.1;              % [s]
ctrl = controller_settings(p);   % open loop; closed loop e.g.:
% ctrl = controller_settings(p, Mode="PI", Kp_i=Kp_i, Ki_i=Ki_i, IL_ref=5, Observer=true)
save_data = true;           % overwrite data/boost_data.mat (the observers' dataset)

%% Simulation
res = simulate_converter(p, Plant="Simscape", Controller=ctrl);
tc = res.t;
IL = res.IL;
LV = res.V_LV;
HV = res.V_HV;
I_load = res.I_load;
td = res.adc.t;
IL_m = res.adc.IL;
LV_m = res.adc.LV;
HV_m = res.adc.HV;
Ts = p.T_ctrl;

%% Plots
figure(1)
subplot(2, 1, 1)
plot(tc, LV, 'LineWidth', 1.5); hold on;
plot(tc, HV, 'LineWidth', 1.5);
stairs(td, LV_m, '--', 'LineWidth', 1);
stairs(td, HV_m, '--', 'LineWidth', 1);
grid on; grid minor;
xlabel('Time (s)'); ylabel('Voltage (V)');
legend('V_{LV}', 'V_{HV}', 'V_{LV} (ADC)', 'V_{HV} (ADC)', 'Location', 'best');
title(sprintf('%s, controller: %s', converter, ctrl.name));
subplot(2, 1, 2)
plot(tc, IL, 'LineWidth', 1.5); hold on;
s = 1 - 2*(converter ~= "Boost");          % ADC IL as measured; IL logged on the load side
stairs(td, s*IL_m, '--', 'LineWidth', 1);
plot(tc, I_load, 'k', 'LineWidth', 1.5);
grid on; grid minor;
xlabel('Time (s)'); ylabel('Current (A)');
legend('IL_U', 'IL_V', 'IL_W', 'IL_U (ADC)', 'IL_V (ADC)', 'IL_W (ADC)', 'I_{load}', 'Location', 'best');

%% Save the observers' dataset
if save_data
    save(fullfile(root, "converter_control", "data", "boost_data"), "IL_m", "HV_m", "LV_m", "IL", "HV", "LV", ...
         "I_load", "td", "Ts", "tc");
end
