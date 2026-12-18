%% PI design sweep: crossover f_c x PI phase phi_c (frequency-response design, current_control_gains)
% 1. Linear: the discrete small-signal loop of the PI design (currentPlantSmallSignal + sensor RC, ZOH at
%    T_ctrl, Tustin PI) at the DC test point of current_control_test, for every f_c x phi_c: phase and
%    gain margins, largest closed-loop |z| and the 2 % settling of a unit reference step (true current).
% 2. PWL plant: the candidates in closed loop (DC source, burst sampling, model Kalman, the test's open-loop
%    start and 16 A step at 20 ms): step_metrics and the error at 70 ms.
% Saves results/pi_sweep_<stamp>/ (linear.csv, candidates.csv, pi_sweep.png) and the figure for the control
% page (docs/img/pi_sweep.png, step 2 #pi). Chosen from it (user 2026-12-09, then on the GSSAM): 180 Hz / -60 deg.
clear log
here = fileparts(mfilename('fullpath'));

%% Settings
V_op = 32.807;  d0 = 0.3056;      % the shared point of current_control_test (2026-12-18 run): LV voltage, duty
IL_ref = 16;  f_ctrl = 1e3;       % [A] design / step current per phase, [Hz]
V_HV_of = @(V) sqrt(3*IL_ref*V*2.5);   % 2.5 ohm load equivalent, as current_control_test
fcs = 40:20:180;  phis = [-88 -80 -70 -60 -50 -40 -30];   % linear sweep [Hz] x [deg]
cand = [100 -88; 140 -88; 140 -70; 160 -80; 160 -70; 180 -60];   % closed-loop candidates (first: the old design)
t_end = 0.1;  N_lin = 100;        % [s] closed-loop run, [periods] linear step

p = current_test_point("Boost", V_op, V_HV_of(V_op), IL_ref, f_ctrl, LV="DC");
p.d0 = d0;

%% 1. Linear sweep
[A, B, C] = currentPlantSmallSignal(p, IL_ref);
n = size(A, 1);  wf = 2*pi*p.f_sensor;  Ts = p.T_ctrl;
[Ad, Bd] = zoh_discretize([A, zeros(n, 1); wf*C, -wf], [B; 0], Ts);
Cd = [zeros(1, n), 1];  Ci = [C, 0];                 % sensor output, true phase current
G = @(z) Cd*((z*eye(n + 1) - Ad)\Bd);
w = linspace(2*pi, pi/Ts*0.999, 4000);               % up to Nyquist
Gw = arrayfun(@(x) G(exp(1j*x*Ts)), w);
lin = table();
for fc = fcs
    for ph = phis
        g = G(exp(1j*2*pi*fc*Ts));
        PM = rad2deg(angle(g)) + 180 + ph;
        [Kp, Ki] = piGainsFrequencyResponse(G, 2*pi*fc, PM, Ts=Ts);
        [~, rho] = piClosedLoopPolesDiscrete(Ad, Bd, Cd, Kp, Ki, Ts);
        L = (Kp + Ki*(Ts/2)*(exp(1j*w*Ts) + 1)./(exp(1j*w*Ts) - 1)).*Gw;
        k = find(diff(sign(unwrap(angle(L)) + pi)) ~= 0, 1);   % phase crossover
        GM = Inf;
        if ~isempty(k), GM = -20*log10(abs(L(k))); end
        Dk = Kp + Ki*Ts/2;                           % unit step through the closed loop (Tustin PI)
        Acl = [Ad - Bd*Dk*Cd, Bd*Ki*Ts; -Cd, 1];  Bcl = [Bd*Dk; 1];
        x = zeros(n + 2, 1);  y = zeros(N_lin, 1);
        for i = 1:N_lin, y(i) = [Ci 0]*x;  x = Acl*x + Bcl; end
        out = find(abs(y - 1) > 0.02, 1, 'last');
        settle = NaN;                                 % NaN: not within N_lin periods (or unstable)
        if isempty(out), settle = 0; elseif out < N_lin, settle = 1e3*out*Ts; end
        if rho >= 1, settle = NaN; end
        lin = [lin; table(fc, ph, PM, GM, rho, Kp, Ki, settle, ...
                          'VariableNames', ["fc_Hz", "pi_phase", "PM", "GM_dB", "max_z", "Kp", "Ki", "settling_ms"])]; %#ok<AGROW>
    end
end
disp(lin);

%% 2. Candidates in closed loop (PWL plant)
sim = table();  trace = cell(height(cand), 1);
for k = 1:height(cand)
    q = p;  q.t_end = t_end;  q.adc_mode = "Burst";
    design = struct('method', "FrequencyResponse", 'pi_discrete', true, 'fc_pi', cand(k, 1), ...
                    'pi_phase', cand(k, 2), 'ts', 0.03, 'zeta', sqrt(2)/2, 'IL_ref', IL_ref);
    [Kp, Ki, note] = current_control_gains("PI", q, V_HV_of(V_op), design);
    fprintf("[%d/%d] %s\n", k, height(cand), note);
    ctrl = controller_settings(q, "Mode", "PI", "Kp_i", Kp, "Ki_i", Ki, "IL_ref", IL_ref, "Observer", true, ...
                               "ObserverMethod", "ModelKalman", "LoadID", false, "OpenLoopStart", true);
    res = simulate_converter(q, "Plant", "PWL", "Controller", ctrl);
    t_sw = ctrl.IL_ref_profile.t(2);                 % reference before the switch: the plant's mean
    I_sw = mean(res.IL(res.t >= t_sw - 5e-3 & res.t < t_sw, :), 'all');   % (as current_control_test)
    res.ctrl.IL_ref_profile.v(1, :) = I_sw;  res.est.IL_ref(res.est.t < t_sw, :) = I_sw;
    m = step_metrics(res, q, q.T);
    t = (q.T:q.T:t_end - q.T).';                     % phase-mean current, centred PWM-period averages
    IL = mean(period_average(res.t, res.IL, q.T, t + q.T/2), 2);
    err70 = IL_ref - mean(IL(t >= 0.069 & t < 0.071));
    trace{k} = struct('t', t, 'IL', IL, 't_ref', res.est.t, 'ref', res.est.IL_ref(:, 1));
    sim = [sim; [table(cand(k, 1), cand(k, 2), Kp, Ki, 'VariableNames', ["fc_Hz", "pi_phase", "Kp", "Ki"]), ...
                 m(:, ["rise_ms", "settling_ms", "overshoot_pct", "ss_error_A"]), ...
                 table(err70, 'VariableNames', "err_70ms_A")]]; %#ok<AGROW>
end
disp(sim);

%% Save and plot
out_dir = fullfile(here, "results", "pi_sweep_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
writetable(lin, fullfile(out_dir, "linear.csv"));
writetable(sim, fullfile(out_dir, "candidates.csv"));

[f, tl] = new_figure(2, 1, Title="PI design sweep", Size=[1100 900]);
fc_plot = fcs(fcs >= 60);                            % 40 Hz: barely differs from 60, unstable at -30 deg
L = cell(0, 5);                                      % colour k: fc_plot(k), in both plots
for k = 1:numel(fc_plot)
    s = lin(lin.fc_Hz == fc_plot(k), :);
    L(k, :) = {s.pi_phase, s.settling_ms, fc_plot(k) + " Hz", k, "o-"};
end
s = lin(lin.fc_Hz == cand(end, 1) & lin.pi_phase == cand(end, 2), :);
L(end + 1, :) = {s.pi_phase, s.settling_ms, "chosen", find(fc_plot == cand(end, 1)), "mark"};
plot_signals(nexttile(tl), L, XLabel="PI phase \phi_c (deg)", YLabel="2 % settling (ms)", XLim=[-90 -28], Legend="eastoutside", ...
             Title="Linear loop: settling of a unit step (a missing point: not within 100 ms)");
L = cell(0, 5);
for k = 1:height(cand)
    style = "-";
    if k > 1 && cand(k - 1, 1) == cand(k, 1), style = "--"; end   % the second phase of an f_c
    L(k, :) = {1e3*trace{k}.t, trace{k}.IL, sprintf("%d Hz / %d deg", cand(k, 1), cand(k, 2)), find(fc_plot == cand(k, 1)), style};
end
L(end + 1, :) = {1e3*trace{1}.t_ref, trace{1}.ref, "reference", "black", "stairs--"};
plot_signals(nexttile(tl), L, XLabel="t (ms)", YLabel="phase-mean current (A)", XLim=[15 1e3*t_end], YLim=[8 17], ...
             Legend="eastoutside", Title="PWL plant, DC source, burst: the candidates (PWM-period averages)");
save_figure(f, fullfile(out_dir, "pi_sweep.png"), Copy=fullfile(here, "docs", "img"));
fprintf("Results saved to %s\n", out_dir);
