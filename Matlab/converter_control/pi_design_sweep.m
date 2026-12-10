%% PI design sweep: crossover f_c x PI phase phi_c (frequency-response design, current_control_gains)
% 1. Linear: the discrete small-signal loop of the PI design (currentPlantSmallSignal + sensor RC, ZOH at
%    T_ctrl, Tustin PI) at the DC test point of current_control_test, for every f_c x phi_c: phase and
%    gain margins, largest closed-loop |z| and the 2 % settling of a unit reference step (true current).
% 2. GSSAM: the candidates in closed loop (DC source, burst sampling, model Kalman, the test's open-loop
%    start and 16 A step at 20 ms): step_metrics and the error at 70 ms.
% Saves results/pi_sweep_<stamp>/ (linear.csv, gssam.csv, pi_sweep.png) and the figure for the control
% page (docs/img/pi_sweep.png, step 2 #pi). Chosen from it (user 2026-12-09): 180 Hz / -60 deg.
clear log
here = fileparts(mfilename('fullpath'));

%% Settings
V_op = 32.508;  d0 = 0.3087;      % the shared point of current_control_test (2026-12-09 run): LV voltage, duty
IL_ref = 16;  f_ctrl = 1e3;       % [A] design / step current per phase, [Hz]
V_HV_of = @(V) sqrt(3*IL_ref*V*2.5);   % 2.5 ohm load equivalent, as current_control_test
fcs = 40:20:180;  phis = [-88 -80 -70 -60 -50 -40 -30];   % linear sweep [Hz] x [deg]
cand = [100 -88; 140 -88; 140 -70; 160 -80; 160 -70; 180 -60];   % GSSAM candidates (first: the old design)
t_end = 0.1;  N_lin = 100;        % [s] GSSAM run, [periods] linear step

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

%% 2. GSSAM candidates
sim = table();  trace = cell(height(cand), 1);
for k = 1:height(cand)
    q = p;  q.t_end = t_end;  q.adc_mode = "Burst";
    design = struct('method', "FrequencyResponse", 'pi_discrete', true, 'fc_pi', cand(k, 1), ...
                    'pi_phase', cand(k, 2), 'ts', 0.03, 'zeta', sqrt(2)/2, 'IL_ref', IL_ref);
    [Kp, Ki, note] = current_control_gains("PI", q, V_HV_of(V_op), design);
    fprintf("[%d/%d] %s\n", k, height(cand), note);
    ctrl = controller_settings(q, "Mode", "PI", "Kp_i", Kp, "Ki_i", Ki, "IL_ref", IL_ref, "Observer", true, ...
                               "ObserverMethod", "ModelKalman", "LoadID", false, "OpenLoopStart", true);
    res = simulate_converter(q, "Plant", "GSSAM_expint", "Controller", ctrl);
    t_sw = ctrl.IL_ref_profile.t(2);                 % reference before the switch: the plant's mean
    I_sw = mean(res.IL(res.t >= t_sw - 5e-3 & res.t < t_sw, :), 'all');   % (as current_control_test)
    res.ctrl.IL_ref_profile.v(1, :) = I_sw;  res.est.IL_ref(res.est.t < t_sw, :) = I_sw;
    m = step_metrics(res, q, q.T);
    IL = mean(res.IL_avg, 2);
    err70 = IL_ref - mean(IL(res.t_dc >= 0.069 & res.t_dc < 0.071));
    trace{k} = struct('t', res.t_dc, 'IL', IL, 't_ref', res.est.t, 'ref', res.est.IL_ref(:, 1));
    sim = [sim; [table(cand(k, 1), cand(k, 2), Kp, Ki, 'VariableNames', ["fc_Hz", "pi_phase", "Kp", "Ki"]), ...
                 m(:, ["rise_ms", "settling_ms", "overshoot_pct", "ss_error_A"]), ...
                 table(err70, 'VariableNames', "err_70ms_A")]]; %#ok<AGROW>
end
disp(sim);

%% Save and plot
out_dir = fullfile(here, "results", "pi_sweep_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
writetable(lin, fullfile(out_dir, "linear.csv"));
writetable(sim, fullfile(out_dir, "gssam.csv"));

fig = figure('Position', [50 50 900 950], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
fc_plot = fcs(fcs >= 60);                            % 40 Hz: barely differs from 60, unstable at -30 deg
colors = colororder(fig);                            % one color per f_c in both panels
color_of = @(fc) colors(mod(find(fc_plot == fc) - 1, height(colors)) + 1, :);
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for fc = fc_plot
    s = lin(lin.fc_Hz == fc, :);
    h = plot(ax, s.pi_phase, s.settling_ms, '-o', 'LineWidth', 1.3, 'Color', color_of(fc), 'DisplayName', fc + " Hz");
    pick = ismember([s.fc_Hz, s.pi_phase], cand(end, :), 'rows');
    if any(pick)
        plot(ax, s.pi_phase(pick), s.settling_ms(pick), 'o', 'MarkerSize', 11, 'LineWidth', 2, ...
             'Color', h.Color, 'HandleVisibility', 'off');
    end
end
xlabel(ax, "PI phase \phi_c [deg]");  ylabel(ax, "2 % settling [ms] (gap: not within 100 ms)");
title(ax, "Linear loop: settling of a unit step (circle: 180 Hz / -60 deg)");
legend(ax, 'Location', 'southeast', 'NumColumns', 2);  xlim(ax, [-90 -28]);
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = 1:height(cand)
    styles = ["-", "--"];
    dashed = k > 1 && cand(k - 1, 1) == cand(k, 1);  % the second phase of an f_c: dashed
    plot(ax, 1e3*trace{k}.t, trace{k}.IL, 'LineWidth', 1.3 + (k == height(cand)), ...
         'Color', color_of(cand(k, 1)), 'LineStyle', styles(1 + dashed), ...
         'DisplayName', sprintf("%d Hz / %d deg", cand(k, 1), cand(k, 2)));
end
stairs(ax, 1e3*trace{1}.t_ref, trace{1}.ref, 'k--', 'LineWidth', 1, 'DisplayName', "reference");
xlim(ax, [15 1e3*t_end]);  ylim(ax, [8 17]);
xlabel(ax, "t [ms]");  ylabel(ax, "phase-mean current, PWM-period average [A]");
title(ax, "GSSAM, DC source, burst: the candidates (color: f_c as above)");
legend(ax, 'Location', 'southeast');
exportgraphics(fig, fullfile(out_dir, "pi_sweep.png"), 'Resolution', 110);
copyfile(fullfile(out_dir, "pi_sweep.png"), fullfile(here, "docs", "img", "pi_sweep.png"));
close(fig);
fprintf("Results saved to %s\n", out_dir);
