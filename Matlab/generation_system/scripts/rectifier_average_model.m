%% Average model of a 3-phase AC source + diode rectifier + capacitor, against the switching circuit
% The converter's source circuits ("Generator", "Variac": the shared simulink/side_circuit.slx,
% Simscape, generator.sldd / variac.sldd / rectifier.sldd) on the bus capacitor C_LV, loaded by an
% ideal current source following a staircase of load currents (no converter):
% generation_system/models/rectifier_test.slx. The generator at several speeds (rpms: engine idle, the
% filter study's 43.9 V no-load point, nominal, engine maximum), the variac at the filter study's no-load
% voltage (its position follows, converter_params). Figures: one per case (bus voltage, power, currents),
% rectifier_generator_<rpm>rpm.png, rectifier_variac.png, and rectifier_generator_summary.png (V(I), P(I)
% at every speed).
%
% Average model (symbols: E line-line RMS EMF, w = 2 pi f, L_s / R_s per phase, Vf / R_on per diode):
%   continuous conduction ("cc", commutation overlap, needs L_s > 0):
%     V = V0 - R_eq I,  V0 = 3 sqrt(2)/pi E - 2 Vf,  R_eq = 3 w L_s/pi + 2 R_s + 2 R_on
%     dynamics  L_eq di/dt = V0 - R_eq i - v,  C dv/dt = i - I_o,  i >= 0,  L_eq = 2 L_s
%   peak charging, resistive ("peak", the CasADi plant without L_s until 2026-12-07): pulses of half angle
%     a = acos((v + 2 Vf)/(sqrt(2) E)) (at most pi/6), mean bridge current
%     I_g(v) = 3/(pi R_eq) (2 sqrt(2) E sin a - 2 (v + 2 Vf) a),  C dv/dt = I_g(v) - I_o
%   peak charging, capacitor-dominated ("peak - dV/2"): V = sqrt(2) E - 2 Vf - dV_pp/2
%   peak charging, ideal source ("peak ideal", no L_s; common/rectifier_peak_ideal, the CasADi
%     plant without L_s): from each 6-pulse peak the capacitor follows the falling envelope
%     sqrt(2) E cos(w tau) - 2 Vf while it falls slower than I_o/C, then discharges linearly until
%     the next pulse's envelope catches it up; above I_o = C sqrt(2) E w/2 it follows the envelope
%     (continuous conduction, V = 3 sqrt(2)/pi E - 2 Vf). "V_peak_ideal_R": minus (2 R_s + 2 R_on) I_o
%   ripple at 6 f, peak to peak:
%     capacitor-dominated   dV_pp = I_o/(6 f C)  (discharge over the whole T6: the upper bound)
%     inductance-dominated  dV_pp = 2*0.057 V0/|1 - (6 w)^2 L_eq C|  (6th harmonic of the
%                           6-pulse voltage, 2/35 V0, through the L_eq-C filter; no overlap)
% Measured per load level (simulation, last whole 6 f periods of each level): mean V_dc, peak to
% peak, the 6 f harmonic (2 x amplitude, comparable with the pp formulas) and the minimum bridge
% current (> 0: continuous conduction; the critical current of the cc model, where the 6 f
% current ripple I_crit = 0.057 V0/(6 w L_eq |1 - 1/((6 w)^2 L_eq C)|) reaches the mean, is printed).
% The variac (variac.sldd: R, L placeholders, the load far below its short-circuit current): only the peak-charging models apply to it. The
% generator (placeholder L_s) cannot deliver more than its DC short-circuit current
% sqrt(2) E/(2 w L_s) (~95 A, independent of the speed): past it the bus collapses.
% Figures and metrics.csv to generation_system/results/rectifier_<stamp>/.

clear
rpms = [1800 3464 6000 8400];       % [rpm] generator speeds: engine idle, the filter study's 43.9 V, nominal, engine maximum
V_variac = 43.9;                    % [V] no-load bus voltage of the variac (compare_filters)
I_levels = [0, 9:9:180];            % [A] load current staircase: 20 steps up to the bench maximum, 180 A
T_hold = 50e-3;                     % [s] time at each level
results_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), "results", ...
                       "rectifier_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(results_dir);

% cases: the generator at each speed (its no-load voltage sqrt(6) K_e rpm - 2 Vf: converter_params sets
% the speed from V_src), then the variac
p_gen = converter_params("Boost", LV="Generator");
V_gen = sqrt(6)*p_gen.components.generator.K_e*rpms - 2*p_gen.components.rectifier.Vf;
cases = [struct('src', num2cell(repmat("Generator", size(rpms))), 'V_src', num2cell(V_gen), ...
                'rpm', num2cell(rpms), 'tag', num2cell("generator_" + rpms + "rpm")), ...
         struct('src', "Variac", 'V_src', V_variac, 'rpm', NaN, 'tag', "variac")];

model = "rectifier_test";
load_system(model);
rows = table();
curves = struct();
for c = cases
    src = c.src;
    p = converter_params("Boost", LV=src, V_src=c.V_src);
    use_components(p);
    ac = ac_source_values(p);
    m = avg_model(ac, p.components.rectifier, p.C_LV);
    f6 = 6*ac.f;
    t_lev = (0:numel(I_levels) - 1)'*T_hold;
    t_end = numel(I_levels)*T_hold;
    t_out = (0:1/(50*f6):t_end)';
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable('source_circuit', src).setVariable('ac_source', ac) ...
        .setVariable('C_bus', p.C_LV).setVariable('V_dc0', m.V_pk) ...
        .setVariable('V_src0', p.V_LV) ...    % the Source block's DC voltage (source on LV; unused by Generator / Variac)
        .setVariable('I_load_ts', timeseries(I_levels(:), t_lev)).setVariable('t_end', t_end) ...
        .setVariable('max_step', 1/(40*f6)).setVariable('t_out', t_out);
    out = sim(simIn);
    t = out.yout{1}.Values.Time;
    v = out.yout{1}.Values.Data;
    ib = out.yout{2}.Values.Data;

    % per level: the last whole 6 f periods of its second half
    n_per = floor(T_hold/2*f6);
    V_lev = zeros(size(I_levels));
    for k = 1:numel(I_levels)
        t1 = t_lev(k) + T_hold;
        w = t > t1 - n_per/f6 & t <= t1;
        h6 = 2*abs(mean((v(w) - mean(v(w))).*exp(-2i*pi*f6*t(w))));      % 6 f amplitude
        I = I_levels(k);
        V_lev(k) = mean(v(w));
        [V_id, pp_id] = m.peak_ideal(I);
        rows = [rows; table(src, c.rpm, ac.f, I, V_lev(k), V_lev(k)*I, m.V_cc(I), m.V_cc(I)*I, m.V_peak(I), ...
            m.V_pk - I/(6*ac.f*p.C_LV)/2, V_id, m.peak_ideal_R(I), ...
            max(v(w)) - min(v(w)), 2*h6, I/(6*ac.f*p.C_LV), pp_id, m.ripple_L, min(ib(w)), ...
            'VariableNames', ["source", "rpm", "f", "I_load", "V_sim", "P_sim", "V_cc", "P_cc", "V_peak", ...
            "V_peak_dV", "V_peak_ideal", "V_peak_ideal_R", "pp_sim", "pp_6f_sim", "pp_C", "pp_ideal", "pp_L", ...
            "Ib_min"])]; %#ok<AGROW>
    end
    curves.(c.tag) = struct('rpm', c.rpm, 'V', V_lev, 'm', m);

    % dynamics: the average models on the same staircase
    I_of = @(tt) I_levels(min(numel(I_levels), floor(tt/T_hold + 1e-9) + 1));
    opts = odeset('MaxStep', T_hold/50, 'RelTol', 1e-6);
    if m.L_eq > 0
        fprintf("%s: critical current of continuous conduction %.2f A, short circuit %.0f A\n", c.tag, m.I_crit, m.I_sc);
        [tm, vm] = ode45(@(tt, x) cc_rhs(x, I_of(tt), m, p.C_LV), [0 t_end], [0; m.V_pk], ...
                         odeset('MaxStep', 1e-4));    % ode15s stalls at the i = 0 clamp
        vm = vm(:, 2);
        model_name = "continuous conduction (R_{eq}, L_{eq})";
    else
        % peak charging, ideal source, as a dynamic model: C dV/dt = I_g(V) - I_o, I_g the inverse of
        % the static curve V(I) (the mean voltage, quasi-static)
        I_tab = linspace(0, 2*max(I_levels), 200);
        V_tab = m.peak_ideal_R(I_tab);              % strictly decreasing with the R drop
        I_g_id = @(x) max(interp1(V_tab, I_tab, min(x, m.V_pk), 'linear', 'extrap'), 0);
        [tm, vm] = ode15s(@(tt, x) (I_g_id(x) - I_of(tt))/p.C_LV, [0 t_end], m.V_pk, opts);
        [tp, vp] = ode15s(@(tt, x) (m.I_g(x) - I_of(tt))/p.C_LV, [0 t_end], m.V_pk, opts);
        model_name = "peak charging, ideal source (CasADi)";
    end
    v_avg = movmean(v, 50);                     % 50 samples = one 6 f period
    I_t = I_levels(min(numel(I_levels), floor(t/T_hold + 1e-9) + 1)).';
    I_m = arrayfun(I_of, tm);

    fig = figure('Visible', 'off', 'Position', [100 100 900 900]);
    tiledlayout(3, 1, 'TileSpacing', 'compact');
    nexttile; hold on; grid on;
    plot(t*1e3, v, 'Color', [0.75 0.75 0.75], 'DisplayName', 'simulation');
    plot(t*1e3, v_avg, 'k', 'LineWidth', 1.2, 'DisplayName', 'simulation, mean over 1/(6f)');
    plot(tm*1e3, vm, 'b--', 'LineWidth', 1.2, 'DisplayName', model_name);
    if m.L_eq == 0
        plot(tp*1e3, vp, 'r--', 'LineWidth', 1.2, 'DisplayName', 'peak charging, resistive (CasADi until 2026-12-07)');
    end
    ylabel('V_{dc} [V]');
    legend('Location', 'southwest');
    if m.L_eq > 0
        legend('Location', 'northeast');           % the collapse at high current is bottom right
        title(sprintf('Generator, %d rpm: E = %.1f V_{ll,rms}, f = %.0f Hz, L_s = %.0f \\muH, C = %.0f mF', c.rpm, ...
              ac.V_ll_rms, ac.f, ac.L*1e6, p.C_LV*1e3));
    else
        title(sprintf('Variac: E = %.1f V_{ll,rms}, f = %.0f Hz, ideal source, C = %.0f mF', ac.V_ll_rms, ac.f, p.C_LV*1e3));
    end
    nexttile; hold on; grid on;
    plot(t*1e3, v_avg.*I_t/1e3, 'k', 'LineWidth', 1.2, 'DisplayName', 'simulation (mean V_{dc} \times load current)');
    plot(tm*1e3, vm.*I_m/1e3, 'b--', 'LineWidth', 1.2, 'DisplayName', model_name);
    ylabel('P [kW]'); legend('Location', 'northwest');
    nexttile; hold on; grid on;
    plot(t*1e3, ib, 'Color', [0.75 0.75 0.75], 'DisplayName', 'bridge current');
    stairs(t_lev*1e3, I_levels, 'k', 'LineWidth', 1.2, 'DisplayName', 'load current');
    xlabel('t [ms]'); ylabel('I [A]'); legend('Location', 'northwest');
    exportgraphics(fig, fullfile(results_dir, "rectifier_" + c.tag + ".png"), 'Resolution', 110);
    close(fig);
end
close_system(model, 0);

% generator summary: V(I) and P(I) at every speed, simulation (markers) and continuous conduction (lines)
fig = figure('Visible', 'off', 'Position', [100 100 1000 420]);
tiledlayout(1, 2, 'TileSpacing', 'compact');
colors = lines(numel(rpms));
for tile = 1:2
    nexttile; hold on; grid on;
    for k = 1:numel(rpms)
        cv = curves.("generator_" + rpms(k) + "rpm");
        I_f = linspace(0, max(I_levels), 200);
        V_f = max(cv.m.V0 - cv.m.R_eq*I_f, 0);
        y_sim = cv.V;  y_mod = V_f;
        if tile == 2
            y_sim = cv.V.*I_levels/1e3;  y_mod = V_f.*I_f/1e3;
        end
        plot(I_levels, y_sim, 'o-', 'Color', colors(k, :), 'LineWidth', 1.2, 'DisplayName', rpms(k) + " rpm");
        plot(I_f, y_mod, '--', 'Color', colors(k, :), 'HandleVisibility', 'off');
    end
    xlabel('I_{load} [A]');
    if tile == 1
        ylabel('V_{dc} [V]'); title('Bus voltage (lines: continuous conduction)');
    else
        ylabel('P [kW]'); title('Power'); legend('Location', 'northwest');
    end
end
exportgraphics(fig, fullfile(results_dir, "rectifier_generator_summary.png"), 'Resolution', 110);
close(fig);

writetable(rows, fullfile(results_dir, "metrics.csv"));
disp(rows(:, ["source", "rpm", "I_load", "V_sim", "P_sim", "V_cc", "V_peak_ideal_R", "pp_sim", "Ib_min"]))
fprintf("Results: %s\n", results_dir);

function m = avg_model(ac, r, C)
%AVG_MODEL Average-model constants and static curves of the source + rectifier + C.
    w = 2*pi*ac.f;
    m.E = ac.V_ll_rms;
    m.V_pk = sqrt(2)*m.E - 2*r.Vf;
    m.V0 = 3*sqrt(2)/pi*m.E - 2*r.Vf;
    m.R_eq = 3*w*ac.L/pi + 2*ac.R + 2*r.R_on;
    m.L_eq = 2*ac.L;
    m.V_cc = @(I) m.V0 - m.R_eq*I;
    if m.L_eq == 0
        m.V_cc = @(I) NaN;                      % no commutation overlap without L_s
    end
    A = sqrt(2)*m.E;
    m.I_g = @(v) max(3/(pi*m.R_eq)*(2*A*sin(half_angle(A, v + 2*r.Vf)) ...
                     - 2*(v + 2*r.Vf)*half_angle(A, v + 2*r.Vf)), 0);
    m.V_peak = @(I) root_or_nan(@(v) m.I_g(v) - I, [0 m.V_pk]);   % NaN past its largest current
    m.ripple_L = NaN;
    m.I_crit = NaN;
    if m.L_eq > 0
        m.ripple_L = 2*(2/35)*m.V0/abs(1 - (6*w)^2*m.L_eq*C);
        m.I_crit = (2/35)*m.V0/(6*w*m.L_eq*abs(1 - 1/((6*w)^2*m.L_eq*C)));
        m.I_sc = sqrt(2)*m.E/(2*w*ac.L);        % DC short-circuit current (two phases)
    end
    m.peak_ideal = @(I) rectifier_peak_ideal(I, ac.V_ll_rms, ac.f, r.Vf, C);   % common/
    m.peak_ideal_R = @(I) rectifier_peak_ideal(I, ac.V_ll_rms, ac.f, r.Vf, C, 2*ac.R + 2*r.R_on);
end

function x = root_or_nan(g, range)
%ROOT_OR_NAN Root of g in range, NaN when g has the same sign at both ends.
    x = NaN;
    if sign(g(range(1))) ~= sign(g(range(2)))
        x = fzero(g, range);
    end
end

function dx = cc_rhs(x, I_o, m, C)
%CC_RHS Continuous-conduction average model, x = [bridge current; capacitor voltage]; the diodes
%   block a negative current: the current stays at zero while the bridge voltage is below v.
    i = max(x(1), 0);
    di = (m.V0 - m.R_eq*i - x(2))/m.L_eq;
    if x(1) <= 0 && di < 0
        di = 0;
    end
    dx = [di; (i - I_o)/C];
end

function a = half_angle(A, B)
%HALF_ANGLE Half conduction angle of each rectifier pulse (at most pi/6, continuous).
    a = min(acos(min(B/A, 1)), pi/6);
end
