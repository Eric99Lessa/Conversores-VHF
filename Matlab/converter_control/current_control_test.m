%% Current-control test: the firmware controller (control_task) in closed loop, any plant
% Every run goes through simulate_converter (Plant = plant, below): each converter in convs with
% each LV side circuit in sides.LV, at the operating point of current_test_point (source V_LV or
% V_HV, load resistor that gives the other voltage at IL_ref per phase), starts in the open-loop
% steady state of p.d0 and runs open loop (the observer running) until 20 ms, when the controller
% takes over with the reference IL_ref per phase (controller_settings OpenLoopStart, bumpless
% transfer; user 2026-12-09). Every source at the same loaded LV voltage (user 2026-12-09): the
% generator runs at rpm_gen (3000 rpm; never below the engine's idle, 1800 rpm, converter_params)
% and sags under the start load to V_op; the DC source is set to V_op and the variac's position
% gives the same loaded mean V_op; d0 (scaled from the 12 V point for the same start current) and
% V_HV (2.5 ohm load equivalent) follow from V_op. The AC sources start at their loaded mean
% voltage (loaded_start: open-loop pre-runs), at rest. Runs (only_runs: a subset, the others taken from
% an earlier results folder, merge_from: one law rerun updates the page without the whole study), each with
% every ADC sampling in adc_modes and every observer in observers (default the model Kalman filter):
%   PI                 controlLawPICurrentExpr (control_design)
%   FL, FL discrete    feedback linearization (controlLawFeedbackLinearizationExpr), and with the
%                      discrete-time inversion over the hold (simulation only)
%   MF                 (DMA only) model-free, F constant and F linear on the raw DMA block of the
%                      last period, alpha from the observer's V_HV (burst windows dropped, user 2026-12-09)
% FL, FL discrete and MF with the reference prefilter (cancels the PI's zero) and, with no_prefilter,
% also without it (", no prefilter": the same gains, the zero stays; user 2026-12-09).
% Gains: current_control_gains (design below; "FrequencyResponse": crossover + phase margin on
% each law's own plant, see README.md), at the DC source's point for every source (user 2026-12-09). Metrics: tools/step_metrics (the plant's true current and
% what the controller used) and rms_design_A (RMS of the plant's phase-mean current minus the
% designed FL response, expected_current, from the step to t_end). Saves runs.mat (switching plants
% resampled to 20 points per PWM period), metrics.csv, best.csv (the best run of each method by
% each metric of rank_by) and the figures to results/<run names>_<stamp>/ (not tracked). Figures
% of each case (several runs: the plant's averages as the metrics, PlantAverage): one per run, one per method (<src>_PI / _FL / _MF_compare_*: its variants) and
% one per distinct set of best runs (<src>_best<k>_compare_*). docs = true: docs/tests_data.js, the
% control page's test widget (metrics, best sets and the time series it plots: write_tests_data).
% To add a controller: a law in control_task (duty_* functions), a mode in controller_settings, its gains
% in current_control_gains and its runs below.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
t_total = tic;

%% Settings
plant = "GSSAM_expint";     % simulate_converter Plant: "Simscape" | "SPS" | "GSSAM" | "GSSAM_expint" | "CasADi"
controller_code = "MATLAB";  % simulate_converter ControllerCode: "MATLAB" (control_task.m) | "Firmware" (the C code)
convs = "Boost";            % "Boost" | "Buck" | "Bidirectional", several: one run set each
sides = struct('LV', ["DC", "Generator", "Variac"], 'HV', "");   % side circuits (converter_params LV=, HV=;
                            %   "": the converter's default; several LV: one run set each; e.g. the
                            %   Bidirectional with the source on HV: LV = "Resistor", HV = "DC")
V_LV = 12;                  % [V] LV side (source, or the nominal load side)
IL_ref = 16;                % [A] reference per phase after the step
V_HV_of = @(V_LV) sqrt(3*IL_ref*V_LV*2.5);   % [V] HV side (source, or the nominal load side: 2.5 ohm here)
rpm_gen = 3000;             % [rpm] generator speed (user 2026-12-09; above the engine's idle, p.rpm_min): sets the
                            %   LV voltage of every source (its loaded mean at the start point, V_op)
d0 = 0.58;                  % switched IGBT's duty of the initial state at V_LV (scaled to V_op)
f_ctrl = 1e3;               % [Hz] control and ADC rate (must divide f_sw): the firmware's CONTROL_RATE_HZ
t_end = 0.1;                % [s]
% Observers (each run with each): name, ObserverMethod of controller_settings ("None": the ADC
% samples), process noise scale of the "Kalman" one (KalmanQScale, 1: calibration.h, the 100 used here until 2026-12-18) and plant
% identification (R_L, VD, firmware observer.c). All rows: the filter comparison of
% compare_filters in closed loop (window estimators dropped there, 2026-12-05).
observers = table( ...
    ["ADC"; "Kalman"; "Model Kalman"; "Model Kalman + plant ID"; "Block algebraic"], ...
    ["None"; "Kalman"; "ModelKalman"; "ModelKalman"; "BlockAlgebraic"], [1; 1; 1; 1; 1], [false; false; false; true; false], ...
    'VariableNames', ["name", "method", "q_scale", "plant_id"]);   % "Block algebraic": DMA only
observers = observers(3, :);   % the model Kalman filter (PI and FL never on the raw ADC, user 2026-12-09)
adc_modes = ["Burst", "DMA"];  % ADC sampling (p.adc_mode): "Burst" (firmware) | "DMA" (simulation only: block of
                            %   f_dma/f_ctrl readings per channel; "ADC" = the block mean). Model-free: DMA only
load_id = false;            % load identification (G, IDC)
adc_noise = true;           % ADC noise (p.var_*/p.adc_samples); false: none
docs = false;               % true: docs/tests_data.js (the control page's test widget)
only_runs = "";             % runs to make: labels, e.g. "FL discrete (burst)", or methods, e.g. "PI" ("": every run)
merge_from = "latest";      % with only_runs: the other runs from this results folder ("latest": the newest one of
                            %   the same cases; "": none), so best sets, figures and docs cover every run
no_prefilter = true;        % also every FL / MF law without the reference prefilter (same gains: the PI's zero stays)
rank_by = ["rms_design_A", "rise_ms", "settling_ms", "overshoot_pct", "ss_error_A", ...
           "pre_step_error_A", "phase_spread_A", "est_duty_var"];   % metrics.csv columns, smaller |value| is better
% PI: "FrequencyResponse" (crossover fc_pi, PI phase pi_phase) or "PolePlacement" (ts, zeta).
% Feedback linearization (and model-free): always pole placement, zeta and the 2 % settling time
% ts (30 ms: the settling of the 100 Hz / 60 deg frequency-response design used until 2026-12-05,
% 27 ms), with the reference prefilter (controller_settings RefPrefilter) cancelling the PI's zero.
design = struct('method', "FrequencyResponse", ...
                'pi_discrete', true, 'fc_pi', 180, 'pi_phase', -60, ...   % PI: discrete design, [Hz], [deg] (sweep, user 2026-12-09; was 100 / -88)
                'ts', 0.03, 'zeta', sqrt(2)/2, 'IL_ref', IL_ref);

%% Runs: law, label, method, ADC sampling and extra controller_settings options of each
defs = struct('law', {}, 'name', {}, 'method', {}, 'adc', {}, 'opts', {});
for a = adc_modes
    defs = [defs, struct('law', "PI", 'name', "PI", 'method', "PI", 'adc', a, 'opts', {{}}), ...
            struct('law', "FeedbackLinearization", 'name', "FL", 'method', "FL", 'adc', a, 'opts', {{}}), ...
            struct('law', "FeedbackLinearizationDiscrete", 'name', "FL discrete", 'method', "FL", 'adc', a, 'opts', {{}})]; %#ok<AGROW>
    if a == "DMA"                               % the model-free law needs the DMA
        defs = [defs, struct('law', "ModelFree", 'name', "MF, F constant", 'method', "MF", 'adc', a, 'opts', {{}}), ...
                struct('law', "ModelFree", 'name', "MF, F linear", 'method', "MF", 'adc', a, 'opts', {{"ModelFreeF", "Linear"}}), ...
                struct('law', "ModelFreeDiscrete", 'name', "MF discrete", 'method', "MF", 'adc', a, 'opts', {{}})]; %#ok<AGROW>
    end
end
for k = 1:numel(defs)
    defs(k).prefilter = defs(k).law ~= "PI";
end
if no_prefilter                                 % each FL / MF run again without the prefilter, next to it
    out = defs([]);
    for d = defs
        out(end + 1) = d; %#ok<SAGROW>
        if d.prefilter
            d.prefilter = false;  d.name = d.name + ", no prefilter";
            out(end + 1) = d; %#ok<SAGROW>
        end
    end
    defs = out;
end
[O, J] = ndgrid(1:height(observers), 1:numel(defs));   % every run with every observer (the
O = O(:).';  J = J(:).';                                 % model-free law: alpha only from it)
keep = ~startsWith([defs(J).law], "ModelFree") | O == 1;            % model-free once (the first observer)
O = O(keep);  J = J(keep);
D = defs(J);
labels = [D.name] + " (" + replace([D.adc], "Burst", "burst") + ")";
if height(observers) > 1
    labels = labels + ", " + observers.name(O).';
end
methods = [D.method];
if any(only_runs ~= "")
    keep = ismember(labels, only_runs) | ismember(methods, only_runs);
    O = O(keep);  J = J(keep);  D = D(keep);  labels = labels(keep);  methods = methods(keep);
end

%% Operating point: every source at the generator's loaded LV voltage (user 2026-12-09)
% The generator at rpm_gen, open loop at d0_op, sags to the loaded mean V_op; d0_op = d0 scaled to
% V_op for the start current of the V_LV point (lossless: IL ~ V_LV/(1-d)^2); both solved together.
% The variac's position is then set so that its loaded mean at d0_op is V_op too.
pc = struct('conv', convs(1), 'HV', sides.HV, 'IL_ref', IL_ref, 'f_ctrl', f_ctrl, 'V_HV_of', V_HV_of);
d0_of = @(V) 1 - (1 - d0)*sqrt(V/V_LV);
pg = test_point(pc, "Generator", V_LV, d0, struct('rpm', rpm_gen));
V_op = pg.V_LV;                               % no-load at rpm_gen: the first guess
src = struct('Generator', struct('rpm', rpm_gen), 'Variac', struct(), 'DC', struct());
for it = 1:5
    pg = test_point(pc, "Generator", V_op, d0_of(V_op), src.Generator);
    pg.V_src_start = V_op;
    [pg, V_g] = loaded_start(pg);
    src.Generator.src_op = pg.src_op;         % the next pre-run starts from this state
    fprintf("Operating point: generator at %g rpm, d0 %.4f: loaded mean V_LV %.3f V\n", rpm_gen, d0_of(V_op), V_g);
    done = abs(V_g - V_op) < 0.05;
    V_op = V_g;
    if done, break, end
end
src.Generator.V_src_start = V_op;            % and src_op: the last pre-run's end state (winding currents)
d0_op = d0_of(V_op);
if ismember("Variac", sides.LV)
    Vf2 = 2*pg.components.rectifier.Vf;
    pv = test_point(pc, "Variac", V_op, d0_op, struct());
    src.Variac.ratio = pv.variac_ratio;  src.Variac.V_src_start = V_op;
    for it = 1:5
        pv = test_point(pc, "Variac", V_op, d0_op, src.Variac);
        [pv, V_v] = loaded_start(pv);
        fprintf("Operating point: variac at %.4f, d0 %.4f: loaded mean V_LV %.3f V\n", src.Variac.ratio, d0_op, V_v);
        src.Variac.V_src_start = V_v;
        src.Variac.src_op = pv.src_op;
        if abs(V_v - V_op) < 0.05, break, end
        src.Variac.ratio = src.Variac.ratio*(V_op + Vf2)/(V_v + Vf2);
        src.Variac.V_src_start = V_op;        % the next start: at the target
    end
end
V_HV_c = V_HV_of(V_op);

%% Simulations
log = {};
if startsWith(plant, "GSSAM")
    log = {"LogWindows", [0 t_end]};          % the ripple over the whole run (plant figures)
end
[CC, SS] = ndgrid(1:numel(convs), 1:numel(sides.LV));   % cases: converter x LV side circuit
n_c = numel(CC);  n_r = numel(J);
runs = cell(n_c, n_r);  P = cell(n_c, 1);  rows = table();  fl_gains = zeros(n_c, 2);
for c = 1:n_c
    p = test_point(setfield(pc, 'conv', convs(CC(c))), sides.LV(SS(c)), V_op, d0_op, src.(sides.LV(SS(c))));
    p.t_end = t_end;
    p.expint_dense_pts = 30;                  % ripple rebuilt over the whole run: 30 points per period
    [p.var_IL, p.var_LV, p.var_HV] = deal(adc_noise*p.var_IL, adc_noise*p.var_LV, adc_noise*p.var_HV);
    P{c} = p;
    % gains of every source from the DC source's point (user 2026-12-09: one design, not one per source)
    pd = test_point(setfield(pc, 'conv', convs(CC(c))), "DC", V_op, d0_op, src.DC);
    [fl_gains(c, 1), fl_gains(c, 2)] = current_control_gains("FeedbackLinearization", pd, V_HV_c, design);
    for r = 1:n_r
        pr = p;  pr.adc_mode = D(r).adc;
        pd.adc_mode = D(r).adc;
        [Kp, Ki, note] = current_control_gains(D(r).law, pd, V_HV_c, design);
        fprintf("[%d/%d] %s, %s: Kp_i = %.4g, Ki_i = %.4g (%s)\n", (c - 1)*n_r + r, n_c*n_r, ...
                run_name(pr), labels(r), Kp, Ki, note);
        ctrl = controller_settings(pr, "Mode", D(r).law, "Kp_i", Kp, "Ki_i", Ki, "IL_ref", IL_ref, ...
                                   "Observer", observers.method(O(r)) ~= "None", ...
                                   "ObserverMethod", replace(observers.method(O(r)), "None", "Kalman"), ...
                                   "KalmanQScale", observers.q_scale(O(r)), "PlantID", observers.plant_id(O(r)), ...
                                   "LoadID", load_id, "RefPrefilter", D(r).prefilter, ...
                                   "OpenLoopStart", true, D(r).opts{:});
        res = simulate_converter(pr, "Plant", plant, "Controller", ctrl, "ControllerCode", controller_code, log{:});
        if ismember(plant, ["Simscape", "SPS"])
            res = compact_result(res, pr);
        end
        % the step starts where the open loop left the plant (an AC source's rectifier ripple
        % moves the current around the start state): the reference before the switch, as the
        % metrics and the designed response read it, is the plant's phase-mean current over the
        % last 5 ms before it (the law tracks the current there)
        t_sw = ctrl.IL_ref_profile.t(2);
        I_sw = mean(res.IL(res.t >= t_sw - 5e-3 & res.t < t_sw, :), 'all');
        res.ctrl.IL_ref_profile.v(1, :) = I_sw;
        res.est.IL_ref(res.est.t < t_sw, :) = I_sw;
        runs{c, r} = res;
        % metrics on the PWM-period average (y_dc); with a variac source also on the average over
        % one rectifier ripple period 1/(6 f) (the controller does not act on that ripple)
        refs = "PWM period";  T_avg = pr.T;
        if ismember("Variac", [pr.lv_circuit, pr.hv_circuit])
            refs = [refs, "360 Hz ripple"];  T_avg = [T_avg, 1/(6*pr.components.variac.f)]; %#ok<AGROW>
        end
        for k = 1:numel(refs)
            rows = [rows; [table(c, run_name(pr), string(pr.lv_circuit), labels(r), methods(r), D(r).adc, ...
                                 observers.name(O(r)), refs(k), Kp, Ki, ...
                                 'VariableNames', ["case", "converter", "source", "controller", "method", "sampling", ...
                                                   "observer", "average_over", "Kp_i", "Ki_i"]), ...
                           step_metrics(res, pr, T_avg(k)), ...
                           table(rms_vs_design(res, pr, T_avg(k), fl_gains(c, :)), 'VariableNames', "rms_design_A")]]; %#ok<AGROW>
        end
    end
end

%% Only some runs made: the others from an earlier results folder (merge_from)
merged = "";
if any(only_runs ~= "") && merge_from ~= ""
    [runs, rows, labels, methods, merged] = merge_runs(here, merge_from, P, runs, rows, labels, methods);
    n_r = numel(labels);
    fprintf("Other runs from %s\n", merged);
end
disp(rows);

%% Best run of each method by each metric (per case; the variac on its 360 Hz average)
best = table();
for c = 1:n_c
    m = rows(rows.case == c, :);
    if any(m.average_over == "360 Hz ripple")
        m = m(m.average_over == "360 Hz ripple", :);
    end
    for metric = rank_by
        score = abs(m.(metric));  score(isnan(score)) = Inf;
        pick = zeros(1, 0);
        for g = unique(methods, 'stable')
            in = find(methods == g);
            [~, i] = min(score(in));
            pick(end + 1) = in(i);                      %#ok<SAGROW>
        end
        best = [best; table(c, metric, {pick}, strjoin(labels(pick), " | "), ...
                            'VariableNames', ["case", "metric", "runs", "labels"])]; %#ok<AGROW>
    end
end
best.set = zeros(height(best), 1);       % one figure per distinct set of a case
for c = 1:n_c
    in = best.case == c;
    [~, ~, best.set(in)] = unique(best.labels(in), 'stable');
end

%% Save
run_names = unique(string(cellfun(@run_name, P, "UniformOutput", false)), 'stable');
out_dir = fullfile(here, "results", strjoin(run_names, "+") + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
mkdir(out_dir);
writetable(rows, fullfile(out_dir, "metrics.csv"));
writetable(removevars(best, "runs"), fullfile(out_dir, "best.csv"));
settings = struct('plant', plant, 'convs', convs, 'sides', sides, 'V_LV', V_op, 'V_HV', V_HV_c, ...
                  'IL_ref', IL_ref, 'd0', d0_op, 'rpm_gen', rpm_gen, 'sources', src, 'f_ctrl', f_ctrl, 'adc_modes', adc_modes, 'observers', observers,  ...
                  'load_id', load_id, 'adc_noise', adc_noise, 'design', design, 'labels', labels, 'methods', methods, ...
                  'merged_from', merged);
save(fullfile(out_dir, "runs.mat"), "runs", "P", "rows", "best", "settings", "-v7.3");

%% Figures (results folder) and with docs the page's data (docs/tests_data.js: metrics and time series)
t_range = [0.01 t_end];   % [s] around the reference step (20 ms)
srcs = cellfun(@(p) string(lower(p.lv_circuit)), P).';   % dc | generator | variac
if numel(convs) > 1
    srcs = cellfun(@(p) string(lower(p.converter)), P).' + "_" + srcs;
end
T_avg = cellfun(@(p) p.T, P).';                     % plant averages as the metrics: the PWM period,
for c = 1:n_c                                       %   the variac over its 360 Hz ripple
    if ismember("Variac", [P{c}.lv_circuit, P{c}.hv_circuit])
        T_avg(c) = 1/(6*P{c}.components.variac.f);
    end
end
if docs
    write_tests_data(fullfile(here, "docs", "tests_data.js"), rows, best, srcs, ...
                     struct('date', string(datetime('today', 'Format', 'yyyy-MM-dd')), 'plant', plant, 't_end', t_end, ...
                            'f_ctrl', f_ctrl, 'IL_ref', IL_ref, 'observer', observers.name(1), 'rank_by', rank_by), ...
                     runs, T_avg, fl_gains, t_range);
end
for c = 1:n_c
    p = P{c};
    src = srcs(c);
    ttl = sprintf("%s, R_{load} = %.3g \\Omega, f_{ctrl} = %g kHz (%s)", replace(run_name(p), "_", " "), ...
                  p.R_load, f_ctrl/1e3, replace(plant, "_", "\_"));
    plot_opts = {"Title", ttl, "TimeRange", t_range, "Expected", fl_gains(c, :), "PlantAverage", T_avg(c)};
    for r = 1:n_r                                       % one figure per run
        plot_control_results(runs(c, r), labels(r), fullfile(out_dir, src + "_" + ...
                             strip(regexprep(lower(labels(r)), "[^a-z0-9]+", "_"), "_")), plot_opts{:});
    end
    for g = unique(methods, 'stable')                   % each method: its variants
        in = methods == g;
        plot_control_results(runs(c, in), labels(in), fullfile(out_dir, src + "_" + g), plot_opts{:});
    end
    b = best(best.case == c, :);
    for s = unique(b.set).'                             % best of each method: one figure per distinct set
        pick = b.runs{find(b.set == s, 1)};
        plot_control_results(runs(c, pick), labels(pick), fullfile(out_dir, src + "_best" + s), plot_opts{:});
    end
end
for f = plot_comparison(runs, P, labels, IL_ref, fl_gains)   % true plant signals of every run
    save_figure_fullscreen(f, fullfile(out_dir, string(f.UserData) + ".png"));
end
bdclose('all');
fprintf("Results saved to %s\nTotal time: %.1f min\n", out_dir, toc(t_total)/60);

%% Local functions
function [runs, rows, labels, methods, folder] = merge_runs(here, from, P, runs, rows, labels, methods)
%MERGE_RUNS The runs just made (labels) put in place of their namesakes among those of results folder
%   from (or of the newest folder of the same cases: "latest"), the others kept; rows in the old order.
    names = string(cellfun(@run_name, P, 'UniformOutput', false));
    if from == "latest"
        d = dir(fullfile(here, "results", strjoin(names, "+") + "_*", "runs.mat"));
        assert(~isempty(d), "merge_from: no results folder of these cases");
        [~, k] = max([d.datenum]);
        from = d(k).folder;
    elseif ~isfolder(from)
        from = fullfile(here, "results", from);
    end
    folder = string(from);
    old = load(fullfile(from, "runs.mat"), "runs", "P", "rows", "settings");
    assert(isequal(string(cellfun(@run_name, old.P, 'UniformOutput', false)), names), ...
           "merge_from: %s has other cases", from);
    L = old.settings.labels;  M = old.settings.methods;  R = old.runs;
    for r = 1:numel(labels)
        i = find(L == labels(r));
        if isempty(i), i = numel(L) + 1; end
        L(i) = labels(r);  M(i) = methods(r);  R(:, i) = runs(:, r);
    end
    rows = [old.rows(~ismember(old.rows.controller, labels), :); rows];
    [~, ord] = ismember(rows.controller, L);
    [~, k] = sortrows([rows.case, ord]);            % stable: the variac's two rows keep their order
    rows = rows(k, :);
    runs = R;  labels = L;  methods = M;
end

function p = test_point(pc, lv, V_op, d0, src)
%TEST_POINT current_test_point at the LV voltage V_op (R_load from V_HV_of(V_op)) and duty d0, with
%   the AC source's own setting: src.rpm (generator) or src.ratio (variac position; p.V_LV = the
%   no-load rectified voltage of either), src.V_src_start and src.src_op (start at the loaded mean,
%   from the pre-run's end state: loaded_start).
    p = current_test_point(pc.conv, V_op, pc.V_HV_of(V_op), pc.IL_ref, pc.f_ctrl, LV=lv, HV=pc.HV);
    p.d0 = d0;
    if isfield(src, 'rpm')
        p.rpm = src.rpm;
        p.V_LV = sqrt(6)*p.components.generator.K_e*p.rpm - 2*p.components.rectifier.Vf;
    end
    if isfield(src, 'ratio')
        p.variac_ratio = src.ratio;
        p.V_LV = sqrt(2)*p.components.variac.V_ll_rms*p.variac_ratio - 2*p.components.rectifier.Vf;
    end
    if isfield(src, 'V_src_start')
        p.V_src_start = src.V_src_start;
    end
    if isfield(src, 'src_op')
        p.src_op = src.src_op;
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

function e_rms = rms_vs_design(res, p, T_avg, gains)
%RMS_VS_DESIGN RMS of the plant's phase-mean current (centred averages over T_avg, every T/4, as
%   step_metrics) minus the designed FL response (expected_current, gains = [Kp Ki]) from the
%   reference step to the end of the run.
    t = (T_avg:p.T/4:p.t_end - T_avg).';
    I = mean(period_average(res.t, res.IL, T_avg, t + T_avg/2), 2);
    e = res.est;
    I_exp = expected_current(t, e.t, e.IL_ref(:, 1), gains(1), gains(2));
    after = t >= res.ctrl.IL_ref_profile.t(2);
    e_rms = sqrt(mean((I(after) - I_exp(after)).^2));
end

function figs = plot_comparison(runs, P, labels, IL_ref, fl_gains)
%PLOT_COMPARISON Phase-averaged current and load-side voltage (true, PWM-period averages) of every run;
%   with the current, the designed FL response (fl_gains(c, :) = [Kp Ki] of case c, expected_current).
    colors = lines(numel(labels));
    figs = gobjects(1, 2);
    names = ["current", "voltage"];
    for s = 1:2
        figs(s) = figure('Name', "Current control - " + names(s), 'UserData', names(s), 'Visible', 'off');
        tl = tiledlayout(numel(P), 1, 'TileSpacing', 'compact');
        title(tl, sprintf("Current reference step to %g A per phase (PWM-period averages)", IL_ref));
        for c = 1:numel(P)
            p = P{c};
            [~, load_side] = bus_sides(p);
            ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
            t = (p.T:p.T/4:p.t_end - p.T).';
            for l = 1:numel(labels)
                r = runs{c, l};
                if s == 1
                    y = mean(period_average(r.t, r.IL, p.T, t + p.T/2), 2);
                else
                    y = period_average(r.t, r.("V_" + load_side), p.T, t + p.T/2);
                end
                plot(ax, 1e3*t, y, 'Color', colors(l, :), 'LineWidth', 1.5, 'DisplayName', labels(l));
            end
            if s == 1
                e = runs{c, 1}.est;
                ref = interp1(e.t, e.IL_ref(:, 1), t, 'previous', 'extrap');   % as the controller held it
                plot(ax, 1e3*t, ref, 'k--', 'LineWidth', 1, 'DisplayName', 'Reference');
                plot(ax, 1e3*t, expected_current(t, e.t, e.IL_ref(:, 1), fl_gains(c, 1), fl_gains(c, 2)), 'k:', ...
                     'LineWidth', 1.5, 'DisplayName', 'Expected (FL design)');
                ylabel(ax, "I_L (phase mean) [A]");
            else
                ylabel(ax, "V_{" + load_side + "} [V]");
            end
            title(ax, replace(run_name(p), "_", " "));
        end
        lg = legend(ax);               % one legend, outside the plots (the same runs in every tile)
        lg.Layout.Tile = 'east';
        xlabel(ax, 't [ms]');
    end
end
