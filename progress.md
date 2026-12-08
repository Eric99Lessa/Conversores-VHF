# Progress Log

Finished work. Earlier work (from `TODO.md` *Done*, newest first) first; sessions since 2026-12-05
appended at the end, oldest first.

## Earlier work (from TODO.md)

- 2026-12-03: model-free feedback linearization in the simulated controller (control mode 3,
  `controller_settings(..., Mode="ModelFree")`, windows of IL and of the model's duty in `control_task`,
  law in `current_control_duty`, the FL's gains). `alg_est_coeffs` fixed: exact on ramps (its
  derivative had a slope gain 1 + 1/(2m^2), its value a ramp bias); the stale local copies in the
  `observers/derivative_filters` test scripts removed, so the observer's "AlgebraicEstimator" changes
  too (`compare_filters` figures not rerun). ADC noise placeholder raised 3 -> 12 counts (averaged IL
  std 0.1 A). Tests (`control_test.m`, `test = "ModelFree"` / `"ModelFreeWindow"`, boost DC,
  8.2 -> 16 A, raw ADC samples, 12 counts): FL rise 2 ms, 45 % overshoot, current std 1.4 A;
  model-free window 50: rise 33.5 ms, 40 %, std 0.06 A (the ADC floor); alpha measured better than
  fixed; algebraic = Savitzky-Golay. Window sweep 2-50: shorter is faster (2: rise 5.5 ms, 16 %), but
  2 periods passes more noise to the duty (2.6x that of 10); 4-10 periods is the compromise.
  Variac source (same tests): alpha measured again faster with less overshoot (47 against 58 %);
  short windows amplify the rectifier's 360 Hz oscillation (current variance 9.5-11 A2 at 2-4 periods
  against 6.7 A2 from 24), so 6-10 periods suits both sources. Control page: tests in tabs per
  source (DC | variac) and per controller (PI | FL | comparison | model-free).
- 2026-12-03: model-free feedback linearization, design step (`control_design/scripts/script_modelFree.m`,
  `lib/controlLawModelFreeExpr.m`, `lib/modelFreeEstimatorCoeffs.m`, `generated/ModelFree/`). Per phase
  IL_dot = F + alpha*d; d = (-F_hat + Kp_i*e + Ki_i*int_e)/alpha, the FL's gains (checked: with
  F_hat = F the closed loop is the FL's). alpha = dIL/dd per converter ((V_HV + VD)/L Boost / Buck,
  V_HV/L Bidirectional), measured or nominal voltages (controller setting, next step). F_hat =
  c_y*IL_window - alpha*c_d*d_window, c_y algebraic or Savitzky-Golay, c_d derived so the estimate is
  exact for a constant F and held duties (self-check in the script). Found: `alg_est_coeffs`'s
  derivative has a slope gain 1 + 1/(2m^2) (trapezoidal rule on a quadratic weight; +5.6 % at m = 3),
  corrected only inside `modelFreeEstimatorCoeffs`; the observer's "AlgebraicEstimator" still has it.
- 2026-12-03: test commands as profiles. No `p.d1` / `p.t_step`: without `p.duty_profile` the duty
  stays at `p.d0`; the GSSAM study's step is `duty_profiles(p, "step")` (`common/duty_profiles.m`,
  "steps" for any staircase). Closed loop: the reference is `ctrl.IL_ref_profile`
  (`controller_settings(..., IL_ref=[..], t_ref=[..])`), block `IL_ref` of the model a From Workspace
  (was a Step). Shared builder `common/profile_steps.m` (changes T/2 off the update grid, as
  `p.t_step` was). Saved runs migrated (the profile equals the old d0 -> d1 at t_step bit for bit);
  open-loop order-3 GSSAM reruns identical; a reference staircase reaches the controller at the
  expected updates in the GSSAM and CasADi plants.
- 2026-12-03: three converters instead of four cases: `p.converter` = "Boost" | "Buck" | "Bidirectional"
  (the gating, the firmware's PWM modes) and the circuit on each side, `converter_params(conv, LV=, HV=)`
  -> `p.lv_circuit`, `p.hv_circuit` (replaces `Bidirectional=true`, `SourceCircuit=`, `LoadCircuit=`,
  `p.bidirectional`, `p.source_circuit`, `p.load_circuit`); the source side sets the power flow
  (`converter_mode(p).flow`, `bus_sides(p)`). Bidirectional duty = the low IGBT's (d_top = 1 - d;
  `control_task` converts to the firmware's d_top). Control design: one law per converter on
  `controlDesignModel` (Bidirectional: synchronous leg, VD = 0, either flow); `current_control_gains(law,
  p, ...)`, `currentPlantSmallSignal(p, ...)`. Result files and folders named by `run_name(p)`; the saved
  runs of `gssam/reference`, `gssam/results/runs` and the study folders migrated to the new `p` and names.
  Checks: every case and plant sets the same variants as before; open-loop GSSAM: Bidirectional = Boost
  / Buck currents with the source on LV / HV; CasADi closed loop (PI, feedback linearization) reaches the
  reference in all four configurations.
  Fixed with it: the GSSAM's per-phase PWM latch started phases V and W at `p.d0` instead of u's duty
  in the Bidirectional with the source on LV (initial condition of `Phase 2/3 delay`, now `p.d0`):
  a start-up transient of up to 2.6 A, gone by ~15 ms (before the duty step, so the study's ripple
  errors after the step are unchanged to 4e-6 A); its 17 saved GSSAM runs were set aside to be rerun.
  The other three configurations rerun bit-identical to their saved runs.
- 2026-12-02: four converter cases in the simulation (`common/converter_mode.m`): orientation Boost / Buck
  times gating single / complementary. New: Bidirectional (source on LV) (the firmware's
  `PWM_MODE_COMPLEMENTARY`); Bidirectional (source on HV) is the former Bidirectional (simulation only). The model's
  `converter` now selects only the sides, `gating` the MCPWM, `pwm_mode` (computed in
  `simulate_converter`) the Controller; `control_task` gets mode 3 (complementary buck) and follows
  `control.c` in mode 2 (boost orientation, synchronous-bridge feedback linearization, VD neglected).
  Control design: cases Bidirectional (source on LV) / Bidirectional (source on HV) (generated laws regenerated); the
  frequency-response PI is designed on each orientation's main switch (the boost's d_top gain is
  negative); fixed the pole-placement PI of the Bidirectional with the source on HV (its gains were negated twice).
  Checks: the three existing cases bit-identical to the saved order-12 runs; CasADi closed loop tracks
  in all four cases; audit 0 open findings, no algebraic loop in 13 configurations.
- 2026-12-03: source circuit "Variac": the generator + rectifier circuit (same blocks) fed by the
  grid through a 3-phase variac, `components/variac.sldd` (220 V line-line, 60 Hz, R = L = 0:
  ideal, as decided), fixed position `p.variac_ratio` (default 0.0448: 12 V no-load rectified).
  The blocks read `ac_source` (V_ll_rms, f, R, L, impedance_option: 0 = ideal in Simscape) from
  `simulate_converter` (`ac_source_values`, replaces `generator_emf`; generator runs identical).
  Boost, 30 ms, time-averaged over 15-20 / 25-30 ms: Simscape V_LV 11.206 / 10.876, V_HV
  15.937 / 22.209; SPS the same; GSSAM 11.203 / 10.877, 15.937 / 22.211 (both side solvers);
  CasADi 11.491 / 11.069 (exact six-pulse average for a constant bus voltage, no inductance: the
  360 Hz bus ripple makes it ~0.3 V high). Open: variac / grid impedance from the bench.
- 2026-12-03: side circuits in the SPS and CasADi plants. SPS: `side_circuit.slx` mask `domain`
  ("Simscape" | "SPS") with SPS versions of the four circuits; the SPS power stage is one stage
  with LV side / HV side (its two source-side variants removed); SPS runs of the four cases
  identical; the SPS ZIP reads the bus voltage through the lag `p.sps_zip_tau` = T/30 (the SPS
  network declares direct feedthrough: algebraic loop otherwise; T/120 gives the same within
  1 mV). Generator + ZIP SPS vs Simscape: IL 17.584 / 17.59, V_LV 7.637 / 7.64, V_HV 14.672 /
  14.67; Boost ZIP 26.286 in Simscape, SPS and GSSAM (the 26.383 quoted before was a stale
  reference). CasADi: averaged ZIP (`common/zip_current.m`, the .ssc law) and generator + averaged
  diode bridge (E = 3*sqrt(2)/pi*V_LL - 2*Vf, R_eq = 3/pi*w*L + 2R + 2R_on, I_g >= 0): Boost ZIP
  26.339, Buck ZIP 6.944 / 6.951; generator + ZIP V_LV 7.24 / 7.64 (the averaged bridge's no-load
  voltage is ~0.95 of the peak the switching models reach at light load); runs without circuits
  identical. Open: a better averaged rectifier (light-load peak charging) if the CasADi plant is
  used with the generator.
- 2026-12-03: side circuits coupled to the GSSAM: one shared file `simulink/side_circuit.slx`
  (all circuits, mask `circuit` / `V_dc`) used by the Simscape plant (LV / HV side) and by the GSSAM
  plant's new Inputs u variant "Circuits" (`gssam_inputs`): source side current-driven (converter
  current from the GSSAM state, pulsed on HV), load side voltage-driven (V_load(t) with ripple),
  step averages back to u. `SideSolver` "Variable" (ode23t) or "Fixed" (local solver T/30). Checks:
  DC source + resistor through the circuits = constant path (2 mV in transients, step-average lag);
  generator + ZIP vs Simscape: V_LV 7.633 / 7.64, V_HV 14.676 / 14.67, IL 17.587 / 17.59; buck ZIP
  6.937 / 6.951 (GSSAM buck error); saved order-12 studies and Simscape / SPS runs identical; audit
  0 open. Speed: 30 ms in 2.2 s (Variable) / 11.7 s (Fixed) execution. Open: SPS versions of the
  circuits.
- 2026-12-03: side circuits in the Simscape plant: `lv_side` "Generator" (3-phase generator + diode
  rectifier VUO110-12NO7 on LV; `generator.sldd`, `rectifier.sldd`; p.rpm such that the no-load
  rectified voltage is p.V_LV, ~1824 rpm) and "ZIP" (ZIP load on either side,
  `simulink/+side_circuits/zip_load.ssc`; by default sized to start in the resistor's steady state),
  via `converter_params(..., LV=, HV=)`. Existing runs (Simscape, SPS, four
  cases) identical; the ZIP current matches its formula; audit 0 open. Fixed G_off unit in
  `generation_system/scripts` (uS value passed as S: 0.083 S leakage per diode). Open: generator
  K_e / R / L to be revised (bench: ~72 V rectified, not at top speed); GSSAM / SPS / CasADi with these
  circuits (GSSAM: the measured source voltage and load current as inputs).
- 2026-12-03: controller with the firmware's three modes only (`pwm_mode` 3 removed): the load side is
  `ctrl.load_hv` (observer models, HV-current estimate, load identification), the complementary mode
  uses the measured current and the firmware's synchronous law in either direction, and
  `ctrl.ref_sign` converts the reference (source -> load direction). Boost, Buck and Bidirectional (source on LV)
  bit-identical (18 closed-loop runs, CasADi and GSSAM); Bidirectional (source on HV) PI identical, its feedback
  linearization now the synchronous law (5.05 A for 5 A without observer, as the other cases).
  Also registered in the project the prints and figures of the two previous commits.
- 2026-12-02: the model's selectors without the four cases: `lv_side`, `hv_side` = "Source" | "Load"
  (side variants, SPS power stage per source side, capacitor deviation, logging) and `gating` =
  "Low" | "High" | "Complementary" (MCPWM variants = the firmware's PWM modes); `IL0` set as measured
  (no sign expressions in the dialogs). `p` and the controller unchanged. Checks: Simscape and SPS
  (5 ms, four cases) and the four saved GSSAM order-12 runs identical; audit 0 open findings.
- 2026-12-02: one GSSAM leg model (`gssam/gssam_leg.m`): `gssam_matrices` and the GSSAM blocks describe
  the leg by `src_lv` (source side; the source is a measured input), `i_dir` (current direction, which
  diode conducts in CCM) and `u_low` (which IGBT u drives) instead of Boost/Buck x switch_mode. Matrices
  bit-identical in every case; the order-12 runs of the four saved studies rerun identical. Next stages
  (agreed): gating modes as in the firmware with LV / HV side selectors, then more side circuits.
- 2026-12-02: Bidirectional with the source on LV, dead-time edge shift in the GSSAM (CCM only). In CCM its current is
  positive at both dead intervals: the low IGBT turns on `t_dead` late, and the Controller's compensation
  restores the width by moving the falling edge, so the switching model's low pulse is `t_dead` late (the
  the error of the Bidirectional with the source on HV is at the falling edge: compensated exactly, no shift). The GSSAM pulses now
  start `p.t_dead_shift` (= `t_dead`, set by `converter_params` for this case only) later, added to the
  gate-driver delay in `simulate_converter`; ignored when matching the switching reference. Study
  `bidirectional_LV-dc_HV-resistor_iload_80uH_R1/20261202_221939`: the boost's ripple errors at every order (order 12:
  2.09 % / 0.26 %; before: ≈ 28 % / 8 % from order 3), suggested order 36. DC error 0.051 A / 10 mV,
  5.5× / 6.8× the boost's, not investigated.

- 2026-12-02: truncated Taylor series for the exact step's `expm` tested and dropped (unstable at h = T/3:
  ρ(A)·h ≈ 2πN/3). Cleanup: the generated `gssam_ss` files, `build_gssam` and `use_gssam_order` removed
  (the blocks call `gssam_matrices` directly); the symbolic model is written by
  `gssam/symbolic/build_symbolic_gssam.m` (reference of `tools/test_gssam_matrices`). One simulation
  function, `Matlab/simulink/simulate_converter.m`, for every converter simulation: plants Simscape, SPS,
  GSSAM, GSSAM_expint (default, order 12) and CasADi (the firmware controller on the averaged model);
  `simulate_switching`, `simulate_gssam`, `converter_simulation_input` and `casadi_converter_plant` merged
  into it (results identical). `gssam_params` renamed `converter_params` (`Matlab/common/`); study helpers
  moved to `gssam/tools/`, `source_voltage` / `load_capacitance` to `common/`.
  Results deleted: all of `gssam/results/` (studies, runs, benchmark; the 0.383 / 0.617 studies whose
  numbers and figures the docs show included) and the 0.4 / 0.6 switching references. Rerun the same
  day: the three studies at orders 1–12 (ripple errors identical to the published ones) and the plant
  benchmark (exact step order 12 ≈ 210× faster execution than Simscape; SPS ripple now within 0.04 %
  of Simscape), on battery at full CPU speed; docs updated.
  Order choice by operation count instead of execution time (`gssam/tools/gssam_ops.m`: steps 2n² + 12n,
  matrix updates one `expm` of n + 6, counted as MATLAB's), portable between machines; the measured time
  follows it (R² 0.99). New `order_choice` figure: operations per order (steps, matrix updates), error vs
  operations (log–log), gain per Gflop; each order runs once (`timing_runs = 0`). The three studies rerun up to order 45 (errors
  identical to the published ones): suggested boost 36, buck 24, Bidirectional (source on HV) 24.
  Order 0 (averaged model) added to the studies (`run_gssam_study` default orders start at 0); the cost
  of one run is its own figure, `order_cost.png`, and `order_choice.png` keeps the error vs cost and the
  gain per step.
- 2026-12-01: order choice criterion (`gssam_order_gain`: −Δerror/Δexecution time, quadratic
  non-negative fit, figure `order_choice`), 10 timing runs per order (`simulate_gssam` `TimingRuns`),
  duties 0.383 / 0.617 (0.4 / 0.6 zeroed every 5th harmonic), studies of orders 1–45 for the three
  converters; no machine-precision limit up to 45.
- 2026-12-01: gate-driver delay in every plant (Simscape, SPS, GSSAM); step-window ripple metric fixed
  (≈ 195 % was a metric artefact).
- 2026-12-01: diagrams of the accepted changes tidied (`PWM_Shifter` mask icon and description, the
  `gssam_ss` calls documented in the MATLAB Function blocks); the 20 open audit findings (all in
  `generation_system/models/simulacao_gerador.slx`: block names, a line crossing, the description) fixed;
  obsolete Simscape runs deleted from `Matlab/gssam/reference/`.

## Session: 2026-12-05

### Phase 1: Review fixes
- **Status:** complete
- Actions taken:
  - TODO.md replaced by task_plan.md / findings.md / progress.md (references updated)
  - AC sources (Generator, Variac) allowed on either side: `converter_params` (HV= takes them; p.rpm /
    p.variac_ratio from the source side's voltage), docs; model `Logging/Load on HV?` = `ctrl.load_hv`
    (was `hv_side ~= "Source"`: wrong with a source circuit on HV)
  - one list of source circuits, `common/source_circuits.m` (bus_sides, converter_params)
  - CLAUDE.md trimmed (150 -> 63 lines; details are in the READMEs / skill; old text in git history);
    points to the ponytail plugin (AGENTS.md was deleted) and frontend-slides
- Checks: 12 configurations (4 circuits x Simscape / SPS / GSSAM_expint) set the expected side variants
  and load_hv; audit + loop check of the Bidirectional with the generator on HV: 0 new findings;
  model_check healthy; 5 ms GSSAM run with the generator on HV: V_LV 3.8 V, IL 1.2 A per phase
- Files: common/{converter_params,bus_sides,source_circuits}.m, simulink/simulate_converter.m (docs),
  simulink/interleaved_3ph_converter.slx, Matlab/README.md, .claude/skills/conversores-simulink/SKILL.md,
  CLAUDE.md, task_plan.md, findings.md, progress.md; TODO.md removed

### Phase 6: converter_control folder cleanup
- **Status:** complete
- Actions taken:
  - merged `control_test.m`, `compare_current_control.m`, `simulate_controller_casadi.m` into
    `converter_control/current_control_test.m` (settings: test, plant, converters, side circuits,
    operating point, observers, identification, ADC noise, gains; `docs = true` writes the control page
    figures); helpers to `converter_control/tools/` (`current_control_gains`, `current_test_point`,
    `plot_control_results`, new `step_metrics`: plant + controller metrics)
  - `script_converter_control.m` -> `observers/make_observer_dataset.m`, `boost_data.mat` ->
    `observers/data/`; its IL sign was wrong for the Bidirectional with the source on LV
  - docs: READMEs (Matlab, converter_control, observers, gssam), control page
- Checks: short copies (0.06 s, CasADi) of test "Laws" (Boost + Buck, ADC + Kalman) and
  "ModelFreeWindow" (2 windows) run end to end, metrics and figures written; project checks pass
- Error: the README rewrite cut `converter_control/README.md` after the dataset section; restored
  from the staged (index) version (unstaged edits to that part, if any, are lost)

### Phase 7: HTML pages
- **Status:** complete
- Actions taken: shared `docs/style.css` / `docs/site.js` (from the two pages' copies) and a site bar linking
  every page; new project page `docs/index.html`; new `Matlab/observers/docs/index.html` (estimation in the
  controller: methods, identification, the compare_filters study, identification runs; figures from
  `converter_control/results/filters_20261201_162218`) and `experiments.html` (KF/EKF/UKF, WyNDA, MRAC/RLS,
  window filter tests); pointers in CLAUDE.md and the READMEs
- Checks: every local link and anchor of the five pages resolves; three pages rendered in headless Chromium

### Observer experiments without boost_data.mat (user, 2026-12-05)
- `observers/observer_dataset.m` (function) replaces `make_observer_dataset.m` and `data/boost_data.mat`
  (deleted, `data/` off the project path); the 12 scripts call it, take L, R_L, V_D, C from `p`
  (data dictionaries; were 80 mH / 10 kOhm / 12 mF hard-coded) and the duty per sample (was 0.5);
  `ekf_boost_test2`: node-constraint row of H follows the duty
- `step_metrics.m` added to the MATLAB project (was missing; runChecks failed)
- Checks: one Simscape dataset run (50 s); every script runs to the end on it; project checks pass

### Phase 8: control_task as the firmware
- **Status:** complete
- `control_task.m` restructured as `control.c` (+ observer.c, model.c, optim.c, adc/pwm): local functions with
  the C names; `current_control_duty.m` folded in and removed from the project
- Checks: 240 configurations (4 converter setups x 5 modes x 6 observers x ID off/on, dead time on) called
  directly on fixed noisy inputs, all outputs bit-identical before/after; one Simulink closed-loop run
  (GSSAM_expint, Bidirectional, FBLIN + model Kalman + plant ID, 5 ms) compiles and runs; checkcode clean

### Phase 9: filter comparison setup (not run yet)
- GSSAM_expint as default in compare_filters / observer_dataset; current_control_test f_ctrl 2 kHz -> 1 kHz
  (firmware CONTROL_RATE_HZ; control page figures were made at 2 kHz)
- New `common/test_profiles.sldd` + `build_test_profiles.m` (entry duty_steps), `duty_profiles(p, "dictionary")`
- `converter_params(..., V_src=)`; `current_test_point` passes it (its generator rpm / variac ratio were
  computed for 12 V whatever V_LV was)
- compare_filters rewritten: Boost, LV sources DC / Generator (6000 rpm -> 43.9 V) / Variac at the same V_LV,
  R_load 5 Ohm, staircase 0.3-0.7-0.3, filters ADC / Kalman / SG / algebraic / model Kalman (+ plant ID),
  true values from the GSSAM averaged states, per-step metrics
- Checks: dictionary profile, rpm 6000 / variac ratio 0.147 at 43.9 V, current_test_point variac ratio at 24 V;
  checkcode clean; project checks pass. compare_filters itself not run (user)
- Run 2026-12-05 `results/filters_20261205_102842` (73 s): two fixes on the way: t_end on the PWM grid
  (duty change times are T/2 off it), and `simulate_converter` now returns res.adc for GSSAM plants too
  (adc_results; it was only filled for Simscape/SPS). Results and caveats in findings.md
- Second run (user: make the fixes + raise the firmware Kalman's noise): test_profiles ramps (20 ms) and a
  150 ms first level, prof.t_changes / t_ramp; controller_settings KalmanQScale (default 1 = calibration.h),
  ObserverWindow default in time, ModelKalmanQ source noise by source type; compare_filters row
  "Kalman, Q x100"; current_control_test setting kalman_q. Runs: results/filters_20261205_104416 (186 s) and
  current_control_test closed loop x 3 LV sources (5 observers x PI / FBLIN, ~25 min). checkcode clean
  (old unreachable `if docs` warning), project checks pass. README section and findings.md updated
- Variac low-pass 100 Hz row (compare_filters column source, lowpass_fc); rerun offline on the saved samples
  (results/filters_20261205_112052, 14 s)
- Variac reference: y_dc averaged over 1/(6 f) centred (compare_filters adc_run, variac only); variac rerun
  results/filters_20261205_112755 (142 s)
- Low-pass removed (control_task, controller_settings, compare_filters); open-loop rerun with the 7 filters,
  variac scored against y_dc and the 360 Hz average: results/filters_20261205_114101
- observers/docs/index.html: filter study 2026-12-05 (tables DC / generator, variac with both references,
  3 figures in img/), 2026-12-01 study folded in <details>, low-pass out of header / methods, defaults updated
- Firmware-values Kalman row dropped from compare_filters and current_control_test (method kept: it is
  observer.c; Q x100 row stays). Offline rerun on the 114101 samples: results/filters_20261205_121818 (55 s,
  metrics identical). observers/docs filter study: one tab per source (table, note, figure each)
- Closed loop DC (7 observers x PI / FBLIN): done (1392 s); generator and variac runs with 6 observers
- Closed loop generator (12 runs, ~36 min) and variac (12 runs, ~33 min, after a MATLAB restart); MCP calls time
  out at 30 min but MATLAB finishes. observers/docs filter study: top buttons Open loop / Closed loop PI /
  Closed loop FBLIN, each with DC / generator / variac panes (tables from metrics.csv, figures
  img/closed_<law>_<source>.png). Findings in findings.md
- Quadratic ultra-local model: alg_est_coeffs degree d (weighted LS, d = 1 identical to the old formulas),
  controller_settings ObserverOrder, compare_filters / current_control_test column order and row
  "Algebraic, quadratic". DC only: open loop results/filters_20261205_150333 (8 s, offline), closed loop
  results/boost_LV-dc_HV-resistor_20261205_150627 (173 s). checkcode clean (old `if docs` warning)
- alg_est_coeffs: fit in normalised time s = tau/T, weighted LS by QR (the tau^d normal equations warned
  RCOND 1e-17..1e-24 for d >= 3 or long windows); order 1 = old formulas (3e-16), exact on polynomials up to
  d for d <= 4, m <= 25 (4e-14); m = 6 tables of orders 1-3 unchanged. Order / window figure at 100 Hz
  (scratch, not in the repo)
- Window estimators (SG, algebraic linear / quadratic) out of compare_filters and current_control_test (4 filters
  left: ADC, Kalman Q x100, model Kalman +- plant ID); still in controller_settings / control_task and the
  model-free law. converter_control/README: compare_filters row, stale LowPass clause removed
- observers/docs/img: filters_<source>.png and closed_<law>_<source>.png redrawn with the 4 remaining filters, no
  new simulation (open loop: compare_filters offline on filters_20261205_114101/data.mat, metrics identical to
  121818; closed loop: runs.mat of 121631 / 131147 / 141749). Page tables still list SG / algebraic
- FBLIN gains by pole placement always (current_control_gains; zeta sqrt(2)/2, ts 30 ms: the old 100 Hz / 60 deg
  design settled in 27 ms in the linear model) -> Kp_i 266.7, Ki_i 35556 (was 627.7 / 43465); PI keeps the
  frequency response. Fixed generated_dir in current_control_gains (one fileparts short since the move to
  tools/: PolePlacement could not run). Rerun DC, FBLIN, 3 observers: results/boost_LV-dc_HV-resistor_20261205_164357
- Reference prefilter Ki/(Kp s + Ki) (pole on the PI's zero): controller_settings RefPrefilter (ctrl.ref_beta,
  matched pole exp(-Ki/Kp Ts)), control_task IL_ref_f before the error (simulation only, not in control.c),
  current_control_test on for every law but PI. Rerun DC FBLIN 3 observers: results/..._20261205_165718
- FBLIN diagnosis runs (no ADC noise, plant = controller model): Model Kalman 170452, ADC 170538; figure
  fb_exact_vs_linear.png (scratch). Findings in findings.md
- controller_settings MidHold (ctrl.mid_hold, default off; control_task: FBLIN with V_LV, V_HV at mid-hold), simulation
  only. Noiseless exact-model runs: 171302 (Model Kalman), 171338 (ADC); figure fb_midhold.png (scratch)
- MidHold extended to IL (control_task: x + dx/dt Ts/2 for IL, V_LV, V_HV in duty_fb_lin; the error keeps the sample).
  Runs 172041 (Model Kalman), 172116 (ADC); figure fb_midhold_IL.png (scratch)
- FBLIN discrete-time inversion option (DiscreteInversion; control_task fblin_discrete_duty / fblin_predict). Exact
  discrete loop check: 4.4 % / 28 ms (the Pade prediction was right). Runs 173012 (Model Kalman), 173052 (ADC + LoadID)
- Normal case (noise, nominal plant) with DiscreteInversion + LoadID, 3 filters, DC: results/..._20261205_180126
- 2026-12-06: MidHold removed. Discrete inversion is now a mode, controller_settings Mode="FeedbackLinearizationDiscrete"
  (control mode 2 + ctrl.discrete_inv, LoadID on); current_control_gains (pole placement), current_control_test "Laws"
  = PI, FBLIN, FBLIN discrete, model-free (window mf_window). Docs: converter_control/README, control page (section
  "Feedback linearization, discrete-time inversion", Gains updated to pole placement + prefilter, nav, files)
- 2026-12-06: filter study open loop only (user). compare_filters figures: one 3x1 per source and signal (estimates,
  error against y_dc / the variac's 360 Hz average, ramp 0.6 -> 0.7); label "Kalman, Q x100" -> "Kalman" (also in
  current_control_test). Redrawn offline from filters_20261205_114101/data.mat: results/filters_20261206_105423 (metrics
  identical). observers/docs: closed-loop panes, tabs and closed_*.png removed; SG / algebraic rows out of the tables;
  9 figures filters_<source>_<signal>.png. converter_control/README updated
- 2026-12-06: plant identification out of the filter study (user: a separate algorithm, evaluated on its own):
  compare_filters filters = ADC, Kalman, Model Kalman (plant_x column and PlantID removed). Redrawn offline:
  results/filters_20261206_111607 (replaces 105423); observers page tables / figures / text, README updated
- 2026-12-06: ADC sampling study (user: DMA, 4 signals at 20 kHz, pre-filter before the Kalman; no firmware change).
  compare_filters: one run per source with the waveforms over the whole run (LogWindows, 30 pts/period); adc_sample
  builds the samples offline (sensor RC, noise per reading): burst of 4 (firmware) and DMA 20 / 100 kHz per channel of
  IL1..3 + V_HV, reduced by mean / SG / algebraic; R of the filters scaled per sampling; new metric bias; figures
  sampling_<source>_<signal>.png. Run results/filters_20261206_121040 (replaces 111607 on the observers page; tables
  updated, new section "ADC sampling"). converter_control/README, task_plan, findings updated
- 2026-12-06: ADC sampling: V_LV added to the DMA scan (user), rates 20 / 40 / 60 / 100 kHz x (mean, SG) (algebraic
  left out: within 2 % of SG); sampling figures for all 3 signals, line colour by rate / style by reducer. Rebuilt
  offline from 121040's waveforms: results/filters_20261206_124433. Observers page "ADC sampling" rewritten (ESP32
  limits, table, per-source tabs); README, findings updated
- 2026-12-06: ADC sampling: reducer "SG mean" (the fitted line's mean over its window, a*T/2 + b = its centre value =
  the sample mean of its readings); comparison now burst vs DMA 40 / 60 kHz x (mean, SG mean). Rebuilt offline:
  results/filters_20261206_132835 (SG mean = mean within 3 %). Observers page section updated; README, findings
- 2026-12-07: ADC sampling: only the DMA block mean kept (user: the average is what is wanted; SG, SG mean, algebraic
  reducers removed from compare_filters / adc_sample); samplings = 1 kHz burst, DMA 40 / 60 kHz mean; one figure per
  source and signal with every filter on burst (solid) and DMA 40 kHz mean (dashed); sampling_* figures removed.
  Rebuilt offline from 121040's waveforms: results/filters_20261207_150544. Observers page figures, section and table
  updated; README, task_plan, findings
- 2026-12-07: observers page: 6 cases (ADC / Kalman / model Kalman x burst / DMA 40 kHz mean) in each source table;
  figures per sampling (filters_<source>_<signal>_burst|dma.png) chosen by a switch (new .switch in docs/site.js,
  docs/style.css: swaps img[data-src] in its section); variac figures against the 360 Hz average only. compare_filters
  samplings = burst, DMA 40 kHz mean (60 kHz dropped); two-line figure titles. Offline rerun:
  results/filters_20261207_151610. README updated
- 2026-12-07: compare_filters setting f_ctrl (default 1 kHz; results folder suffix _<f>kHz); burst label "burst".
  2 kHz run (3 new simulations): results/filters_20261207_152234_2kHz. Better estimates everywhere except the variac
  model Kalman (load ID converges to a constant-current load). Findings entry; observers page not changed
- 2026-12-07: observers page: control-rate switch 1 / 2 kHz (tables per rate, figures filters_<source>_<signal>_<sampling>_<rate>.png)
  besides the sampling switch; docs/site.js switches generalized (data-key / data-value, {key} in img data-src,
  data-show). 1.8 kHz test dropped (user; f_ctrl must divide f_sw in the model). Untested in a browser (findings)
- 2026-12-07: filter study at 4 and 5 kHz (6 new simulations): results/filters_20261207_154620_4kHz, _155158_5kHz;
  observers page rate switch 1 / 2 / 4 / 5 kHz (tables, 72 figures), summary in the intro. Findings entry
- 2026-12-07: rectifier average model (user): generation_system/models/rectifier_test.slx (side_circuit + C_LV + current-source
  load profile), generation_system/scripts/rectifier_average_model.m (generator 6000 rpm and variac, 0-40 A staircase;
  continuous-conduction, resistive and ideal-source peak-charging models, ripple formulas, dynamics):
  results/rectifier_20261207_190908. ac_source_values moved to common/. READMEs, findings, task_plan
- 2026-12-07: CasADi plant without source L (variac): ideal-source peak-charging curve (common/rectifier_peak_ideal.m, shared with
  rectifier_average_model); V_LV 42.48 vs GSSAM 42.44 (was 43.22). Generation system page Matlab/generation_system/docs/index.html
  (site bar of every page, card on the project page). Night-mode button on every page (site.js adds it to the site bar;
  style.css data-theme, system theme by default). READMEs, CLAUDE.md page list, findings, task_plan
- 2026-12-07: rectifier study staircase 0-180 A in 20 steps (user): rectifier_peak_ideal generalized (envelope following, continuous
  conduction, R drop; CasADi table updated: V_LV 42.49 vs 42.44); generator collapses near 95-108 A (I_sc speed-independent).
  results/rectifier_20261207_193452; generation page, README, findings
- 2026-12-07: generator EMF fix from the 2023 test report (K_e phase RMS; line-line sqrt(3) K_e N): ac_source_values, converter_params,
  compare_filters / rectifier_average_model now set V_LV = 43.9 V (generator 3464 rpm). Rectifier study rerun
  (results/rectifier_20261207_204023); power capability 3.1 / 5.6 / 8.0 kW at 3464 / 6000 / 8400 rpm (diode bridge); 11 kW needs an
  active rectifier. Generation page (generator data, power sections), observers page note, READMEs, findings, task_plan
- 2026-12-07: generator rectifier study rerun alone after the EMF fix (results/rectifier_20261207_204938, same numbers as 204023);
  generator figure regenerated. Generator test report documented: generation page "Generator data" (link to the PDF, tests,
  k / r / Ls with their conditions, Ls ~60 uH at 45-70 A), project page Documentação row, README, findings (placeholder list),
  English comments in dados_conversor / script_motor_gerador_tensao. Filter-study and control generator reruns not started (user)
- 2026-12-07: rectifier study over generator speeds (user): rectifier_average_model runs the generator at 1800 / 3464 / 6000 / 8400 rpm
  and the variac apart; power tile in every figure, rectifier_generator_summary.png (V(I), P(I) per speed); metrics.csv gains rpm, f,
  P_sim, P_cc. results/rectifier_20261207_205650. Generation page reorganized: generator data, generator model (speed switch,
  tables, figures), power, then the variac section (ideal-source model). README
- 2026-12-07: filter study's generator cases rerun after the EMF fix (user), generator only at 1 / 2 / 4 / 5 kHz
  (converter_control/results/filters_gen_20261207_220305_1kHz ... _221036_5kHz; scratch copies of compare_filters with
  sources = "Generator"); observers page: generator tables (4 rates), 24 figures, captions 3464 rpm, intro tag. Same ranking,
  steps up to ~25 % larger. Current-control generator tests not rerun (on hold)
- 2026-12-07: rectifier model in the model-based Kalman (user): controller_settings ModelKalmanSource "RandomWalk" (default) |
  "Rectifier" (generator on LV: states i_g, V0; EKF on R_eq(V0)), control_task mkf_update; compare_filters filter
  "Model Kalman + rectifier" (generator only). Offline on the filters_gen runs: results/filters_genrect_20261207_* (1/2/4/5 kHz).
  Observers page generator tables (4th filter), figures, callout; converter_control README, findings (untested: Simulink block,
  closed loop)
- 2026-12-07: variac source model in the model-based Kalman (user: mean curve): ModelKalmanSource="Rectifier" also for the variac
  (state A; I_g from the normalized peak-charging curve, control_task var_curve; 360 Hz ripple in the V_LV and current measurement
  noise). Offline on the variac runs: results/filters_varrect_20261207_230045_1kHz ... _230152_5kHz. Observers page variac tables
  (4th filter), figures, callout; converter_control README, findings (IL bias from the load identification)
- 2026-12-07: observers page: model-based Kalman equations (state, averaged model, generator / variac source models,
  expm discretization, predict / update, measurement noise, start), section #mkf (user)
- 2026-12-07: smaller current-ripple weight for the variac source model (user): controller_settings ModelKalmanCurrentRipple
  (default 1), compare_filters column ripple_I; sweep offline at 1 / 2 / 4 / 5 kHz, results/filters_varripple_20261207_*;
  observers page callout + table, converter_control README, findings
- 2026-12-07: Kalman load identification (user): controller_settings LoadIdMethod "Adam" (default) | "Kalman" (LoadIdKalmanQ,
  LoadIdKalmanR 10 A), control_task load_id_update; compare_filters column load_id. Offline at 1 / 2 / 4 / 5 kHz, DC / variac /
  generator: results/filters_loadkf_20261207_* (R 1), filters_loadkfr_20261207_* (R 3, 10). Observers page (identification card:
  method, equations, results callout), converter_control README, findings
- 2026-12-08: observers page "Best options" (user): summary (best option per source and rate, lowest IL1 step error) and
  scorecard per rate (every option x source x metric, coloured by ratio to the column's best), generated by
  converter_control/tools/filter_scorecard.m from results/filters_all_{dv,gen}_* (compare_filters now runs 6 options: + load KF,
  + rectifier, both; ripple_I column removed; ripple-scale callout removed from the page). Shared style.css: summary/scorecard
  classes, .muted, grid card gap, wide display equations scroll
- 2026-12-08: filter chosen (user): model-based Kalman + Kalman load ID, + rectifier model with the variac; task_plan
  (next step, decision), observers page callout
- 2026-12-08: defaults switched to the chosen filter (user): controller_settings ObserverMethod "ModelKalman", LoadIdMethod
  "Kalman", ModelKalmanSource "Auto" (new: "Rectifier" with a variac on LV, else "RandomWalk"); Observer flag still off by default.
  Checked per source (DC, generator, variac on LV and on HV); Simulink block compiles and runs (5 ms, variac and DC). Docs: README,
  observers page (Methods table, chosen callout), findings (untested)
