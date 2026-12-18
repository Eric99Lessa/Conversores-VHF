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
- 2026-12-08: closed loop with the default observer (user): current_control_test, Boost, generator and variac on LV, 1 kHz,
  4 laws x (ADC samples, model Kalman + Kalman load ID): results/boost_LV-{generator,variac}_HV-resistor_20261208_*;
  control page Tests: new generator pane, variac pane rewritten (law tabs with both observers, metrics tables), old variac
  model-free study kept (2 kHz); findings
- 2026-12-08: model-free law always on the raw ADC samples (user): controller_settings, current_control_test
- 2026-12-08: GSSAM sensors filter y (ripple) instead of y_dc (user): GSSAM meas single row, solver base step T/30 for the
  exact step (state at T/3, open-loop averages identical), sensor_spp_gssam removed; gssam README / page
- 2026-12-08: DMA sampling option and block algebraic estimator (user): p.adc_mode / p.f_dma, sensor_noise "ADC sampling"
  variant (Burst | DMA scan), ObserverMethod "BlockAlgebraic", control_task blocks, res.adc.block, current_control_test
  adc_mode; short checks only (findings, Untested); observers page, converter_control README
- 2026-12-08: closed loop burst vs DMA, generator and variac, 1 kHz (user): 4 sets (burst: ADC, model Kalman; DMA: block
  mean, model Kalman, block algebraic): results/boost_LV-{generator,variac}_HV-resistor_20261208_{085354,104831,111445,113240};
  current_control_test names DMA figures {src}_dma_*; control page generator / variac panes rebuilt (both samplings,
  bus voltages under a fold, one table each); stale *_ModelFree_model_kalman_* figures removed; findings
- 2026-12-08: pages remake started (user): home page `docs/index.html` rewritten bilingual (EN / PT-BR button, browser's
  language by default), wide layout with side contents, platform photo with numbered labels + IGBT module
  (`docs/img/platform.jpg`, `igbt_module.jpg`, cropped from `Documentação/`), one-leg and interleaving derivations,
  interactive interleaving plot, loop map; `site.js` (language, loaded in <head>, DOM parts on ready, TOC highlight) and
  `style.css` (new blocks; old pages unchanged, checked in headless Chrome)
- 2026-12-08: GSSAM page remade in the new style (user): `Matlab/gssam/docs/index.html` bilingual, wide, side contents;
  interactive Fourier-truncation plot (checked: truncating the triangle gives the study's I_L ripple errors 28.9 / 5.73 /
  2.17 / 0.76 / 0.40 / 0.26 / 0.10 / 0.041 %); derivations of U_k and |U_k|, harmonic-balance rules, exact step (Van Loan,
  matches simulate_converter's expm), order cost; same numbers and figures as before, dated history in folds;
  `style.css`: folds, accent links, TOC sub-entries
- 2026-12-08: GSSAM page: References section (Azer & Emadi, Sanders et al., Van Loan, Higham, Harimon) with inline citations at the steps that use them (user)
- 2026-12-08: project page Study pages as an SVG block diagram with symbols (user): reference i_L* or d* (dashed open-loop d* to the plant), ESP32 boundary (sum, control law, estimation x̂), plant (GSSAM), source above, load, sensors + ADC feedback; blocks link to the pages; style.css .loopsvg (old .bd removed)
- 2026-12-08: project page diagram: plant drawn as the circuit (LV cap, 3 inductors, 3 IGBT legs, HV cap; from Imagens/Imagens/esquematico_boost.jpeg), label 'plant' without GSSAM; source as AC | diode | capacitor ladder (user)
- 2026-12-08: project page diagram: Load links to a new empty page Matlab/observers/docs/load_id.html (added to the MATLAB project, runChecks passes); Sensors + ADC renamed Signal conditioning, links to a new empty page docs/signal_conditioning.html; 'ESP32 · 1 kHz' and '+ experiments' removed (user)
- 2026-12-08: project page diagram: source drawn as the real circuit: three-phase AC -> six-diode bridge -> bus capacitor (user); HV rail stub left of the first leg removed; lower IGBT emitters joined to the ground rail
- 2026-12-08: Generation system page remade in the new style (user): bilingual, wide, side contents; circuit drawing; derivations of the six-pulse average, the commutation overlap (R_eq, I_sc/2 limit), the L-C ripple and peak charging; interactive V(I) / P(I) plot of the continuous-conduction model with the simulated points; same numbers, tables and figures; references (Mohan et al., Sebastian et al., test report)
- 2026-12-08: rectifier datasheet's threshold voltage / slope resistance documented (user): generation page fold 'Diode model' (simulation 0.965 V / 3.3 mOhm vs datasheet 0.79 V with 3.3 mOhm p. 3 or 4.5 mOhm p. 2), findings 10b, task_plan #24 (code change pending)
- 2026-12-08: Current control page remade in the new style (user): bilingual, wide, side contents; derivations of the leg model (switch node per converter -> di/dt = a + b d), PI, feedback linearization, discrete inversion, model-free, pole-placement gains (Kp = 8/ts, Ki = 16/(zeta ts)^2, prefilter, 4.3 %) with an interactive step response; all tests, tables and figures kept (figures two per row); references (Slotine & Li, Fliess & Join); style.css: math in table headers keeps its case
- 2026-12-08: Estimation page remade in the new style (user): bilingual, wide, side contents; derivations of the Kalman filter (gain from min tr P), the per-signal constant-velocity filter (firmware) with an interactive noisy-ramp plot (checked: firmware Q lags ~4 ms, x100 ~1 ms, as the study), the model-based filter (state, averaged converter, generator EKF, variac curve, sensor states, Van Loan discretization, measurement noise), window estimators (Savitzky-Golay line fit, algebraic, block algebraic) and identification (regressions, Adam with AdaBelief-form second moment, Kalman load ID); methods table short with links to the steps; all results, tables and figures kept (figures two per row); generated scorecard block left in English (filter_scorecard.m writes it); references (Kalman, Simon, Van Loan, Savitzky-Golay, Mboup et al., Kingma & Ba, Zhuang et al.)
- 2026-12-08: Observer experiments page remade in the new style (user): bilingual, wide, side contents; the idea of each experiment derived from its code (KF / EKF / UKF sigma points, WyNDA as x[k+1] = x[k] + Psi theta with its predict / update, RLS with forgetting in information and P form, MRAC); script tables kept; references (Julier & Uhlmann, Ljung & Soderstrom, Ioannou & Sun). Its site-bar link removed from the other seven pages for now (user); it keeps its own.
- 2026-12-08: Load identification page written in the new style (user): bilingual, wide, side contents; the loads (resistor, ZIP law) and the tangent line the identification fits (ZIP 1/3 each: G = 0, IDC = P0/V0), why one point does not fix the line, the load current from the capacitor balance (HV / LV) and why it is noisy, Adam on two weighted rows (firmware), Kalman on the first row (default) and why the separation works; interactive Kalman load ID with the code's Q, R and start (resistor / ZIP, voltage steps, noise; shows the slow convergence); Kalman vs Adam results, the ~7 % low load current and the variac constant-current case as open questions; linked from the estimation page section 5
- 2026-12-08: site bar: 'Load identification' link on every page, after Estimation in the controller (user)
- 2026-12-08: site bar order GSSAM, Observers, Current Control Laws, Generation Subsystem, Load Identification (user); pages renamed: Estimation in the controller -> Observers, Converter current control -> Current Control Laws, Generation system -> Generation Subsystem (titles, headings, footers, project diagram)
- 2026-12-08: docs/README.md: how the HTML pages are made (page list and site-bar order, skeleton, bilingual rules, derivations, results / tabs / figures, interactive plots, generated blocks, headless-Chrome checks, keeping pages current); pointers in CLAUDE.md (page list with the new names), Matlab/README.md, Matlab/observers/README.md (user)
- 2026-12-08: observer study remake planned (user): cases generator + variac, burst / DMA mean, 1 / 2 kHz, ADC / KF / KF + load ID / KF + source model + load ID, values and derivatives (task_plan Phase 11, findings 'Observer study remake: cases'); DC closed-loop check dropped
- 2026-12-08: KF load-current options (user): controller_settings ModelKalmanLoad "RandomWalk" (load current a KF state, option 2) and "Balance" (capacitor balance of the measurements as a known input, option 1; on the KF's own estimates it diverged); compare_filters remade (generator + variac, 1 / 2 kHz, burst / DMA mean aligned with the model, 5 filters, value + derivative metrics, I_load signal, load_current_*.png)
- 2026-12-08: simulate_converter: reload the model when the AC source's impedance option changes (variac <-> generator in one session failed to compile, G_parasitic; user)
- 2026-12-08: load-current figure redrawn (user): option 1 (balance, blue, behind) vs option 2 (KF state, orange), MATLAB default colors, 1 kHz burst only (filters_20261208_174842/load_current_r1kHz_burst.png); compare_filters draws it this way
- 2026-12-08: option 2 process noise sweep, generator (user): q = 0.3-300 A/sqrt(s), q = 3 kept (minimum ramp error); ramp error is a duty-rate model mismatch, not lag (findings); compare_filters: filters.load_q column; duty alignment checked and left as it was
- 2026-12-08: compare_filters plots (user): KF + balance only in load_current_*; MATLAB default color order in turn for the plotted series, black for references; figures invisible
- 2026-12-08: observer study final run results/filters_20261208_185028 (data.mat moved in; the intermediate folders 174842 / 184117 / 174457 / 184546 / 184744 removed). Derivative reference fixed: period average first, then the centred difference over one control period (period_derivative; the exact identity (x(t+T/2)-x(t-T/2))/T cancelled on the ripple, -1500 vs +700 A/s); legends 'northwest' (11.7, 11.8)
- 2026-12-08: filter_scorecard rewritten for the remade study (one folder, f_ctrl_kHz / quantity columns, generator + variac, derivative-noise columns, baseline = ADC burst) (11.9). Observers page: new Best options (choice pending callout) and Observer study (case matrix, derivative reference derived, load current option 1 vs 2, value + derivative tables per source / rate, rate / sampling / values-derivatives switches, 68 figures obs_* in docs/img); step 9 ModelKalmanLoad in the model-based filter section; methods row; hero numbers; old study in the #oldstudy fold (11.10). Checked in headless Chrome EN light / PT dark (2 kHz study tables and the generator derivative figures not opened)
- 2026-12-08: DMA block fit (user): controller_settings AdcBlockFit "Mean" (default) | "SavitzkyGolay" | "Algebraic" + AdcBlockOrder 1 / 2 (each channel's block fitted and evaluated at the control instant; the KF's measurement noise var*sum(c.^2)); compare_filters' adc_sample / filter_metrics moved to tools/filter_adc_sample.m / tools/filter_metrics.m (DMA reduction through controller_settings); compare_dma_fits.m (generator, KF + load ID, offline on filters_20261208_185028/data.mat): results/dma_fits_20261208_224950. Coefficients checked exact on a ramp / parabola at the control instant
- 2026-12-08: metric ise_norm = (1/T) integral of e^2 over the whole run (start-up included) and rms_run = its root (user), in compare_dma_fits and compare_filters (compare_filters not rerun: results/filters_20261208_185028 has no such column); compare_dma_fits rerun: results/dma_fits_20261208_225555 (supersedes dma_fits_20261208_224950)
- 2026-12-08: compare_dma_noise.m (user): burst vs DMA mean / SG linear / SG quadratic, generator, KF + load ID, 1 kHz, ADC noise 3 / 12 / 24 counts x 5 seeds (filter_adc_sample gets a seed argument): results/dma_noise_20261208_230608
- 2026-12-08: DMA fits dropped (user: 2 readings per PWM period at fixed phases, not representative enough to fit the block): controller_settings AdcBlockFit / AdcBlockOrder removed (back to the block mean; BlockAlgebraic unchanged), compare_dma_fits.m deleted and removed from the project, filter_adc_sample back to the mean (seed argument kept); compare_dma_noise rerun with burst vs DMA mean: results/dma_noise_20261208_231241
- 2026-12-08: observer study rerun offline with ise_norm / rms_run (results/filters_20261208_231744, data.mat copied; other metrics identical to 185028); filter_scorecard: KF + balance left out, switch "Winner by" (IL1 step error | IL1 sqrt(ISE/T) | V_HV sqrt(ISE/T)), sqrt(ISE/T) columns; observers page: study tables with the sqrt(ISE/T) columns, metric derived, #adcnoise subsection (compare_dma_noise figure and table, fold on the dropped DMA fits), folder references; converter_control README rows. Checked in headless Chrome (EN light / dark, PT dark; 2 kHz scorecard and the V_HV criterion not opened)
- 2026-12-08: observer chosen (user): KF + source model + load ID for every AC source; controller_settings ModelKalmanSource "Auto" = the rectifier model with a generator or variac on LV (was variac only), random walk with DC; burst vs DMA mean after the bench noise. Observers page callout "Chosen", methods row; control page note (its generator runs used the random walk, not redone). results/filters_20261208_185028 deleted (superseded by 231744; compare_dma_noise reads 231744)
- 2026-12-09: 11.15 closed loop with the chosen observer (user: rerun the controllers): current_control_test generator and variac, burst and DMA (4 runs, the 2026-12-08 settings), docs figures regenerated, control page tables / text / run folders updated (generator: FL overshoot 27 -> 23 %, discrete 22 -> 19 % with burst; variac identical).
- 2026-12-09: model-free (user): current_control_test keep-mask bug fixed (one observer row); window as time (ModelFreeWindow default round(25 ms/T_ctrl), mf_window[s]); ModelFree test DC (results/..._052924) and window sweep DC 1 kHz (results/..._054914), plots only; docs page not updated (user).
- 2026-12-09: model-free prefilter-off sweep DC 1 kHz (results/..._055711), plots only.
- 2026-12-09: model-free F_hat vs true F, DC 1 kHz, windows 2 / 50 (plots only).
- 2026-12-09: model-free window 10 ms default, ModelFreeF Linear variant (controller_settings, modelFreeEstimatorCoeffs, current_control_test ModelFree test: 6 laws); DC run results/..._061033, plots only.
- 2026-12-09: current_control_test mf_sweep_f (F constant vs linear sweep); DC 1 kHz sweep results/..._061943, plots only.
- 2026-12-09: model-free F linear evaluated at 1 T / 1.5 T after the newest sample tried and dropped (user: the default 0.5 T, the middle of the hold the duty acts over, is what was meant); option and run removed; mf_windows now up to 24 ms.
- 2026-12-09: model-free "Block" estimator (user: F between duty updates, all samples under one duty): controller_settings ModelFreeEstimator "Block" (DMA only; mf_block, mf_blk_c_der: algebraic derivative of each phase's DMA block, degree 1 / 2 with ModelFreeF), control_task model_free_estimate; DC 1 kHz DMA run FL vs MF SG 2 periods vs MF block (F constant / linear): results/boost_LV-dc_HV-resistor_20261209_091645, plots only.
- 2026-12-09: model-free with the DMA (user: the window is the DMA block, not 2 control periods of block means): controller_settings uses the block of the last period whenever p.adc_mode = "DMA" ("Block" value removed; ModelFreeWindow / ModelFreeEstimator for burst only). In results/..._091645 the "MF SG window 2 periods" DMA rows are that misconception; the block rows are what DMA now runs.
- 2026-12-09: DMA rerun with the fix (user: FL vs MF only): FL vs MF DMA block F constant / F linear, DC 1 kHz: results/boost_LV-dc_HV-resistor_20261209_094543 (identical to the block rows of 091645, which was deleted: it held the invalid 2-period DMA runs), plots only.
- 2026-12-09: expected FL response in the figures (user): tools/expected_current.m (Ki/(s^2+Kp s+Ki) on the reference; checked 11.4 ms rise, 4.3 % overshoot), plot_control_results Expected=[Kp Ki], current_control_test plot_comparison and every plot call (black dotted); README rows; DMA figures of results/..._094543 regenerated.
- 2026-12-09: model-free alpha from the observer (user): controller_settings ModelFreeAlphaObserver (observer runs in ModelFree mode, mf_alpha_obs: its V_HV for alpha only; F and the current error on the raw samples, control_task IL_ctrl); DMA DC 1 kHz, Model Kalman: FL (KF) vs MF block F constant / linear with alpha from the KF: results/boost_LV-dc_HV-resistor_20261209_103006, plots only.
- 2026-12-09: comparison figures always show the designed FL response (user): plot_control_results takes the gains from the first FL / model-free run (res.ctrl) when Expected is not given; README row. Regenerated from runs.mat: control page docs/img generator / generator_dma / variac / variac_dma _compare_*.png (+ current.png / voltage.png of their result folders) and results/..._103006. Not regenerated: dc_compare_* (its 2026-12-03 run folder is gone) and the model-free figures of the page (model-free docs on hold).
- 2026-12-09: model-free DMA only (user): burst windows dropped (controller_settings: ModelFreeEstimator / ModelFreeWindow / ModelFreeAlphaObserver removed, ModelFree errors without the DMA; control_task: il_win / u_win -> u_prev, model_free_estimate on the block only, raw IL for MF, observer's V_HV for alpha; modelFreeEstimatorCoeffs back to the committed version, used by script_modelFree only). current_control_test: observers default Model Kalman (PI / FL never on the raw ADC), Laws test adds MF only with the DMA, ModelFree test DMA only (FL, MF F constant alpha measured / fixed, F linear), ModelFreeWindow test and plot_window_sweep removed, plot_comparison figures invisible. Legends: one per figure, outside on the right (tiledlayout east tile; duty axes without legend, same colors). README rows. Check run: ModelFree test DMA DC results/boost_LV-dc_HV-resistor_20261209_112511 (FL and MF alpha measured identical to ..._103006).
- 2026-12-09: ModelFree test without the alpha-fixed run (user): FL, MF F constant, MF F linear; modelfree_alpha figure removed; README; figures of results/..._112511 redrawn without that run (its runs.mat keeps all four).
- 2026-12-09: Controller `ctrl` parameter tunable (interleaved_3ph_converter, Control logic; simulate_converter passes ctrl without its text fields): later runs compile in ~1 s instead of ~130-190 s (findings: Simulation time). Audit: loops pass; one pre-existing crossing (Plant/GSSAM).
- 2026-12-09: Fast Restart tested (not adopted: < 1 s/run gain, Burst/DMA switch errors, changed `p` silently ignored) and a MATLAB restart (build not kept: first run 108 s, then ~1 s). findings: Simulation time.
- 2026-12-09: conversores-simulink skill: "Compile time" section (ctrl tunable, build lost on restart, Fast Restart / model reference not used, why).
- 2026-12-09: control page tests remade (user): current_control_test runs every source x (PI, FL, FL discrete) x (burst, DMA) + MF F constant / linear (DMA), t_end 100 ms; "ModelFree" test merged in; rms_design_A metric; best run of each method per metric (best.csv, rank_by); figures per method and per best set (plot_control_results PlantAverage: plant averages, variac 360 Hz); docs/tests_data.js (tools/write_tests_data.m, added to the project). Control page: Tests section = source / method switches + sortable metrics table (Comparison follows the sorted column), results callout; section 5 (model-free) rewritten for the DMA block estimator; 96 old figures deleted (and removed from the project). Run results/..._20261209_124328. Checked in headless Chrome (EN light DC/PI; PT dark variac/Comparison sorted by overshoot). New open item #25 (burst FL start).
- 2026-12-09: FL gains without zero cancellation (user): current_control_test no_prefilter (FL, FL discrete, MF also with RefPrefilter off, same gains), expected_current(..., false) (zero kept) gray dotted in the figures, plot_control_results: a no-prefilter run dashed in its sibling's color; 42 runs results/..._20261209_131222 (14.7 min), page figures / tests_data.js regenerated; control page: tests intro, gains step 7 (both designs, 20.7 % overshoot), results callout; README; findings. Checked in headless Chrome (EN light generator / FL).
- 2026-12-09: control page tests plot made interactive (user: figures too dense; chose the interactive overlay): canvas plot in the Tests section (signal current / V_HV / V_LV / duty, table checkboxes pick the runs, source / method set the default pick, Comparison = best of each method by the sorted column, hover values, drag zoom, no-prefilter runs dashed in the sibling's color, MATLAB default colors); tools/write_tests_data writes the series (0.1 ms, plant averages via new tools/plant_average.m, also used by plot_control_results); current_control_test: figures only in the results folder, docs = true writes docs/tests_data.js (727 kB); the 62 method / best PNGs removed from docs/img and the project; README. Checked in headless Chrome (EN light DC / FL with hover; PT dark variac / Comparison / duty).
- 2026-12-09: control page tests: Sampling switch Both / Burst / DMA (user) filters the default runs of each method and the Comparison's best (computed in the page from the metrics, within the sampling chosen; the ★ follow it); text EN / PT. Checked in headless Chrome (DC FL Burst, variac Comparison DMA).
- 2026-12-09: control page tests: the Sampling switch replaced (user) by a method button 'Best of each controller': the best run of each control law (PI, FL, FL discrete, MF F constant, MF F linear; over sampling and prefilter) by the sorted column; text EN / PT. Checked in headless Chrome (generator).
- 2026-12-09: Sampling switch back (user: not to be removed), next to 'Best of each controller'; it filters every Method view. Checked in headless Chrome (DC, best of each controller, DMA).
- 2026-12-09: 'Best of each controller' regrouped (user: FL / FL discrete and MF F constant / F linear are the same controller): groups = method x gain design (PI; FL, MF with and without the prefilter). Checked in headless Chrome (DC).
- 2026-12-09: control page table shows only the chosen method's rows (Best of each controller: its picks; Comparison: all 14) (user). Checked with headless Chrome DOM dumps (DC: PI 2, best of each controller 5, Comparison 14).
- 2026-12-09: Sampling also filters the table rows (user). Checked (DC DOM dumps: Comparison DMA 9, FL Burst 4, Comparison Both 14).
- 2026-12-09: audit crossings fixed (user): sensor_noise DMA (sources level with the DMA scan ports), interleaved_3ph_converter Plant/GSSAM (inputs bus to GSSAM meas routed below), rectifier_test (I_bridge over the top; Load current rotated, V_dc sensor orientation right, I_load profile / PS between C_bus and the load: layout only). New audit rule 'diagonal' (user; audit_simulink_model, skill, simulink_audit README); its findings fixed: sensor_noise RC feedback jogs and outports level with ADC sampling, side_circuit Bus port, half_bridge_3ph_sps Gotos, rectifier_test. Boost 5 ms SPS and GSSAM (PI, DMA) runs identical before / after.

- 2026-12-09: control tests (code only, not rerun; user): open-loop start (controller_settings OpenLoopStart: control_task holds d_cmd, observer running, law tracking, until the reference first changes, then closes bumpless; step start = plant mean current over the last 5 ms before the switch); generator never below p.rpm_min = 1800 rpm (engine idle: V_src raised to ~21.9 V; test sizes V_HV for the same 2.5 ohm equivalent, d0 0.58 -> 0.433 for the same start current); page switch y_avg / y (band min..max of the true signal per 0.1 ms; plant_average envelope, write_tests_data *_lo / *_hi). Check (generator, PI, burst, 30 ms): duty 0.4329 until 20 ms then closes; plant IL still settling in open loop (2.1 A at 1 ms -> 7.45 A at 19 ms: the no-load start state, the open AC-start item).
- 2026-12-09: generator test speed 3000 rpm (user; rpm_gen in current_control_test, 37.8 V no-load). Full rerun (results/..._20261209_161558, docs = true): first run broke FL discrete with the generator (the discrete inversion ran on the preloaded integrator during the open loop: duty jumped to 0 / 0.52 at the switch); fixed (skipped while open), rerun. Page summary rewritten; ripple bands alpha 0.18. Pages published as the private artifact 'Conversores pages' (https://claude.ai/artifact/LRAV3funWTunKpamtk5YRu, all docs pages, repo paths).

## 2026-12-09 – AC-source loaded start, shared 32.5 V operating point

- `simulate_converter`: `p.V_src_start` (start of the source bus and GSSAM state); `tools/loaded_start.m` (open-loop
  pre-runs, project file added).
- `current_control_test`: every source at the generator's loaded LV voltage (V_op 32.5 V, d0 0.309, variac 0.115,
  V_HV 60.4 V), AC sources started loaded; `only_runs` subset option. Minimal run (user: FL discrete (burst) per source):
  results/boost_LV-dc_HV-resistor+boost_LV-generator_HV-resistor+boost_LV-variac_HV-resistor_20261209_173950.
  Page data not regenerated (still the 16:15 run). Details: findings.md.
- 2026-12-09: variac impedance placeholders R 20 mOhm, L 30 uH (user; variac.sldd and the builder), controller variac
  model with R (L left out), CasADi variac kept on the peak model; check run FL discrete (burst) variac
  (results/boost_LV-variac_HV-resistor_20261209_181328). New BENCH_MEASUREMENTS.md (pending bench values, how to measure).
- 2026-12-09: AC source started from the pre-run's Simscape operating point (user: option 2): `loaded_start` runs whole AC
  periods and returns `p.src_op`; `simulate_converter` option SourceOperatingPoint (res.src_op) and `p.src_op` applied at
  the source's path (GSSAM, Simscape plant; SPS ignored); `current_control_test` carries it per source. Check: FL discrete
  (burst), generator only (results/boost_LV-generator_HV-resistor_20261209_183359): start dip gone (8.67-8.69 A from
  t = 0), pre-step error 0.78 -> 0.05 A, closed loop unchanged; variac pre-run checked. Details: findings.md.
- 2026-12-09: full control rerun at the shared 32.5 V point with the AC sources started from their pre-run state (user;
  results/..._20261209_185307, docs = true, 16 min). Control page: test description (shared point, loaded start, variac
  placeholders), stat card, results summary rewritten; observers and generation pages + generation README note the variac
  placeholders (their results: ideal variac). Checked in headless Chrome (EN light DC, PT dark variac). Artifact 'Conversores
  pages' republished (4 files). Found: MF F linear runs away with the variac (findings.md).
- 2026-12-09: control page, PI section (user): gain-design equations added (small-signal plant, sensor RC + ZOH
  discretization, Tustin PI on the unit circle, crossover conditions -> Kp, Ki, PM; numbers at the DC test point: |G| 513 A,
  angle -2.9 deg, PM 89 deg, Kp 6.8e-5, Ki 1.27, max |z| 0.963), plant response table (1-500 Hz), how to choose f_c and the PI
  phase; 'Why the PI is slow' rewritten (low-frequency loop gain, PI zero ~3 kHz). Checked in headless Chrome; artifact
  republished.
- 2026-12-09: PI sweep fc x pi_phase (user): linear (81 designs) + GSSAM DC burst (8 candidates). Best 180-200 Hz with
  pi_phase -60/-50: settling 62-63 ms (now: not within 100 ms), error at 70 ms 0.26-0.30 A (0.74); slow pole fixed by the
  plant's 10.5 Hz zero. Defaults not changed (findings.md).
- 2026-12-09: current_control_test: every source's gains (PI frequency response, FL pole placement) from the DC source's
  point (user: one design); README. Not rerun (the per-source PI gains differed < 0.4 %). Robustness of the PI candidates
  (DC, linear): Ms 1.77 / 1.80 / 1.84, delay margin 2.48 / 0.84 / 0.73 ms, |T(360 Hz)| 0.11 / 0.52 / 0.77 for 100/-88,
  180/-60, 200/-50.
- 2026-12-09: PI default 180 Hz / -60 deg (user), full rerun with the 3 sources (results/..._20261209_195901, docs = true,
  14 min). Control page: PI numbers (step 7), sweep tables up to 180 Hz (linear PM x settling, GSSAM candidates), 'Why the PI
  is slow', gains section, results summary. Checked in headless Chrome (EN light, PT dark).
- 2026-12-09: current_control_test: `only_runs` also takes methods ("PI"); `merge_from` ("latest" default) puts the runs made
  in place of their namesakes from an earlier results folder (merge_runs), so one law's rerun updates best sets, figures
  and the page data. Check: PI only (8.3 min vs 14.4) merged with ..._195901: metrics.csv, best.csv and tests_data.js
  byte-identical to the full run. New `pi_design_sweep.m` (the sweep as a project script: linear + GSSAM candidates up to
  180 Hz, results/pi_sweep_20261209_202601) and its figure on the control page (#pi, docs/img/pi_sweep.png). README.
- 2026-12-09: MF worse since the 32.5 V point (user): gains unchanged; check 1 (old 12 V point, today's code)
  reproduces the 16:15 numbers exactly -> the operating point is the cause; check 2 (linear sampled loop) shows the
  gains give 4.5 % overshoot -> MF's excess comes from its F estimate / inversion (findings.md). No code changed.
- 2026-12-09: `ModelFreeF="Model"` (diagnostic, user): MF with the model's F. Boost DC at 32.5 V and 12 V: MF F model
  = FL (continuous) within 2 points of overshoot; the DMA-block estimate adds +6 ms rise / +6-8 points overshoot / 0.35 A
  phase spread (F constant), 2 A phase spread (F linear). Remaining overshoot: the continuous inversion (FL discrete
  8-14 %). README, findings.md. Defaults unchanged; page not updated.
- 2026-12-09: SOSSAM page (user): `Matlab/gssam/docs/sossam.html` explains Huang et al., *Second-order Extended
  State-space Model* (in `Artigos/DCM/`, but CCM only) and compares it with the GSSAM. New `gssam/tools/sossam_check.m`
  (in the project): reproduces the article's Table I (6/6 cases, 3 digits) and Table II; our 3-phase boost: rho(A)T 0.063,
  log(Phi)/T vs A_avg 0.8 / 1.3 %, CSSAM vs exact period mean -4.8 / -10 mA, +0.8 / +2.6 mV at d 0.383 / 0.617.
  Widget (article's boost, T slider) checked against MATLAB at 5/10/20 us, both loads. Linked from the GSSAM page notes;
  docs/README.md, CLAUDE.md, Artigos/DCM/README.md, findings.md (#2). Rendered EN light / PT dark.
- 2026-12-10: DCM study (user, overnight, autonomous): SOSSAM article moved to `Artigos/` (README rows, sossam.html
  paths). New `Matlab/dcm/` (in the project, results/ and reference/ git-ignored): dcm_leg / dcm_gates (5 conduction
  states, gates with dead time and its compensation), dcm_exact (event-driven exact switched model), dcm_harmonic /
  dcm_harmonic_matrices / dcm_intervals (GSSAM with one indicator per conduction interval; predictors ccm, edge,
  average + Sun order-0 correction; Substeps), dcm_cases (7 cases, R <= 5 Ohm), dcm_reference (Simscape, cached),
  run_dcm_study, dcm_plot_case. Results/20261209_233748 (findings.md). Page `Matlab/dcm/docs/index.html` (articles,
  derivation, per-case tabs, cost, conclusions), rendered EN light / PT dark; docs/README.md, CLAUDE.md,
  Matlab/README.md, dcm/README.md. Project GSSAM, Simulink model and controller unchanged.
- 2026-12-10: `Matlab/dcm/LEARNINGS.md` (physics, modelling, implementation lessons); open items #28-#32 in task_plan.md
  Phase 12, untested parts in findings.md.
- 2026-12-10: Bench profiles (user): `Firmware/python/serial_telemetry.py` command `F <file.csv>` / `F stop` sends a
  duty (`t,d` or `t,d_u,d_v,d_w`) or IL_ref (`t,IL_ref`) profile, one command per point at its time (>= 0.1 s apart:
  SPI poll period 100 ms), and logs every command to `Tests/<name>_commands.csv`. Examples in `Profiles/`, new
  `Firmware/python/README.md`. Tested with a fake serial port only (findings.md, untested).
- 2026-12-10: Bench telemetry at 1 kHz (user, Phase 13 #33-#39): binary frame with groups (5 always sent: state + loop
  time, z, x, IL_ref, applied duty in MCPWM ticks; 10 selectable by `G`), int16 scaled values, layout sent by the
  firmware on `INFO`; SPI exchange every control period (commands within 1 ms; profiles >= 5 ms apart), UART baud
  switched at runtime (`B`, 921600), z bug fixed (#36), loop time by the cycle counter. Python: new
  `telemetry_frame.py` (decoder), `serial_telemetry.py` (connect / baud, `G`, CSV of every column, stats),
  README. Syntax-checked (xtensa-gcc), host round trip and fake-ESP32 pty test; not run on the ESP32s (findings.md).
- 2026-12-10: Firmware fixes (user): #40 Buck model (load current argument, capacitor derivative (sum - I_load)/C in
  every mode), #41 IL_ref from the `I` command in closed loop (voltage-loop stub removed), G3 = IL_eq in open loop,
  KF covariances initialised for every signal. xtensa-gcc clean in the three PWM modes; #42 (plant / load ID don't
  compile) found, open.
- 2026-12-10: #42 (user): observer.c compiles with PLANT_ID_ON / LOAD_ID_ON; plant and load identification ported
  from the simulation (KF derivative instead of the model's, every PWM mode, load side by PWM_MODE); clamp_array to
  optim.c; control_task.m comments updated. xtensa-gcc clean in 8 variants (3 modes x ID off / on, comms, sensor).
- 2026-12-10: #41 revised (user): voltage loop optional, `VOLTAGE_CTRL` in config.h (OFF default, PI_EQ with IL_eq
  feed-forward and placeholder gains), IL_eq evaluated only by the voltage loop, G3 = IL_ref used, `vctrl` in TINFO;
  #43 (voltage loop design) open. xtensa-gcc clean in 14 variants.
- 2026-12-10: #44 firmware C code in the simulation: `control.c` split into `control_step.c` (hardware-free, params /
  state / refs structs) + ESP32 glue; `control_config.h` / `control_types.h`; MEX `converter_control/controller/firmware`
  (`firmware_control_task`, `build_firmware_control`), `simulate_converter` option `ControllerCode` (CasADi plant).
  Found and fixed the firmware FL sign (L*u_IL, Boost / complementary). Boost open loop identical, FL within 0.14 A,
  PI differs by the start (#45). xtensa-gcc clean in 14 variants; runChecks: only the old observers/docs/img files.
- 2026-12-10: #45 (user: keep the unloaded start): anti-windup made conditional (integral stops only at a limit
  pushed further) in the firmware and `control_task.m`; firmware complementary PI sign fixed (d_top = 1 - u). #46:
  `control_task.m` calls the firmware MEX when `ctrl.code = 1` (Controller block via coder.extrinsic), so
  `simulate_converter(..., ControllerCode="Firmware")` runs on every plant. Boost PI CasADi 8.02 / 8.04 A, GSSAM same
  steady state; Bidirectional PI 8.02 / 8.04 A. xtensa-gcc clean (14 variants). #47 (FL offset) opened.
- 2026-12-10: committed 4e88801. #48 code comparison control_task.m vs firmware C on CasADi, GSSAM_expint,
  Simscape, SPS (3 converters, open / PI / FL; ID on CasADi): open loop and PI match everywhere (Bidirectional open
  loop on switching plants: the simulation's dead-time compensation); FL laws identical to 1e-7. Firmware fix: the
  estimator start (KF from the first measurement, ID and integral skip the first period); ID then matches to 4e-4.
  #47 rewritten: FL poorly damped at 1 kHz, not an offset.
- 2026-12-10: docs for #44-#48: control page (`converter_control/docs`) section "The firmware's C code in the
  simulation" (comparison table on 4 plants), section 6 cards updated (conditional anti-windup; bumpless start
  simulation only; first period only initializes the observer), files table; project page: `ControllerCode` and
  roadmap row; READMEs point to `control_step.c`. Learnings: CLAUDE.md (integrator start / anti-windup convention,
  firmware core in the simulation), findings.md (how to compare the two codes). 69 `observers/docs/img` PNGs added
  to the project: runChecks 11/11. Pages rendered in headless Chrome (EN light, PT dark).
- 2026-12-10: DCM models ported into the one test model (user: "only one possible way to simulate"): plants
  `PWL` (Plant / PWL: exact event-driven switched model, `PwlConverter` stepped by `pwl_step` once per T/3, meas every
  T_sensor) and `GSSAM_DCM` (GSSAM / State update / DCM step: `gssam_dcm_step` rebuilds A from the predicted intervals
  every T/3 and returns the sample propagator; options DCMPredictor, DCMSubsteps). Both get the Controller's gate
  duties with its dead-time compensation (user: GSSAM / GSSAM_expint keep no dead time, T/3 events; note in
  CLAUDE.md). `dcm_leg` numeric (Simulink parameter); `dcm_exact`, `dcm_harmonic`, `dcm_reference` deleted;
  `run_dcm_study` runs every model through simulate_converter. Buck 3 Ohm 5 ms: PWL 0.819 A / GSSAM_DCM 0.806 A /
  GSSAM_expint 0.451 A per phase. One extrinsic call per sample was 3x slower than one per T/3 (same results to
  1.5e-13). Loop audit: 16 configurations, none.
- 2026-12-10: DCM study rerun through the plants (results/20261210_185227, ~45 min): harmonic models identical to the
  standalone run to 3-4 digits (buck / boost), PWL = the old exact model (<= 0.39 mA after the step, pre-step 21-25 mA, #30)
  once its period means are compared on its own T/30 samples. DCM page: section 7 (plants), results tables / cost /
  conclusions regenerated, rendered EN light / PT dark. run_model_audit: 4 new configurations (PWL, GSSAM_DCM), model clean.
  runChecks 11/11. Diagrams of Plant/PWL and State update/DCM step functional, layout not prettified yet.
- 2026-12-10: CCM vs DCM plants timing (user: are the DCM models faster or close?): `dcm/benchmark_dcm_plants`
  (TimingRuns as in gssam/benchmark_plants, 7 DCM cases, results/benchmark_20261210_195833). Per 0.1 s: GSSAM_expint
  0.6-1.3 s; PWL 4-6 s (exact); GSSAM_DCM 6 edge 10-21 s, 12 edge 26-57 s; order 0 average 12-17 s (Bidirectional
  350-460 s); Simscape 15-93 s. No DCM model is close; PWL is the fastest and most accurate of them. Details and the
  swap / CPU caveat in findings.md. Script fix: readtable renames the column "case" (keyword): VariableNamingRule preserve.
- 2026-12-11 (overnight, user: make the DCM methods faster, then rerun order 12 only): PWL and GSSAM_DCM compiled
  in their blocks (`pwl_state` / `pwl_step`, `gssam_dcm_state` / `gssam_dcm_step`, `dcm_phase_matrices`; PwlConverter
  deleted), model `SimCompilerOptimization` on, GSSAM_DCM per-phase rebuild + Taylor / cached propagators
  (`p.dcm_quantum`), `dcm_gates` zero-length fix. Study rerun results/20261211_000813 (errors identical to 4 digits,
  11 min), benchmark results/benchmark_20261211_001928: per 0.1 s GSSAM_expint 0.47-0.49 s, PWL 0.59-0.81 s (was
  4-6 s), GSSAM_DCM 12 edge 0.68-5.5 s (was 26-57 s). DCM page (section 7, tables, cost, conclusion 6, files),
  dcm/README, LEARNINGS, skill, findings.md updated; page rendered EN light / PT dark. run_model_audit: 17 loop configurations clean (PWL, GSSAM_DCM included), model_check healthy, runChecks 11/11.
- 2026-12-11: DCM page section 3 (PWL) rewritten as a derivation (user: more didactic): state with the appended 1, phase
  rows from (a_s, b_s, c_s), capacitor row, worked buck-DCM matrix, exact step, Newton crossing, state changes, gate
  schedule, outputs; sketch of one buck period with its events; callouts (affine -> linear, code map, expm_small,
  what "exact" means). Removed the stale Van Loan period-integral text (page and LEARNINGS). Later steps renumbered;
  rendered EN light / PT dark. Last commit message fixed (blank line after the subject), force-pushed as 6e09aaf.
- 2026-12-11 / 12-13: PWL plant with the AC sources (Plant / PWL / Source bus / Circuits: the GSSAM's source-side circuit
  driven by the PWL samples, V_src its average over each T/3 held for the next; `pwl_step` takes `s.V_src`):
  `dcm/run_pwl_sources` (open loop, 5 Ohm, duty staircase 0.3 -> 0.7 -> 0.3, 0.71 s; results/pwl_sources_20261211_074003).
  Period-mean IL error RMS: DC 0.08 / 0.0007 mA (boost / buck), generator 5.9 mA (boost, Bidirectional LV), variac 239 mA
  (426 mA at d = 0.7, growing with the duty). PWL 68-87 s with an AC source (the side circuit's ode23t), Simscape 754-2476 s.
  DCM page: results subsection #pwl-sources (EN / PT, rendered light / dark); figures redrawn (the last panel showed the
  last hold, not the d = 0.7 one). run_model_audit: + "PWL, Boost, generator (LV)", 18 loop configurations clean; open: 2
  line crossings in Plant/PWL (layout after the method is accepted), rectifier_test literal.
- 2026-12-13: Shared Simscape / SPS run cache (user: avoid unnecessary Simscape and SPS runs): `simulate_converter`
  saves every Simscape / SPS run in `Matlab/reference_runs/` (git-ignored) and loads it for the same key
  (`simulink/run_cache.m`: p without the GSSAM-only fields, open loop also without the ADC noise; plant and the
  options that change the result; MD5 of the subsystem files, dictionaries and, closed loop only, the controller code).
  Options `Cache` (default true), `Refresh`. dcm/run_dcm_study, run_pwl_sources, benchmark_dcm_plants and
  gssam/tools/switching_reference call simulate_converter directly (their own caches removed). Imported the 12
  usable old runs (dcm/reference; the 4 of gssam/reference were of an old p format that no current call matched);
  every DCM and PWL-sources case and the GSSAM study's p hit. Old folders left on disk (dcm/reference 900 MB).
  run_model_audit and runChecks 11/11.
- 2026-12-13: DCM plants take every circuit of the CCM plants. GSSAM_DCM: side circuits (generator, variac, ZIP) and
  LoadCurrent through the GSSAM's Inputs u (`simulate_converter`: steady state at the start voltage with the resistor,
  then `leg.R_load = Inf`, I_load from u). PWL: a current load (`s.I_load` = u(3), `pwl_p.current_load`, R_load Inf)
  for ZIP (the load-side circuit's average over each T/3, held) and LoadCurrent; with a resistor the PWL keeps it
  (Boost / Buck PWL runs identical before / after). `dcm/run_dcm_sources` (was run_pwl_sources: both plants, + ZIP case;
  results/dcm_sources_20261213; old PWL runs converted). Worst hold IL error PWL / GSSAM_DCM (mA): DC 0.21 / 22,
  generator 5.4 / 9.7, variac 426 / 420 (same in both: the shared held V_src, #49), ZIP 0.95 / 286 (GSSAM_DCM on the
  falling duties, near zero current, not verified). DCM page: section "AC sources and the ZIP load", scope callout, step 7,
  files; rendered EN light / PT dark. gssam/benchmark_plants: + PWL, GSSAM_DCM (LoadCurrent), not run yet.
- 2026-12-13: old caches dcm/reference/ (900 MB) and gssam/reference/ deleted (user); mentions removed (.gitignore,
  gssam README / page / run_gssam_study, saved_runs).
- 2026-12-13: gssam/benchmark_plants with PWL and GSSAM_DCM (LoadCurrent), on battery (results/benchmarks/20261213_231643;
  Simscape and SPS from run_cache). Execution: Simscape 35.4 s (saved run), SPS 11.3, ode45 12 9.66, PWL 0.63, GSSAM_DCM 0.73,
  exact step 12 0.47 s. DC error IL: PWL 46 mA, GSSAM_DCM 54 mA, GSSAM 0.26 A; final ripple IL / V_LV: PWL 0.37 / 1.58 %,
  GSSAM_DCM 0.39 / 1.59 %, GSSAM 12 0.26 / 0.64 % (DCM plants' larger ripple error not checked). Fix: gssam_windows log margin
  T (was T/2): the exact step's logger started the final window one step late (ripple error 1e5 % in the first run).
  GSSAM page / README benchmark table and figure updated; page rendered PT dark.
- 2026-12-13: Triangular-basis averaged model (user's idea; Phase 14): equations (CCM) and a MATLAB-loop prototype in
  `Matlab/triangle/` (tri_shapes, tri_leg, tri_delta, tri_ripple, simulate_triangle, run_triangle_study; registered in the
  project, runChecks 11/11; results/ git-ignored). Study results/20261213_235158 against Simscape with GSSAM_expint 0 / 12:
  IL ripple 0.28 % (GSSAM 12 0.26 %), boost V_HV ripple 0.13 % (2.08 %), buck / Bidirectional HV at GSSAM 12's floor; jump map
  checked with an extra boost 0.2 -> 0.5 run (new Simscape run cached). Found #57 (GSSAM_expint y_dc staircase in
  compare_gssam). DCM (#54), the plant (#55) and the page (#56) open.
- 2026-12-14: Triangle model DCM and plant (user; #54, #55). DCM rows from Sun's constraint, linear with v_off/v_on held;
  `tri_step` (code-generation compatible) + `tri_state`, `tri_params`, `tri_matrices`, `tri_mode`, `tri_dcm_shape`,
  `tri_steady_state`; prototype loop rewritten around tri_step (dense in the windows); `run_triangle_dcm`
  (results/dcm_20261214_001542). Model: Plant / PWL -> Plant / Sampled with the Converter variant (PWL converter / Triangle
  converter); simulate_converter `Plant="Triangle"` (tri_p, CCM start, ZIP / LoadCurrent as the PWL, t_dead 0); PWL identical
  after the move. Docs: triangle/README, Matlab/README, dcm README / page paths, CLAUDE.md, conversores-simulink skill.
  run_model_audit + Triangle configurations. Open: #58 (deep-DCM residual), #59 (PWL at d = 0), #60 (layout).
- 2026-12-14: Triangle mode test fixed: DCM only when the current at the pulse start reaches zero inside the period AND Sun's
  d2 < 1 - d (the mean alone took the periods after a duty step up for DCM: buck iload 0.71 A after the step). Reruns:
  results/dcm_20261214_004857 (7-25 mA period-mean IL after the step), results/20261214_005044 (CCM study: buck run DC error
  9.7 mA vs GSSAM 257 mA; boost V ripple 0.10 %). README tables updated.
- 2026-12-14: #58 fixed: κ (exact DCM pulse area with R over Sun's triangle area; tri_dcm_pulse, checked by brute-force
  integration 0.984991) and the exact on-interval charge in tri_matrices. results/dcm_20261214_052747: buck 3 / 5 Ω V end
  1.9 / 21 µV (were 34 / 30 mV), mean IL after the step 2-7 mA. tri_steady_state "own" removed (unused, wrong).
- 2026-12-14: Triangle page (#56) `Matlab/triangle/docs/index.html`: steps 1-18, widget of the period shapes (steady state with
  straight segments for a load resistor; equals tri_ripple to every printed digit in 6 cases), CCM table (results/20261214_053035)
  and DCM table (results/dcm_20261214_052747), figures from `triangle_figures`; rendered EN light / PT dark; linked from the
  GSSAM and DCM pages. Layout (#60): Plant / Sampled feedback below right to left, Source bus inports I_into_src 1 / V_load 2
  (no crossing), Converter level and Source bus / Circuits tidied, descriptions; PWL and Triangle (generator, DC) identical to
  before (max diff 0); run_model_audit: no open finding in the test model, model_check healthy.
- 2026-12-14: #59 fixed: `pwl_step` releases an idle phase with no gate through the high diode when V_LV > V_HV + VD (boost PI:
  PWL = Simscape 3.613 A / 10.838 V, was 0 A / 2.4 V; DCM study cases and CCM checks unchanged); DCM page EN / PT. #57
  measured: GSSAM_expint's y_dc staircase (logged every T_sensor, updated every T/3) gives the 0.27-0.40 A step-window DC
  error; read at its updates 4-7 mA. Fix not done (ask).
- 2026-12-14: #57 fixed (simulate_converter keeps GSSAM_expint's y_dc at its steps only); GSSAM studies rerun (boost / buck /
  Bidirectional HV, orders 0-12: equal to the 2026-12-02 tables); GSSAM README / page and triangle README notes. Found #61
  (compare_filters' reference T/2 late), not fixed.
- 2026-12-14: #62 dead time in the Triangle (user): `tri_dead_time` (per edge: diode by the edge current's sign, idle at zero
  until the next gate; equivalent d_eff and pulse shift), `tri_ripple` / `tri_step` / `tri_state` take the shift,
  `simulate_converter` runs the Triangle with t_dead and the Controller's compensation (no t_dead_shift). Two earlier versions
  rejected (chatter; period-2 oscillation). `run_triangle_dead_time` (results/dead_20261214_080008): source HV 1 Ω 78 mA RMS
  (PWL 77, GSSAM 258); source LV equal to the fixed shift; source HV 5 Ω 0.42 A (PWL 39 mA, GSSAM 0.68 A), open as #63.
  Triangle page section 6 + results, README, CLAUDE.md, simulate_converter help.

- 2026-12-14: #63 fixed: `tri_dead_time` walks the period with exponential segments (R i drop) and maps the volt-seconds onto
  the leg's own v_L(u) = a + b u (the idle's share in those terms); source HV 5 Ω 39 mA RMS (PWL 39, was 0.42 A), 1 Ω 77 mA,
  source LV unchanged (results/dead_20261214_081353). Triangle page / README / findings updated.
- 2026-12-14: Untested-changes run, group 1 (Triangle): PI closed loop on Bidirectional (both sides) and Buck within 2 mA RMS of
  PWL; generator / variac / AC on HV / ZIP / LoadCurrent / SourceOperatingPoint within 3-14 mA; 0.5 Ω and light-load source LV
  equal to PWL and Simscape. FL Bidirectional 0.32 A from Simscape (PWL 85 mA, GSSAM 1.22 A): the FL loop's damping (#47).
- 2026-12-14: Untested-changes run, groups 2-3 (DCM plants, controller, firmware): results in findings *Untested-changes run*.
  Closed #1, #2, #6, #18, #30 (start transient), #5 narrowed (not the zero current). New #65 (GSSAM_DCM edge + substeps
  diverges), #66 (discrete FL offset), #67 (Simscape ignores LoadCurrent). Not run: bench / ESP32 items, run_cache and src_op on
  Simscape, the variac on Simscape / SPS, current_control_test merge_from / docs, the pages' buttons, observer experiments.
- 2026-12-14: plant_models reorganization (user): gssam / dcm / triangle / benchmark under `Matlab/plant_models/`,
  shared `common/` (model_cases, compare_models, gssam_windows), period_average absorbs dcm_period_means, saved_runs to
  Matlab/common, switching_reference and benchmark_dcm_plants removed, tri_leg on dcm_leg; every merge checked equal
  (findings *plant_models reorganization*). `simulink/plant_names` + the plant benchmark (every plant, every case);
  page `plant_models/benchmark/docs/index.html`; links and READMEs updated.
- 2026-12-14: #61 fixed (user): compare_filters' references from the saved waveform, centred on tk (`period_references`); the
  observer study rerun on the 2026-12-08 simulations (results/filters_20261214_105039); observers page (scorecard, tables,
  text, figures, hero) updated: generator 1 kHz winner now KF + source model + load ID (0.099 A).
- 2026-12-14: Phase 15 (user): `Matlab/plant_models/` flattened (no gssam / dcm / triangle / benchmark / common folders;
  single-caller helpers as local functions; outputs equal before / after on 8 runs), two studies (`run_plant_study` for every
  plant / case, `run_order_study` for the spectral plants' order) replacing 14 scripts, standard plot functions
  `common/plot/{new_figure, plot_signals, save_figure}` with one fixed colour per plant. `compare_models` the one metric (+ the
  source-side bus; sampled plants against Simscape's mean at their own instants); `model_cases` + group "source" and
  `bidir_lv_R1_step`. Reruns: order study 0–45 (GSSAM table and suggested orders unchanged), every plant × 9 cases, the DCM
  predictors, the 6 source / ZIP cases. Pages in `plant_models/docs/`: plants page (study + links to the GSSAM, SOSSAM, DCM,
  Triangle pages), the others updated from the new runs; site bar "Plant Models".
- 2026-12-14: committed Phase 15 (8d3c580). #5 closed: the metric (load-side V ripple 57 uV against the step's curving
  0.23 V; every model pair, Simscape - SPS too, differs ~1.5 uV = 2.5-3.3 %); figure in plant_models/results/ripple_step_20261214.
  #13 closed: ode45 and the exact step agree at order 3. #28 dropped (user: shape-based model). Phase 7's open item now the
  observer experiments, later (user).
- 2026-12-14: step V ripple error in volts (user): `compare_models` ripple_step_err_V [V]; run_order_study's error figure plots it
  in uV (right panel); the 4 order studies recompared (saved runs, results/order_*_20261214_1432*); GSSAM / DCM / Triangle pages
  and the README updated.
- 2026-12-14: #4 checked: the GSSAM's V_LV ripple floor (1.04 %) is Simscape's logging (solver steps up to 1.67 us cut the
  60 kHz peaks 1.7 %); resampled at Simscape's instants 0.33 %. Fix not done (ask). Figure results/ripple_step_20261214.
- 2026-12-14: #4 fixed (user: both): Simscape / SPS log on a T/120 grid too (`p.sw_log_spp`); `compare_models` reads the ripple
  at the plant's own instants, time-weighted. Capacitor ESR 21 mOhm per bus (user measured) in the dictionary and every plant
  (Simscape, SPS mask, side circuits, PWL, GSSAM / GSSAM_expint / GSSAM_DCM, Triangle, CasADi): `gssam_esr`, `esr_products`
  (exact two-pulse products), `gssam_bus`, `dcm_bus`; symbolic references with the ESR (`interleavedConverterModel` ESR_on,
  `gssam_ss(..., R_ESR)`): `test_gssam_matrices` 17/17 at 1e-16 with 21 mOhm. #70: reruns and pages left.
- 2026-12-14: ESR set back to 0 in the models (user: the Simscape generator runs > 20x slower and MATLAB ran out of memory);
  `capacitor.ESR_nominal` = 21 mOhm kept, ESR support stays in every plant. Every plant_models study rerun with the windowed
  T/120 Simscape log and the plant-instant ripple comparison: plants_20261214_184903, dcm_20261214_191801,
  sources_20261214_210933 (battery ran out during it at ~20:00; resumed 21:09), order_*_20261214_22* / 23*. DC errors as
  before; ripple errors drop (PWL 1e-5 % IL, boost Triangle V 3.8 -> 0.02 %, buck GSSAM 12 V_LV 1.09 -> 0.44 %, no floor).
  #5 corrected: the shared ~1.5 uV after the step was the sparse log. Plants, DCM, Triangle and GSSAM pages updated.
- 2026-12-15: model audit regenerated (1 open finding, rectifier_test, as before; no algebraic loops). The audit's
  zero-length loop check now sets `OutputOption` = RefineOutputTimes: the windowed Simscape output times (#4) fell
  outside the zero-length run and left 13 configurations unchecked. Unused sources-study figures (idle, summary) removed.
  The I_load Unit Delay into the GSSAM coupling block (#70): kept (user, 2026-12-15).
- 2026-12-15: #3 closed: `simulate_converter`'s default GSSAM order is 36 (user: the time difference is small; 12 before).
  p.ic_order (initial state of the switching runs) stays 12, so the saved Simscape / SPS references stay valid. Pages,
  skill and memory updated; results on the pages from earlier runs keep the order they were run at.
- 2026-12-15: datasheet values (user; Semikron SKiM450GD126D, Documentação/IGBT; module confirmed by the photo):
  diode Vf 1.1 V, R_on 3.9 mOhm; IGBT R_on 2.5 mOhm (+ V_CE0 1.0 V, Vth 5.8 V, switching times stored; V_CE0 not
  modelled, #71, then added: see below). #8: asymmetric IGBT delays in every plant (user): on t_delay + td_on + tr/2 = 328 ns, off t_delay +
  td_off + tf/2 = 910 ns (`common/igbt_timing.m`): Simscape Gate Driver tHigh / tLow (Devices.t_on / t_off), SPS two
  MCPWMs (turn-on / turn-off delay) OR'ed (max), PWL / GSSAM_DCM / Triangle via dcm_leg (complementary: period from
  t_off, dead time 1.42 us; single switch: pulse +0.58 us), GSSAM / GSSAM_expint via Duty of u (gssam_p.d_ext) and
  the initial steady state. Check, 15 ms open loop, 4 setups x 6 plants, mean over the last ms against Simscape:
  V within 0.9 mV, IL MATLAB plants 3-11 mA, SPS 11-27 mA; the same spread with symmetric 50 ns delays (the run is
  still settling at 15 ms, RC 12 ms); the delays move Simscape's buck IL by 133 mA, PWL / SPS follow within 19 mA.
  #10 closed; #11 is not a datasheet matter (PWM start in the simulation); generator values OK (user), variac open.
  Saved Simscape / SPS references are stale (new dictionary values and p fields: the cache key changes).
- 2026-12-15: #71 IGBT threshold V_CE0 = 1.0 V in every plant (user): `p.VI`; Simscape and SPS IGBT Vf = igbt.V_CE0
  (literal 1e-6 before); averaged plants on their VD input with the coefficient p.VI/p.VD (gssam_matrices IGBT rows,
  dcm_leg low / high IGBT, tri_dead_time). CasADi and the Controller's models without it (#73).
- 2026-12-15: #72 (user): the Controller's dead-time compensation is the effective dead time 1.42 us
  (new workspace variable `t_dead_comp`, Controller parameter renamed; the MCPWM keeps t_dead = 2 us); dcm_leg t_comp
  the same; igbt_timing gssam_ext 0 in the complementary gating (the compensated leg conducts d*T exactly; findings).
  Cached Bidirectional Simscape / SPS runs of 2026-12-15 deleted (open-loop compensation is not in the cache key).
- 2026-12-15: dead-time compensation outside the Controller (user): block `Dead-time compensation` (top level, between
  Controller and Plant; `converter_control/controller/dead_time_compensation.m`; logs `duty`); control_task writes the
  duties as the firmware (t_dead / T_pwm arguments removed from control_task, firmware_control_task and their callers).
  `p.dead_time_comp` (default true) switches it; in run_cache's key through p, its code file always. Check: the 12
  open-loop Bidirectional runs equal the in-Controller version to the last printed digit. Then dead time in the GSSAM
  (#64, user): gssam_ext = -i_dir*t_dead_eff/T in the complementary gating, t_dead_comp for every plant, x0 at the
  written duty. Compensation on: unchanged; off (15 ms, open loop): Simscape 24.26 A / 3.08 A, every plant within 4-12 mA.
  PI (Kp 0.005, Ki 5, ref 8 A at 5 ms, 30 ms): GSSAM_expint / PWL / Simscape within 4 mA with and without compensation.
  A first PI test hung MATLAB for 30 min (PWL, then ControllerCode="Firmware"; killed, cause not checked).
- 2026-12-15: #74 (user): `p.dead_time_comp` false by default (as the bench); `model_cases` sets it true for every case
  of the plant comparisons. Control / observer study pages: Bidirectional results made with it on (change on rerun).
- 2026-12-15: #24 rectifier diodes at the datasheet's simulation model 0.79 V / 3.3 mOhm (build_component_dictionaries
  Force=true; only diode / igbt / rectifier .sldd changed), rectifier_average_model rerun (results/rectifier_20261215_075328).
  #73: device drops (VI, R_igbt, R_diode) in the model-based Controller, both codes (control_task device_drops; firmware
  model.h leg_drops in duty_fb_lin, plant_id_update, model_derivatives; calibration.h VI_nom / R_IGBT_nom / R_DIODE_nom;
  MEX fields VI, R_igbt, R_diode), and in the CasADi plant. Model check: 0.0 V residual at the GSSAM steady state in the
  four flows (old 0.36-1.09 V). xtensa-gcc clean (3 modes x plant ID). #29 / #19: compensation sign from the total current
  (balanced phases in the bistable case). #11 closed (note kept), #14 dropped (user). #8b: the SKYPER 42 LJ board doc read.

- 2026-12-15: root `README.md` (GitHub landing page): project summary, plant and current-control results so far (from the 2026-12-14 pages), next steps.
- 2026-12-15: generation page step 5: the model Kalman filter's source states, model, predict and update (generator / variac; from control_task mkf_update); Notes callout updated.
- 2026-12-15: #65 / #67 refused in simulate_converter (edge + DCMSubsteps > 1; LoadCurrent on Simscape / SPS). #49 solved:
  the sampled plants' Source bus averages V_src over T_sensor (was T/3, one step behind = 19 us lag); variac IL error
  0.40 -> 0.05 A RMS (PWL), 0.08 A (Triangle). Found #77: Simscape AC-source runs stop on rectifier chatter at Vf 0.79 V
  (tests above ran with the rectifier at 0.85 V through setVariable). New #76 (GSSAM_DCM's T/3 input lag).
- 2026-12-15: #68 solved: Triangle mode 3 (current against the power flow, complementary): reverse-device rows; bidir_lv_R5_down
  283 -> 33 mA RMS (PWL 9 mA), the other step cases unchanged (scratch check68). With identical duties (compensation off) and
  no device drops Triangle = PWL in the transient: the drops' sign was the whole error.
- 2026-12-15: #75 CasADi plant: compensation block duties + igbt_timing gssam_ext on u (as Duty of u), initial state at that duty;
  within 10 mA of Simscape on boost / Bidirectional LV / HV 1 Ohm, compensation on and off.
- 2026-12-15: #66 rechecked after #73: FL discrete Bidirectional source HV settles at 2.90-2.97 A (ref 3; was 3.46 A), 3.045 A
  with the observer. Closed.
- 2026-12-15: #51 rerun (boost_zip, Simscape / PWL / GSSAM_DCM): GSSAM_DCM 43 mA RMS over the run, falling duties -6..-16 mA
  mean with a ±0.05 A swing (was 0.18-0.29 A hold error); PWL 2.8 mA. Left open, narrowed.
- 2026-12-15: #77 solver settings tested (findings *#77*): adaptive zero-crossing location runs both AC sources at the
  datasheet Vf 0.79 V and leaves the 0.85 V results unchanged to the digit (+15 % time); rectifier-block options, a higher
  consecutive-ZC limit and ZC detection off don't work. Not applied yet (solver change: user's OK).
- 2026-12-15: #77 closed: simulate_converter sets adaptive zero-crossing location on Simscape runs with a Generator or
  Variac source (user OK); boost_variac / boost_gen run at Vf 0.79 V (10 ms, 33-34 s); DC runs unchanged. Skill note added.
- 2026-12-15: SPS with AC sources at the datasheet rectifier Vf 0.79 V: runs (boost_variac, boost_gen, bidir_lv_gen, 10 ms in
  8-19 s, Simscape 39-61 s), no chatter, so no solver change for SPS. Against Simscape: the start transient only (SPS starts at
  T_ctrl): variac total IL 0.74 A apart at 5-10 ms, 0.09 A at 15-20 ms (V_LV 7 mV), no ripple lag; generator 0.13-0.15 A at 7-10 ms.
- 2026-12-15: #77 extended: the averaged plants' source circuits (Simscape side circuits in PWL / Triangle / GSSAM*) chattered
  the same way at 0.79 V (PWL boost_gen stopped at 7.5 ms). Adaptive zero-crossing location now on every plant but SPS with an
  AC source; at 0.85 V PWL / GSSAM_expint variac and generator unchanged (0 / 0.5 uA).
- 2026-12-15: #76 solved (task_plan): GSSAM_DCM inputs averaged over one sample; variac 0.313 -> 0.043 A RMS.
- 2026-12-15: #51 re-examined (task_plan): the remaining error is the instant of the DCM -> CCM jump inside each falling-half
  hold (GSSAM_DCM 0.3-0.5 ms early), not a hold error; #76 makes no difference there. Narrowed, open.
- 2026-12-15: ESR 21 mOhm retried (findings *ESR 21 mOhm retried*): free with a DC source, AC sources stall at t ~ 1e-12 s
  with or without adaptive ZC; six options listed for the user. Plant study runs at the default order (run_plant_study
  plant_runs: no Order 12). Study reruns started 17:02 (scratch rerun_studies: plants, sources, dcm, order x4).
- 2026-12-15: ESR option 4 tested (findings): variac stall is the start only; generator stays ~1000x slower with the ESR.
  User chose option 5 (Simscape network on a fixed-step local solver). Next: test the Simscape plant's Solver Configuration
  (interleaved_3ph_converter/Plant/Simscape/Solver Configuration; local solver off now, choice backward Euler) with
  UseLocalSolver on at T/200..T/1000 through simIn.setBlockParameter, against the ode23t runs at ESR 0 (boost_R1_step,
  boost_variac, boost_gen, 10 ms: total IL 7-10 ms and waveform RMS), then the generator / variac with 21 mOhm. Study rerun
  stopped (restart after the ESR decision); today's earlier references moved to scratch refs_moved.
- 2026-12-15: ESR option 5 tested (findings *ESR option 5*): Simscape network on the local partitioning solver at T/1000 runs
  every case, 21 mOhm included (DC 15-17 s, variac 18 s, generator 19 s per 10 ms; ode23t 9 / 37 / 36 s at ESR 0); IL_U waveform
  12-36 mA RMS from ode23t at ESR 0. Backward Euler T/1000 too slow with AC sources; T/200 too coarse. Not adopted: user decides.
- 2026-12-15: ESR in use (user: none on the rectifier side): capacitor.ESR = 21 mOhm (dictionaries rebuilt, Force), simulate_converter
  ESR_bus [LV HV] = 0 on a Generator / Variac bus, Simscape / SPS power stage masks read ESR_bus (model saved). 5 ms checks run
  (boost, buck, bidir HV, variac, generator; Simscape 10-34 s, PWL within 3-29 mA). CLAUDE.md, skill, bench list updated.
- 2026-12-16: Studies reordered (user): order studies per spectral plant first, then the plant study's spectral rows, then a light
  source study. Plant study step cases done (results/plants_20261215_185922, 63 runs; GSSAM boost_R5_down redone after the pause).
  run_order_study: MaxTimeRatio (GSSAM_DCM 0.5: stop where a run passes half the Simscape run, user), plant in the file names.
  Order studies (DC step cases; variac dropped, user): GSSAM_expint boost 21, buck 39, Bidir HV 33, LV 21; GSSAM_DCM 21, 21, 33 (2 %
  over the limit), 27. Defaults per converter (user): plant_models/gssam_order.m, simulate_converter Order default (NaN ->
  gssam_order; plants without an order keep the old 36-based run-time limit). run_plant_study Timing default 0 (main run within 2 % of
  the 3-run mean, user). Source study: PWL and Triangle only (user: best DCM-capable plants), boost dc / gen / variac / zip
  (results/sources_20261216_094432): PWL 5-25 mA, Triangle 44-116 mA, 8-30x faster than Simscape; boost_gen Simscape redone (703 s).
  "average" DCM predictor and DCMSubsteps removed (user); GSSAM_DCM edge identical to before (max diff 0). New #78 (GSSAM_DCM V ripple
  30 % in the boost). Docs: gssam.html order section, dcm.html (order section, source results, notes), READMEs, skill, memory.
  Model audit regenerated (only rectifier_test open, as before); model_check healthy.
- 2026-12-16: Plant study spectral rows rerun at the gssam_order defaults (GSSAM, GSSAM_expint, GSSAM_DCM edge × 9 step cases,
  one run each, on battery 575-1734 MHz) and merged into results/plants_20261215_185922; replotted (Replot, Docs). Medians: PWL
  0.71 s / 9 mA, Triangle 0.68 s / 15 mA, GSSAM_expint 1.2 s / 0.43 A (worst 4.0 A in DCM), GSSAM_DCM 15 s / 18 mA (worst 92 mA),
  GSSAM ode45 96 s (slower than Simscape's 32 s at orders 21-39). Plants page (tables, plant list orders, callout, reading, method
  card) and root README updated.
- 2026-12-16: Variac check of the chosen orders (boost_variac, order 21): GSSAM_expint 1.64 A DC error (same as order 36: CCM-only
  limit), GSSAM_DCM 69 mA. Recorded in findings.
- 2026-12-16: GSSAM (ode45) order study, MaxTimeRatio 0.5 (user), 4 DC step cases: picks boost 6, buck 12, Bidir HV 15 / LV 9;
  gssam_order GSSAM row now 6 / 12 / 15 (was GSSAM_expint's). Docs: gssam.html, plants page plant list, plant_models README,
  simulate_converter help, findings.
- 2026-12-16: Plant study GSSAM (ode45) rows rerun at 6 / 12 / 15 (one run each, on battery) and merged; replotted; plants page
  tables and text updated: median 9.5 s (was 96 s), IL ripple 0.82 %, DC errors unchanged.
- 2026-12-16: Plants page restructured around the three studies (user): overview table (question, plants in, conclusion, plants
  out), study 1 results + "what it rules out", study 2 (orders of the three spectral plants, variac check), study 3 (source study
  moved from dcm.html#pwl-sources, with its summary and idle figures), Choice (plant per use) and the open #79 (PWL faster and more
  accurate than GSSAM_expint: default?). dcm.html keeps the method of the AC sources and links to the results.
- 2026-12-16: PWL is the default plant (user, #79): simulate_converter Plant default "PWL" (boost 5 ms check: plant PWL, 0.04 s);
  CLAUDE.md, skill, READMEs, project page, plants page (Choice callout), memory. Scripts pinning GSSAM_expint unchanged;
  loaded_start now on PWL (findings, Untested changes).
- 2026-12-16: Phase 5 pass (user): #15, #22 obsolete; #23 plant_id_long.m fixed (not run); #21 reruns superseded by the
  order studies (backup deletion to confirm); #25 cause found (IGBT delays + first-sample noise, not the burst; OpenLoopStart
  cures it; findings *#25*), no code change. Open: #20, #26 (user's decision), CasADi generator rectifier below ~1.4 A.
- 2026-12-16: #21 backup deleted (user). #26 Mode "ModelFreeDiscrete" (control_task mf_discrete_duty, controller_settings,
  current_control_gains, current_control_test "MF discrete"); Boost DC / generator / variac on PWL; README, control page step 5,
  findings. loaded_start fixed for the PWL default. #20 explained to the user, answer pending.
- 2026-12-16: 61 docs PNGs of 550239b (plant_models/docs/img) added to the project: runChecks 11/11.
- 2026-12-16: #94 first part: `interleaved_3ph_converter.slx` layout (variant choices in one column of equal blocks: Plant, State update,
  3 MCPWM, Inputs u, Source bus; connected ports level; branched lines redrawn). Wiring (2306 port records) and parameters (1276 blocks)
  unchanged; 5 ms Boost / Buck on the 7 Simulink plants bit-identical. Rules added to both Simulink skills. Audit function not touched yet.
  Then (user): `Logging` level with the Plant's outputs; rule in both skills.
- 2026-12-16: #94 done: audit rules `misaligned`, `variant-layout`, `through-block` (78 findings on the old main model, 0 now);
  half_bridge_3ph, half_bridge_3ph_sps, sensor_noise, side_circuit, simulacao_gerador and the main model laid out again. Wiring
  unchanged, parameters too except the sums' IconShape; 5 ms Boost / Buck on 7 plants (14/14) and Boost generator + ZIP on PWL,
  GSSAM_expint, SPS, Simscape (4/4) bit-identical. run_model_audit: 1 open (rectifier_test V_dc = 12, #92). Prints: small Simscape
  blocks show a frame around the icon (print artifact, cause not found), 18 added / 4 removed in the project, runChecks 11/11.
- 2026-12-16: #94 follow-up (user): audit rule `text-overlap`, `misaligned` also for parallel channels; Sensors, Coupling signals, Constant
  inputs, Source bus, Controller, L_U/V/W names fixed (wiring and parameters identical). Skills: layout-only edits checked by wiring +
  parameters + one PWL run. Comparison runs stopped by the user; final `run_model_audit(LoopConfigs=false)` pending: more layout changes coming.
- 2026-12-16: `Constant inputs` renamed `DC source (no circuit)` in Inputs u (GSSAM) and Source bus (Sampled), with a description of
  when it is used (user); selector `gssam_inputs` = "Constant" unchanged.
- 2026-12-16: `Plant / Sampled` split (user): PWL and Triangle are their own choices of the Plant variant (Simscape, SPS, PWL, Triangle, GSSAM);
  Source bus in the shared file `simulink/source_bus.slx`; simulate_converter paths, docs, skill, prints updated. Bit-identical to the old
  model, 5 ms: Boost, Buck, Boost generator + ZIP on PWL and Triangle; PWL with SideSolver="Fixed", SourceOperatingPoint and p.src_op.
  Triangle stays in code, no block-based version (user). L_U/V/W names clear of the IL tags; `text-overlap` asks for 4 px. runChecks 11/11.
- 2026-12-17: #92 (user): `rectifier_test/Source` V_dc = `V_src0`, defined in `rectifier_average_model.m` (`p.V_LV`). Zero-length run
  compiles; run_model_audit(LoopConfigs=false): 0 open findings.
- 2026-12-17: learnings written down (user): structural-move check and 4 px name clearance (general Simulink skill); simulate_converter's
  block paths, new-file steps, run variables set by the calling script (project skill); Plant description lists all plants;
  Triangle's three path-based options under *Untested changes*; generation_system README.
- 2026-12-17: #96 bench console in the browser (user): `Firmware/web/` (bench.html / .css / .js, mock_serial.js, test/, README). Decoder
  parity with telemetry_frame.py on 3 seeds (~1200 events, ~34k number formats; found and fixed: Python's .6g rounds exact ties
  half-even); page self-test on the mock: baud fallback, refused command, 2 recordings appended under one header, profile, 0 errors;
  screenshots light / dark looked at. Docs: Firmware/web/README.md, python README, docs/index.html (Folders). New #95 safety stop.
  Board run pending (*Untested changes*).
- 2026-12-18: #69 Figures on the standard plot functions (user chose from samples): `plot_signals` extended, five scripts converted, 76 page images
  redrawn (68 observer, 1 noise, 6 rectifier, 1 PI sweep) with identical metrics, captions updated, `save_figure_fullscreen` removed; runChecks 11/11 (findings *Figures on the standard plot functions*).
  Then the 72 older `filters_{dc,generator,variac}_*` images too (same metrics as published); `filters_boost/buck.png` left (its model-based KF cannot be reproduced).
- 2026-12-18: One HTML page per controller (user): `pi.html`, `fblin.html`, `model_free.html` (derivation, gains, interactive plot and tables of every
  variation); main control page with a card and a button for each. Plot code shared (`docs/tests_widget.js`), data per study from the saved runs.
- 2026-12-18: Algebraic estimator (y = a + bt on the DMA block) instead of the MKF (user) in `pi_study` and `fblin_study`, 15 runs + 3 without noise: PI slower,
  FL not usable (findings). Control page steps 2 and 4.
- 2026-12-18: One study script per control method (user): `pi_study.m`, `fblin_study.m` new, `model_free_study.m`; `current_control_test` and the control page keep
  the best of each (PI, FL discrete, burst); page switches simplified, variation tables in steps 2 and 4; `ModelFreeF="Model"` removed. All four scripts run.
- 2026-12-18: Model-free laws moved out of the control tests (user) into `model_free_study.m` (30 runs, 9.3 min); control tests rerun (30 runs,
  8.7 min), page data without MF, results text moved to step 5. `ModelFreeF="Model"` fixed (device drops). runChecks 10/11 (derived files, as before).
- 2026-12-18: #81 checked and closed (user): F linear is a leftover trial; off the project page's open list.
- 2026-12-18: Control mode commands renamed (user: the controller is not a cascade): `M open|pi|fblin` (were `cascade`, `ipi`; `idapbc`, an alias of
  the feedback linearization, removed) in the firmware, script, web page, its mock and the emulated bench; `CTRL_PI`, `duty_pi` in both codes,
  unused `CTRL_IDA_PBC` removed. Mode numbers in the frames unchanged (0, 1, 2). The old names are refused: flash the communication ESP32 with
  the script / page of the same version. Script menu: `V` removed (no effect with `VOLTAGE_CTRL_OFF`, still forwarded).
  Checks: xtensa syntax on the 3 PWM modes (`bluetooth.c` not checked: the old compile_commands has no Bluetooth headers), `check_emulator.py`
  ALL PASS (Boost, 11663 frames), page self-test USB and Bluetooth errors [], both codes on PWL Boost against this morning's runs. Not built / flashed.
- 2026-12-18: #80 Control page rerun (user: the rerun items of the plan): `current_control_test` on PWL (48 runs), `pi_design_sweep` moved to PWL and the
  new point, both controller codes compared on 5 plants; page (tests, PI design, firmware code, gains in the firmware), project page status,
  READMEs. Checks: tags balanced, headless Chrome EN light / PT dark looked at. runChecks 10/11 (derived files, no file named). New: #106.
- 2026-12-18: #105 Gains in the firmware (user: the emulator a perfect copy of the firmware, the designed gains in it): new `gains.c/.h` (PI and
  FL gains computed when the control mode changes), `RL_nom` 0.1, `VD_nom` 1.1, design values in `calibration.h`, telemetry group 15;
  `run_bench_emulator` without `Gains`, MEX `Board=true` = `control_config.h` as it is. Checks: gains equal to `current_control_gains`
  (3 converters x 4 voltages), syntax check clean, emulated bench ALL PASS x 3 converters (PI, FL, FL -> PI, observers), both codes
  equal with a study's own gains (Boost PI; FL 12.48 / 12.58 A), decoder test PASS, page self-test errors [], runChecks 11/11.
- 2026-12-18: #105 `calibration.h` `L_nom` 0.08 H -> 80 uH (user); syntax check clean, FL with the board's constants simulated: no
  current spikes left (64-73 A before).
- 2026-12-18: #104 Observer options in the firmware (none / model-free KF / model-based KF, `O` command, as the control modes) and KF Q x100 as
  the default in both codes (user): observer.c, control_step, model_matrix, MEX, firmware_control_task (honours Observer / ObserverMethod),
  emulator, page buttons, script, `check_emulator.py`. Checks: both codes equal on the same inputs and in 18 closed-loop pairs, emulated bench
  ALL PASS x 3 converters, page self-test errors [], decoder test PASS, runChecks 11/11. Found: `L_nom` 1000x too large (#105); MATLAB
  was stopped by earlyoom.
- 2026-12-18: #102 cause found (user's suspicion): the per-signal KF's lag; z / x compared on the emulated bench, filter swapped in both
  codes (findings *Buck PI and the firmware's filter*). No code changed.
- 2026-12-18: #103 Emulated bench tested in every mode, and at real time (user): tests by `check_emulator.py` (extended), page and script;
  `pwl_step`: `expmv` (1.5x for every PWL run, equal to 1e-11 A) and the zero-current hang fixed; emulator `StepsPerPeriod` = 3, larger
  circuit steps for AC sources, Buck gain design within the source's reach; page clock (simulated / real / ratio). 0.14x -> 1.00x real
  time with a DC source. Checks: runChecks 11/11, mock self-tests errors [], 4 PWL regimes against the old code. One MATLAB crash at
  259 s with ~0.5 GB RAM left (page saved every row); the rerun with free RAM went through. Open: #47, #102.
- 2026-12-18: `PENDING_TESTS.md` (user): the tests to run, by place and order, from *Untested changes* and the backlog.
- 2026-12-18: #101 follow-up (user: cyclical staircase): `duty_staircase.csv` goes 0 -> 0.8 -> 0 three times (19.2 s, ends at 0).
  Check: loaded with the script's `load_profile` and the step sizes; not run.
- 2026-12-18: #101 follow-up (user: signals in the PNG names, one image folder per run): `<run>_images/<time>_panel.png` and
  `<time>_<signals>.png` (`signalsName`, cut at 100 characters). Check: mock through serve.py (names, duplicate and long lists, after
  the recording ended).
- 2026-12-18: #101 Page plots (user: PNG without signal names; panel + single taller images; a window from the start; staircase
  profile): `drawPanel` draws the screen and the PNG (2000x600 px per plot stacked, 2000x1300 alone), axis labels by column
  name (`AXIS_LABELS`), *From start* (`B.run0`, history 60 -> 300 s), drawing limited to ~1/4 of the time on long windows;
  `profiles/duty_staircase.csv`. Checks: mock self-tests (USB, Bluetooth) errors [], gaps 0; staircase run on the mock through
  serve.py, its 5 PNGs written, stacked one and plot1 looked at; 60 s window drawn in 36 ms.
- 2026-12-18: #100 follow-up 3 (user: it still asked for a folder and did not use the one chosen): serve.py was not running,
  so the page was the file:// one, whose picker refused folders not named bench_data. Now: the file:// page moves to serve.py
  when it answers (checked every 3 s, never during a run; CORS on /api/ping) and shows how to start it; the picker also takes
  Firmware/ and shows a refusal in the status line; `run_bench_emulator` starts serve.py (Console=true). The downloaded run
  (~/Downloads/2026-12-18_02-32-15.csv) moved to results/emulator. Checks: file:// page redirected to serve.py (folder button
  hidden, profiles listed), banner without the server then redirect once started; mock self-test real time errors [] (the
  virtual-time command hangs while MATLAB loads the CPU). Not run: run_bench_emulator starting serve.py (MATLAB was busy).
- 2026-12-18: #100 follow-up 2 (user: bench_data by default, no folder to ask): `Firmware/web/serve.py` (stdlib, 127.0.0.1)
  serves the page and a file API on `bench_data` (read profiles/ and results/, write results/ only; traversal refused); the page
  uses it as a folder handle when served by it (no picker, rows on disk as written); `file://` keeps the picker. Checks:
  self-test through serve.py on a scratch bench_data (`?mock=auto&server`): errors [], profiles listed, 4 files with one header
  each; `?mock=auto` / `auto-bt` from disk still pass; curl: write to profiles/ and `%2e%2e` paths 403.
- 2026-12-18: #100 follow-up (user: a run was downloaded instead of saved; no downloads): the page records only into
  `bench_data` (download fallback removed, also for the PNG, now saved next to the run); Connect / Simulation open the folder
  picker when there is no folder (only a folder named `bench_data` accepted) and do not connect without it; the demo connects
  without it and records nothing. Self-tests `?mock=auto` / `auto-bt` errors [], files one header each. Not run: the real picker.
- 2026-12-18: #100 Bench data folder and profile buttons (user: save every run by default, one folder for bench and emulated
  results, date-time names, profiles as buttons with preview in one folder): `Firmware/bench_data/` (profiles/ via git mv,
  results/bench|emulator/, README); page: folder picked once and kept in IndexedDB (permission asked again at Connect /
  Simulation), recording at every connection (a lost link ends the file), date-time default name, profile buttons + preview +
  `#` description; plot Pause fix (it stopped drawing: a new panel stayed blank). Script: same folders, date-time default,
  recording on from the connection, `F` lists the profiles. Checks: self-test `?mock=auto` and `?mock=auto-bt` errors [] (auto
  recording, a panel added while paused draws, 2 files with one header each, profile buttons, refused profile), screenshot looked
  at (contrast of a refused selected profile fixed), script profile lookup. The virtual-time budget of the self-test is now 6 s
  (15 s never returns). Not run: the real folder picker / permission flow, the script and page on the emulator with the new paths.
- 2026-12-17: #99 Emulated bench (user: PWL + firmware controller driven like the board; WebSocket in MATLAB, frames from the
  firmware's C, profiles on simulated time, logging capped + StopTime): `Firmware/main/telemetry.c/.h` (frame code moved out of
  communication.c, host-compilable; syntax check clean on 6 variants), MEX `fw('telem')` / `fw('encode')`, `Matlab/bench_emulator/`
  (`run_bench_emulator`, `BenchLink`, `bench_link`, `check_emulator.py`), hook in `firmware_control_task.m`, page *Simulation*
  (`SocketPort`, profiles as `F` lines), script `socket://`. Runs: raw TCP check ALL PASS (782 frames, 0 gaps / CRC, profile steps 50
  periods apart), page in headless Chrome (connect during compile, commands, IL 8.19 A for 8 A, profile done, 1328 frames, 0 gaps),
  script piped (1394 frames, 0 gaps, IL_ref 6 -> 7 at 1.184 -> 1.234 s). Decoder fix: text in front of `TINFO` (frames before the
  INFO answer) dropped the layout's info in both decoders: lines now start at their layout tag; vectors with that case, 3 seeds PASS,
  mock self-test PASS. Normal `ControllerCode="Firmware"` run unchanged; runChecks 11/11.
- 2026-12-17: #97 Bluetooth SPP link (user: communication ESP32 only, each link in its own files, mirror to both, shared sdkconfig,
  fixed PIN): new `bluetooth.c/.h`, `console.c/.h` (parser moved verbatim, checked against HEAD), `uart_task.c/.h` (UART only, frame
  sender moved from communication.c), main.c / config.h / CMakeLists / sdkconfig (resolved with IDF confgen). Syntax check clean (12 files
  x 6 variants). Page: Bluetooth ports skip `B`; mock `?mock=auto-bt` passes, USB self-test and decoder test still pass. #98 OTA over
  Bluetooth added to the backlog. Build and board run pending (*Untested changes*).
