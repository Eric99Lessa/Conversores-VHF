# Findings & Decisions

Details and evidence of the open items of `task_plan.md` (numbers #N as there; from `TODO.md`,
updated 2026-12-02/03). GSSAM results: `Matlab/gssam/README.md`, `Matlab/gssam/docs/index.html`.
Test case since 2026-12-01: duty step 0.383 -> 0.617 (was 0.4 -> 0.6); results marked "at 0.4 / 0.6"
were not redone (their runs were deleted on 2026-12-02).

## Research Findings

### GSSAM: open problems


1. **Zero current is not modelled.** This is the main source of the averaged error after the duty step
   (IL ≈ 0.26 A RMS over the run; 0.20 A at 0.4 / 0.6): the GSSAM current swings to −1.2 A while the
   switching model stays clamped near zero. Confirmed at 0.4 / 0.6 with R_load = 0.5 Ω: the valley stays
   above zero and the error falls ×17 in the buck and ×4.5 in the Bidirectional (source on HV). On hold while other
   solutions are considered.
   - Bidirectional (source on HV): the dead time acts with the sign of the current at each edge and holds the valley near
     zero for ≈ 1.2 ms. Proposed fix: the effective duty and pulse start, A(d_eff, δ), plus the Controller's
     dead-time compensation for the GSSAM plants too (a convention change).
   - Buck: true DCM. Proposed fix: a third interval per period (second duty d₂ in the matrices).
   - Validity flag: warn when the reconstructed valley current reaches zero.
2. **DCM modelling study** (the fix for item 1). Goal: the GSSAM follows the switching model when a phase
   current reaches zero, without losing the exact step or the speed. To study and compare:
   - Buck (diode legs, true DCM): a third interval per period and phase, the current extinction time
     d₂·T found each period from the state (valley of the reconstructed waveform, or the averaged DCM
     relation), entering A(d, d₂) as one more switching function; option: switch between the CCM and DCM
     matrices per phase, with a hysteresis.
   - Bidirectional, source on HV (IGBT + diode, dead time): the current does not stop but the dead-time intervals take
     the diode of the current's sign, so the effective duty and pulse start depend on the current at each
     edge, A(d_eff, δ); decide with it whether the Controller's dead-time compensation should also act on
     the GSSAM plants (a convention change: ask before).
   - Cost: d₂ (or d_eff) changes every period, so A and its exponential are recomputed every period
     instead of at each duty update: with `gssam_ops` that is n_updates = 3 per period instead of 3 per
     duty value, which makes the expm term dominate at every order; redo the order choice with it.
   - Validation: the step window 21–40 ms (DC error now 109 mV / 0.59 A RMS), an R_load sweep from the
     continuous-conduction case (0.5 Ω) to deep DCM, and a light-load boost, which reaches DCM the same way.
   - Until then, the validity flag of item 1.
3. **Order choice: agree the threshold** of `gssam_order_gain`, now per operation (since 2026-12-02,
   `gssam_ops`: default 0.05 %-point of ripple error per Gflop of the 0.1 s study run, about the earlier
   1 %-point/s at this PC's speed). With it (studies 2026-12-02, orders 1–45) the boost suggests 36 (V_HV 36,
   IL 24), buck and Bidirectional (source on HV) 24 (V_LV 15, IL 24); with the earlier time criterion: 33 / 15 / 15. Order 12 stays the
   working choice until then. To decide too: whether the threshold should scale with the run's cost (more
   simulated time or more duty updates cost more per order).
4. **Buck / Bidirectional (source on HV) V_LV ripple floor**: 1.04 % / 0.46 % (≈ 0.6 / 0.3 µV of 57 µV) from order 12 / 15,
   unchanged up to 45: not truncation; cause not verified.
5. **Ripple error right after the step rose with the new duties** (order 12): buck V_LV 1.76 → 2.73 %,
   Bidirectional (source on HV) 1.68 → 2.99 %, flat with the order (so not truncation). Probably the same zero-current
   transient (items 1, 2); not verified.
6. **Bidirectional (source on HV) residual at R_load = 0.5 Ω** (0.046 A against 0.012 A in the buck, at 0.4 / 0.6). Probably
   dead time and its compensation; not verified.
18. (Done 2026-12-02 for CCM, see `progress.md`; with zero crossings: per-edge model, together with item 2.)
19. **Dead-time compensation at light load (Bidirectional with the source on LV).** At R_load = 30 Ω (low-IGBT duty 0.617)
   the current reverses (min -0.27 A, no DCM; the single boost sits at 0), but the compensation uses the
   sign of the filtered mean current (positive) while the current at the low IGBT's turn-on edge is
   negative (the low diode conducts during the dead time): it adds duty, and V_HV ends at 33.4 V like the
   DCM boost (GSSAM without dead time: 30.3 V). The firmware item "ramp instead of sign" (CLAUDE.md).
   Same in the Bidirectional with the source on HV at light load (it removes duty): whenever the current crosses zero
   within a period the dead time leaves the pulse as commanded, and any sign compensation is wrong.

### Placeholder parameters (bench or datasheet data needed)

8. `gate_driver.t_delay` = 50 ns is the Simscape block default: use the real driver's datasheet value.
9. `p.adc_noise_counts` = 12 (raised from 3 on 2026-12-03: averaged IL std 0.1 A) is a guess: estimate it from bench data.
10a. Generator (`generator.sldd`): from the 2023 test report (`Documentação/Gerador Thema`): k = 5.4 +/- 0.1 V/krpm phase,
   R 1.94 mOhm cold, Ls 77 +/- 13 uH (falls with current, ~60 uH at 45-70 A); pole pairs (5) not in the report.
10. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

### Simulation

11. **Start-up bump** (accepted for now): phases V and W miss the end of the period that began before t = 0
    (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
    15–80 % slower; the metric windows start after the bump.
13. **ode45 GSSAM** at order 3: V_LV ripple error 10.1 % against 7.7 % for the exact step (benchmark
    2026-12-02); at order 12 they agree (0.60 / 0.64 %). Probably its tolerance against the µV ripple;
    not verified. (At 0.4 / 0.6 it had risen to 0.72 % at order 12 after the sensor change.)
14. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.
15. **Code cleanup** (Code Analyzer, pre-existing): `run_gssam_study` L153 / L161 "cannot be reached" (the
    `save_raw = false` branch), `plot_gssam_comparison` L83 preallocation.

### Machine

16. **CPU held at 400 MHz on the charger** (since 2026-12-01 ≈ 09:10; 0 thermal-throttle events; on battery
    1.6–2.2 GHz): the Dell adapter is not recognised (ID pin / cable / adapter). Every timing taken like this
    is ≈ 3× slow: check the core frequencies under load before any timing run. Since 2026-12-02 only the
    plant benchmark depends on timings (the order choice uses operation counts).
17. **Memory** (7.6 GB): one 17-order study grows MATLAB to ≈ 4.5 GB, which is not given back; restart MATLAB
    between studies when less than ≈ 2.5 GB is available. zram (3.7 GB, zstd) + 2 GB swap file + earlyoom
    set up on 2026-12-02 (zram compresses ≈ 4.6×, ≈ 2 GB more available); more physical RAM being looked into.


### Controller
20. `control_task`: the duty conversion (`model_duty`, the `1 - d_cmd` at the top) to be rewritten by the
    user (review of 2026-12-05).

## Untested changes

- Model-based Kalman with the rectifier model (`ModelKalmanSource="Rectifier"`, 2026-12-07): run only offline in
  compare_filters (MATLAB, open loop). The model's Controller block (code generation) compiles and runs with it and with
  the default (5 ms, GSSAM, PI with placeholder gains: its numbers mean nothing). Not checked: closed-loop behaviour
  (current_control_test), with the plant
  identification on, with a Bidirectional converter (source LV); the variac version compiles and runs in the block too
  (5 ms, placeholder gains). Check: current_control_test with the generator / variac and ObserverMethod="ModelKalman",
  ModelKalmanSource="Rectifier". The ctrl field var_ripple_I (ModelKalmanCurrentRipple, 2026-12-07) and the Kalman load
  identification (LoadIdMethod, ctrl.load_kf*, load_id_state.P): the block compiles and runs with the new default filter
  (2026-12-08, Boost, variac and DC on LV, 5 ms, PI placeholder gains: numbers meaningless).
- New defaults (user, 2026-12-08): controller_settings ObserverMethod "ModelKalman", LoadIdMethod "Kalman", ModelKalmanSource
  "Auto" (rectifier with a variac on LV). Checked: offline open loop (filter study) and the 5 ms block run above. Not checked:
  closed-loop behaviour (current_control_test with Observer=true: it now gets this filter), the Kalman load identification
  without the model Kalman (LoadID=true with another observer, or Mode="FeedbackLinearizationDiscrete", which switches the
  load ID on), Buck / Bidirectional, the generator with the rectifier ("Auto" leaves it on the random walk). The audit's
  Observer=true configuration (run_model_audit) now builds the model Kalman. Check: current_control_test with
  observers = the model Kalman row, per source.

- Night-mode button (docs/site.js, docs/style.css, 2026-12-07): headless Chrome shows the button and both themes (system light /
  dark); clicking it and the localStorage choice across pages not tried (headless cannot click). Check: open any page,
  click Night / Day, open another page.

- `ac_source_values` moved to `common/ac_source_values.m` (2026-12-07): checked through `simulate_converter(..., Plant="Simscape", SimulationInputOnly=true)` with the generator; the CasADi plant (also calls it) not run.

- 2026-12-07 `docs/site.js` / `docs/style.css`: new `.switch` button groups (`data-key`, buttons `data-value`; per
  section: every `img[data-src]` gets its `{key}` placeholders filled, every `[data-show="key=value"]` is shown only
  while it matches), used by the observers page's filter study: control rate 1 / 2 kHz (tables and figures) and
  sampling burst / DMA (figures). Not opened in a browser (no node here for a syntax check either). Check: open
  `Matlab/observers/docs/index.html`, Filter study: "2 kHz" swaps the table of each source tab and the figures (titles
  say f_ctrl = 2 kHz); "DMA 40 kHz mean" swaps the figures at either rate; the source tabs still switch; the
  lightbox shows the current figure.

- 2026-12-05, Mode "FeedbackLinearizationDiscrete" (controller_settings; control_task fblin_discrete_duty /
  fblin_predict; simulation only, not in control.c): run only Boost DC (noiseless exact model, and noise + nominal
  plant); not AC sources, Buck / Bidirectional (pwm_mode 1 / 2 paths of fblin_predict unchecked). The MidHold option
  tried on the way was removed (2026-12-06).

- 2026-12-05, reference prefilter (controller_settings RefPrefilter, control_task IL_ref_f): on for FBLIN and
  model-free in current_control_test; run only FBLIN Boost DC. Not in the firmware (control.c duty_fb_lin uses the
  raw reference): to add there if kept.

- 2026-12-05, current_control_gains: FBLIN and model-free gains always by pole placement (design.ts 30 ms,
  zeta sqrt(2)/2). Run only FBLIN Boost DC; not the model-free tests ("ModelFree", "ModelFreeWindow", which use
  the FL's gains), Buck / Bidirectional, generator / variac.

- 2026-12-05, controller_settings defaults: ObserverWindow round(6 ms/T_ctrl) (12 -> 6 at 1 kHz),
  ModelKalmanQ(2) 0.05 V for AC sources. Run only in compare_filters / current_control_test (Boost,
  LV sources); not with the Buck / Bidirectional or the model-free tests.

- 2026-12-05, `observer_dataset` default plant GSSAM_expint (was Simscape) and `simulate_converter` res.adc
  for GSSAM plants: not run through observer_dataset / the observer scripts. `current_control_test`
  f_ctrl 2 kHz -> 1 kHz: not run (control page figures still at 2 kHz).

Changes made for cases nobody runs yet: check them the first time the case is used.

- 2026-12-05, AC sources (Generator, Variac) on HV (`converter_params(..., HV="Generator")`): only a
  5 ms GSSAM_expint run and the loop checks (Simscape, SPS, GSSAM_expint). Not run: Simscape, SPS,
  CasADi plants; Variac on HV; closed loop. `p.rpm` / `p.variac_ratio` now from the source side's
  voltage (V_HV with the source on HV).
- 2026-12-05, `current_control_test.m`: only CasADi short runs tested. Not run: the control-page
  tests with `docs = true` (GSSAM_expint, figure names), Simscape / SPS (compact_result), "ModelFree".
- 2026-12-05, observer experiments read their data from `observers/observer_dataset.m` (Simscape Boost run,
  0.1 s, 101 samples at 1 kHz) and the component values from the dictionaries, the duty per sample. Tested: all
  12 scripts run to the end on one such run. Not checked: whether the estimates are sensible (the
  windows / gains were tuned for the old 3 s dataset and the old values); `Plant=` other than Simscape.

- 2026-12-05: `controller_settings` ObserverOrder (degree of the window estimators' ultra-local model) also
  goes to `savgol_coeffs` (degree d): Savitzky-Golay with ObserverOrder = 2 never run. Check: compare_filters
  with a "Savitzky-Golay, quadratic" row (order 2); on a parabola the value / slope at the newest sample must be
  exact.

## control_task vs firmware (2026-12-05)

`control_task.m` now mirrors `Firmware/main` function by function; where they compute different things
(kept as they were, user's choice; marked "Firmware:" in the code):
- `duty_cascade`: gains constants in C (`Kp_I`, `Ti_I`), `ctrl.Kp_i` / `Ki_i` here; complementary mode
  `duty_top = u_I` in C, PI on the low IGBT here (`duty_top = 1 - u`).
- `duty_fb_lin`: same law, C gains as `Kp_I*(err + int/Ti_I)` constants.
- `plant_id_update`: C boost only (`1 - duty_bot`) and regresses on `x_dot_model` (residual zero); here
  any mode and load side, observer derivative.
- `load_id_update`: C load on HV only.
- Simulation only: modes chosen at run time, bumpless start (duties and integrator preloaded from `d_cmd`),
  dead-time compensation in `pwm_update_duty`, observers 1-4, model-free law.
- Not in the simulation: voltage loop / `model_IL_eq`, `model_derivatives`, `model_power`, telemetry.

## Filter comparison, Boost, DC / generator / variac (2026-12-05, results/filters_20261205_102842)

GSSAM_expint order 12, V_LV 43.9 V, R_load 5 Ohm, open-loop duty 0.3 -> 0.7 -> 0.3 (0.1 steps, 50 ms),
f_ctrl 1 kHz, ADC noise 12 counts. Means over the 8 steps (IL1 [A]; boost: DC / generator / variac):
- noise before the steps: ADC 0.093 / 0.093 / 3.2, firmware Kalman 0.046 / 0.053 / 7.6, SG 0.028 / 0.026 / 7.5,
  algebraic 0.026 / 0.026 / 8.1, model Kalman 0.022 / 0.022 / 6.8
- error in the 10 ms after the steps: ADC 2.5 / 1.5 / 3.3, firmware Kalman 22 / 6.9 / 16, SG 23 / 7.0 / 17,
  algebraic 25 / 7.6 / 18, model Kalman 1.0 / 9.3 / 9.6
Caveats seen in the figures:
- Open-loop 0.1 duty steps on the stiff DC source charge C_HV through the inductors: IL1 peaks of +100 /
  -64 A; the negative currents are not physical (boost diodes; GSSAM has no zero-current / DCM, #1).
- Generator: V_LV starts at the no-load 43.9 V and sags to ~37 V in the first 50 ms (initial state not
  the loaded steady state); 25-43 V over the run.
- Model Kalman drifts with the generator (V_LV, V_HV off by up to 10 V): its source voltage is a random
  walk of 0.0005 V per update, it cannot follow the generator's sag.
- Variac: the 360 Hz ripple of the true average, sampled at 1 kHz behind the sensor RC, dominates
  every filter's "noise" (larger than the raw ADC's).
- SG / algebraic windows are 25 samples (ObserverWindow 12): 25 ms at 1 kHz (12.5 ms at the old 2 kHz).

## Filter comparison, second run (2026-12-05, results/filters_20261205_104416 + closed loop)

Fixes after the first run: duty changes as 20 ms ramps (IL1 now 3.6..50 A on DC, no negative
current; variac -3..57 A from its ripple), first level 150 ms (generator settles from no-load),
window filters 2x6 ms (ObserverWindow default round(6 ms/T_ctrl)), model Kalman source noise 0.05 V
for AC sources (sweep on the first run: 0.0005 -> IL rms 4.3 A, 0.05 -> 0.75 A, flat above),
firmware Kalman Q x100 as an extra row (sweep on the old steps: x1 noise 0.57 / step 23 A, x100
0.072 / 9.8, x1000 0.088 / 4.0). Metric window after a change: ramp + 10 ms.
Open loop, IL1 mean error after the changes (DC / gen / variac): ADC 0.24 / 0.16 / 2.8, Kalman fw
3.6 / 0.94 / 7.4, Kalman Q x100 0.73 / 0.19 / 4.8, SG 2.1 / 0.45 / 6.4, algebraic 2.3 / 0.51 / 7.6,
model Kalman 0.19 / 0.12 / 2.5. Noise (DC / gen): model Kalman 0.027 / 0.051, SG / alg 0.03,
Kalman fw 0.054 / 0.020, Q x100 0.058, ADC 0.094.
- Variac: the true average itself zigzags +-15 A (360 Hz ripple sampled at 1 kHz); no filter
  follows it at this rate. Model Kalman + plant ID: V_HV estimate +10 V (identification drifts).
Closed loop (current_control_test, Boost 12 V, IL_ref 16 A, 2.5 Ohm, Kalman Q x100;
results/boost_LV-{dc,generator,variac}_HV-resistor_20261205_1052/1102/1113):
- PI + SG / algebraic: duty saturates (overshoot ~900 %, ss error 52 A on DC): their delay at the
  PI's 100 Hz crossover. FBLIN with them is stable (overshoot 33-35 % on DC).
- FBLIN overshoot DC / gen / variac: model Kalman 14 / 29 / 76 %, ADC 64 / 49 / 119 %, Kalman
  44 / 49 / 88 %; ss error model Kalman -0.14 / -0.015 / -0.38 A, ADC -0.38 / -0.23 / -0.52.
- PI: ADC, Kalman and model Kalman alike (overshoot < 3 % on DC / gen, ~47 % on variac); model
  Kalman settles faster on DC (142 vs 259 ms).
- Generator closed loop starts unloaded (pre-step error 3.7 A).
Variac + first-order low-pass 100 Hz (user, 2026-12-05; results/filters_20261205_112052, same samples):
IL1 noise 6.2 A / error 5.7 A, V_LV 1.13 / 1.03 V, V_HV 0.36 / 0.93 V (delay 1.4 ms). Better than the
firmware Kalman, SG and algebraic, worse than the ADC sample and the model Kalman (2.8 / 2.5 A):
the reference is the PWM-period average sampled at 1 kHz, which still carries the aliased 360 Hz
ripple (+-15 A), so every smoothing filter is scored as error. A ripple-free reference (true
average over one ripple period) would score the low-pass fairly: not done (needs the variac re-run).
Variac with the ripple-free reference (user, 2026-12-05: the filters must remove what the controller does
not act on; variac only, a bench case that may get its own filter; results/filters_20261205_112755):
reference = y_dc averaged over 1/(6*60 Hz), centred. IL1 noise / error after the changes [A]:
algebraic 0.41 / 1.8, SG 1.1 / 1.9, low-pass 100 Hz 2.5 / 2.5, firmware Kalman 0.68 / 3.2 (lag 3.5 ms),
Kalman Q x100 3.8 / 3.5, ADC 7.4 / 6.7, model Kalman 8.1 / 7.3. V_LV: algebraic 0.12 / 0.17, firmware
Kalman 0.13 / 0.22, SG 0.23 / 0.24. V_HV: model Kalman 0.26 / 0.42, Q x100 0.31 / 0.44, SG 0.12 / 0.76.
- The model Kalman follows the 360 Hz ripple: its model is driven by the measured source voltage,
  which carries it, so it predicts the ripple current (right for y_dc, wrong for this reference).
- A first-order 100 Hz low-pass attenuates 360 Hz only ~3.7x (7.4 -> 2.5 A).
- Closed-loop runs still use the old reference only through step_metrics (not re-run).

## Filter comparison, closed loop with 6 filters (2026-12-05)

Firmware-values Kalman dropped (lags 3-4 ms open loop; DC run still has its row, ignored). Boost, 12 V,
2.5 Ohm, step 8 -> 16 A/phase at 20 ms, 1 kHz. Results boost_LV-{dc 121631, generator 131147, variac 141749}.
- PI: ADC, Kalman Q x100, model Kalman alike (overshoot < 2 %); model Kalman settles first (DC 142 vs 259 ms,
  gen 152 vs 197 ms). SG / algebraic: unstable (growing oscillation, duty held at 0.9) on every source.
- FBLIN: model Kalman the only one that settles (overshoot DC 14 %, gen 29 %, variac 15 % against the 360 Hz
  average; others 33-64 %, final errors up to -1.8 A, ~2 A std of current seen at the end).
- Variac: against y_dc every filter looks bad (ripple in the reference); against the 360 Hz average PI with
  ADC / model Kalman settles in 63 ms. Model Kalman passes the most ripple to the controller (2.9-3.7 A std).
- Page: observers/docs/index.html filter study, panes Open loop / Closed loop PI / Closed loop FBLIN, each with
  source buttons. Closed-loop figures and tables from scratch scripts (cl_figs.m, cl_html.py), not in the repo.

## Algebraic estimator, quadratic ultra-local model (2026-12-05, DC only)

`alg_est_coeffs(m, x_eval, dx, d)`: trapezoid-weighted least-squares polynomial of degree d (the degree-1
formulas were exactly this: equal to 2e-16). d = 2, m = 6, 1 kHz: exact on parabolas; noise gain 0.76 (0.54
linear); at 100 Hz |H| 1.59, -54 deg (linear 0.51, -109 deg).
- Open loop DC (results/filters_20261205_150333): IL1 noise 0.050 A (linear 0.029, ADC 0.094), step error
  1.5 A (2.3, ADC 0.24), delay 0.75 ms (1.9, ADC 0.1); V_HV step 0.39 V (0.99, ADC 0.33).
- Closed loop DC (results/boost_LV-dc_HV-resistor_20261205_150627): PI still unstable (growing oscillation,
  faster than the linear one's; 47 A std seen, duty not at the limit); FBLIN overshoot 57 % (linear 35 %, ADC
  64 %), final error +0.06 A (-0.89, ADC -0.38), current seen 2.8 A std (2.1, ADC 2.2).
- PI: the phase lag at 100 Hz halves, but the gain of 1.59 there raises the loop gain (cause of the faster
  oscillation not verified).

## ADC sampling: burst vs DMA (2026-12-06, results/filters_20261206_121040)

Boost, R_load 5 Ohm, open loop, GSSAM_expint order 12, staircase; samples from the waveforms with ripple through the
1 kHz sensor RC, 12 counts per reading. IL1, mean over 8 changes (bias / noise / step [A]):
- DC, ADC sample: burst -0.034 / 0.096 / 0.25; DMA 20k mean -0.034 / 0.040 / 0.76; DMA 100k mean -0.001 / 0.018 / 0.72;
  DMA 100k SG 0.002 / 0.039 / 0.38.
- DC, model Kalman: burst 0.019 / 0.030 / 0.20; DMA 20k mean 0.098 / 0.019 / 0.51; DMA 20k SG 0.100 / 0.022 / 0.17;
  DMA 100k SG 0.000 / 0.017 / 0.12 (best); V_HV step 0.12 -> 0.046 V.
- Generator, model Kalman: burst 0.059 / 0.12 (step best), DMA 100k mean 0.013 / 0.15, 100k SG 0.025 / 0.27.
- Variac vs 360 Hz average: burst + per-signal Kalman still best (3.8 A); DMA mean helps the raw ADC (7.4 -> 5.9).
Why: 20 kHz = f_PWM samples every channel at one PWM phase (the ripple stays as a bias, per channel; the model Kalman
mixes them into 0.1 A on IL1). The block mean lags 0.5 ms (not modelled by the filters). The fitted line (SG ~
algebraic, within 2 %) overshoots during ramps: inside a block the current answers the duty step at its start, not a
line. Assumptions: DMA scan starts with phase U's period; readings independent (real ESP32 noise is not white);
burst readings at one instant; R scaled by the variance ratio. Variac, model Kalman + SG: V_HV bias 1.6 V (not checked).
Rerun with V_LV in the DMA scan and 40 / 60 kHz (results/filters_20261206_124433, model Kalman): from 40 kHz (2 per
period) the bias is gone; DC + SG 40 kHz IL1 0.001 / 0.021 / 0.10 (burst 0.019 / 0.030 / 0.20); generator: the mean is
best (40 kHz: IL1 0.020 / 0.15, V_LV step 0.30 -> 0.06 V, V_HV 0.61 -> 0.16 V). ESP32 continuous mode: 20 kHz - 2 MHz
total over the channels (ADC1 only); 5 x 40 kHz = 200 kS/s is comfortable, the simulation's per-reading noise does not
grow with the rate (optimistic at 500 kS/s).
SG mean (line's mean over its window, a*T/2 + b) vs sample mean, 40 / 60 kHz (results/filters_20261206_132835): equal
within 3 % on every metric (least-squares line through the centroid: the centre value is the mean of the fitted
readings; SG drops the oldest reading, 2m+1 of M). Model Kalman DC IL1 noise 0.015 A, step 0.52 A (burst 0.20).
2026-12-07 (user): SG / algebraic block fits dropped, only the mean kept (the average is the quantity estimated).
Final run results/filters_20261207_150544 (burst vs DMA 40 / 60 kHz mean; metrics equal to 132835's mean rows);
figures per sampling: results/filters_20261207_151610 (burst, DMA 40 kHz mean). Variac + DMA mean: the 1 ms block
aliases the 360 Hz ripple (1 ms is not a multiple of 2.78 ms), so the DMA rows are worse than the burst against y_dc.

## Control rate 2 kHz vs 1 kHz, filter study (2026-12-07, results/filters_20261207_152234_2kHz)

New simulation (the open-loop duty is latched at f_ctrl), same settings otherwise (filter constants per update as at
1 kHz: the per-signal Kalman's Q per second doubles). Model Kalman (noise / step [A, V]):
- DC, IL1: burst 0.030 / 0.20 -> 0.029 / 0.10; DMA 40 kHz mean 0.015 / 0.52 -> 0.022 / 0.32 (the block is 0.5 ms:
  half the lag, half the readings). V_HV step 0.12 -> 0.02 V (burst).
- Generator: burst IL1 step 0.12 -> 0.08, V_LV 0.30 -> 0.07 V, V_HV 0.61 -> 0.15 V; DMA mean V_HV 0.19 -> 0.05 V.
- Per-signal Kalman, DC burst: IL1 step 0.74 -> 0.53 A. ADC sample noise unchanged with the burst, up with DMA
  (DMA 0.030 -> 0.042 A: 20 readings per block instead of 40).
- Variac, model Kalman: WRONG at 2 kHz: the load identification converges to G ~ 0, IDC ~ 14 A (a constant-current
  load) instead of G = 0.19 S (1 kHz, R_load 5 Ohm); the model's V_HV runs up to 12 V high (step 4.9 V vs 0.57).
  Cause not checked (360 Hz ripple sampled at 2 kHz aliases to 200 Hz, 80 Hz at 1 kHz; Adam rates scale with T_ctrl).
  Load identification = separate algorithm (like the plant ID): to evaluate on its own.
- 4 / 5 kHz (results/filters_20261207_154620_4kHz, _155158_5kHz), noise / step, DC IL1: model Kalman burst
  0.030/0.20, 0.029/0.10, 0.032/0.09, 0.037/0.09 (1/2/4/5 kHz: no gain past 2 kHz); model Kalman DMA mean 0.015/0.52,
  0.022/0.32, 0.029/0.20, 0.034/0.17 (shorter block: less lag, more noise); per-signal Kalman burst step 0.74, 0.53,
  0.40, 0.37 A. Generator model Kalman burst V_HV step 0.61, 0.15, 0.04, 0.05 V. Variac: load ID fails at 4 and 5 kHz
  too (G ~ 0, IDC 19-20 A; V_HV 3.7 / 2.5 V high at 400 ms); per-signal Kalman against the 360 Hz average worse with
  rate (IL1 step 3.5, 4.7, 5.9, 6.2 A: Q per update).
- Gotcha: running the scratch copy of compare_filters twice in one MATLAB workspace (without its `clear`) failed in the
  generator run ("G_parasitic ... Got type string", side_circuit AC source; the parameter is the literal 1e-6): a
  variable left by the previous run shadows something the block resolves. clearvars before each run fixed it; the
  real script starts with clear.

## Rectifier average model vs switching circuit (2026-12-07, generation_system/results/rectifier_20261207_190908)

- Bench: `generation_system/models/rectifier_test.slx` = `side_circuit.slx` (Simscape, Generator / Variac) + C_LV
  12 mF + ideal current-source load (staircase 0-40 A); script `generation_system/scripts/rectifier_average_model.m`.
  `ac_source_values` moved from a local function of `simulate_converter` to `common/` (unchanged; used by both).
- Generator 6000 rpm (E 32.4 V, 500 Hz, L_s 77 uH): continuous-conduction model V0 - R_eq I (R_eq 0.24 Ohm) within
  0.26 V from 2 to 30 A; at 40 A the simulation is 0.7 V higher (overlap ~55 deg; cause not checked). Below the
  critical current (~0.8 A by the 6f-ripple estimate; simulation: bridge current reaches 0 at 1 A, not at 2 A) the bus
  rises to the peak, 43.9 V at no load vs V0 = 41.8 V: this is the CasADi plant's ~0.95 no-load ratio. 6 f ripple
  10-22 mV (formula 7 mV, no overlap). Ringing at 1 A after the step (undamped L-C, 117 Hz, in discontinuous conduction).
- Variac (ideal source, R = L = 0): neither the CasADi resistive model (+0.7 V at 20 A) nor V_pk - I/(12 f C) (-1 V)
  fits; the ideal-source peak-charging model (linear discharge until the 6-pulse envelope) is within 0.04 V up to
  20 A and its pp ripple 11-20 % high (diode R_on not in it). Used as a quasi-static dynamic model
  (C dV/dt = I_g(V) - I) it follows the steps.
- Staircase to 180 A (user: the bench current can reach 180 A; 20 steps of 9 A, results/rectifier_20261207_193452):
  - Variac: the ideal-source model generalized (the capacitor follows the falling envelope until it falls faster than
    I/C, which the first version left out: its pp was 11-20 % high; continuous conduction from C A w/2 = 104 A, simulation
    90-99 A) and minus 2 R_on I: within 0.015 V from 0 to 180 A; pp 4-9 % high.
  - Generator (placeholder L_s 77 uH): DC short-circuit current I_sc = sqrt(2) E/(2 w L_s) = 95 A, independent of the
    speed. Linear cc model to I_sc/2 = 47 A (overlap 60 deg); then mode II (sim 1.3 V above at 54 A, below from ~80 A);
    bus 9.8 V at 99 A, collapsed at 108 A (load current through the diodes, bus at -2 Vf). 180 A needs L_s < ~40 uH:
    the generator data must be measured before the 180 A case means anything.
- Generator EMF fix (user, 2026-12-07; report Documentação/Gerador Thema): k = 5.4 mV/rpm is the PHASE RMS EMF; the
  simulations used it as line-line (ac_source_values, converter_params rpm, compare_filters, rectifier_average_model):
  EMF sqrt(3) too low. Fixed; runs keep 43.9 V no load, the generator now at 3464 rpm (289 Hz). Rectifier study rerun
  (results/rectifier_20261207_204023): I_sc 164 A, cc fits to I_sc/2 = 82 A, max 3.1 kW at 126 A. Max power of the
  diode bridge ~126 A DC at any speed: 5.6 kW at 6000, 8.0 kW at 8400 rpm (Simscape bench). Professor's 11 kW: only
  with an active rectifier (3 k N I at 100 A: 6800 rpm; bus >= ~112 V) or L_s ~55 uH at 8400 rpm. Filter-study and
  current-control generator results predate the fix (500 Hz source): rerun pending.
- Filter study, generator rerun after the fix (user, 2026-12-07; generator only, 3464 rpm / 289 Hz, per rate:
  converter_control/results/filters_gen_20261207_220305_1kHz, _220712_2kHz, _220844_4kHz, _221036_5kHz). Against the
  500 Hz runs: noise unchanged within ~10 %, step errors up 0-25 % (1 kHz burst: per-signal Kalman IL1 0.21 -> 0.24 A,
  model-based Kalman V_HV 0.61 -> 0.69 V), same ranking at every rate. Observers page tables and figures updated.
  The current-control generator tests are still the pre-fix runs (on hold).
- Rectifier model in the model-based Kalman (user, 2026-12-07; controller_settings ModelKalmanSource="Rectifier",
  control_task mkf_update: states i_g, V0; R_eq(V0) bilinear, EKF linearization every period; simulation only).
  Offline on the filters_gen runs (results/filters_genrect_20261207_222943_1kHz, _223012_2kHz, _223025_4kHz,
  _223039_5kHz; the three other filters reproduce the filters_gen metrics exactly). Against the random-walk source:
  IL noise -30 to -35 % at every rate and sampling; 1 kHz burst: V_LV step 0.33 -> 0.20 V, V_HV 0.69 -> 0.43 V,
  IL step 0.115 -> 0.131 A (delay 0 -> 0.75 ms); 2 kHz burst: V_LV 0.075 -> 0.056, V_HV 0.156 -> 0.102 V, IL
  0.080 -> 0.098 A; 4-5 kHz: voltages even, IL step within 0-12 %. The slow +-0.5-0.8 V swings (~50 ms) of both
  model-based filters come from the load identification. Not tuned: q of i_g 0.2 A, V0 0.02 V, V_LV 0.01 V per
  update. The test's LV current stays below ~70 A (duty 0.7: V_LV ~31 V, V_HV ~103 V), inside the model's range (I_sc/2 = 82 A).
- Variac source model in the model-based Kalman (user, 2026-12-07, "mean curve" chosen over 360 Hz ripple states):
  ModelKalmanSource="Rectifier" with the variac: state A (amplitude, random walk), bridge mean current I_g(V_LV, A) from
  the normalized peak-charging curve (exact scaling: V + 2 Vf + R I = A phi(I/(C w A)); tables of rectifier_peak_ideal),
  EKF slopes dI/dV, dI/dA; V_LV measurement noise + (A psi(s))/sqrt(12) (the curve's 360 Hz ripple).
  First try (V_LV noise only, results/filters_varrect_20261207_230001_1kHz): the filter followed the 360 Hz current
  ripple (~7 A std in the samples, the bus ripple across L) and the load identification drifted: V_HV +6 V, V_LV +1 V.
  With the currents' measurement noise + (pp/sqrt(12))/(6 w L) (results/filters_varrect_20261207_230045_1kHz,
  _230125_2kHz, _230138_4kHz, _230152_5kHz): against the 360 Hz average, IL noise 0.04-0.25 A (others 3.8-8.2 A),
  1 kHz burst V_LV step 0.19 V (others 0.64-1.24), V_HV 0.21 V (0.41-0.58); IL biased low in proportion to the current
  (-1.5 to -2.6 A mean, -5 A at 28 A): the DC current now comes from the HV balance a*sum(IL) = G V_HV + IDC, i.e. the load
  identification (already unreliable with the variac). Open: load ID with the variac, or a smaller current-ripple weight.
- Smaller current-ripple weight (user, 2026-12-07): controller_settings ModelKalmanCurrentRipple (scale of the currents'
  ripple std; default 1 kept), swept 1 / 0.5 / 0.25 / 0.1 / 0.03 / 0 offline (results/filters_varripple_20261207_231548_1kHz,
  _231630_2kHz, _231645_4kHz, _231702_5kHz). Burst, vs the 360 Hz average: the IL bias shrinks (1 kHz: -1.99 / -1.39 / -0.50 A
  at 1 / 0.25 / 0.1) but the IL noise grows (0.04 / 0.11 / 0.53 A) and at 1-2 kHz the error moves to V_HV through the load
  identification (V_HV bias 0.03 / 0.17 / 0.51 V; at 0, 2.2 V). At 4-5 kHz x0.25 keeps the voltages (V_HV step 0.20 V) with
  IL bias -0.24 to -0.29 A (worst step -0.5 to -0.9 A) and noise 0.9-1.2 A (per-signal Kalman 6.3-6.6 A). No scale fixes
  1-2 kHz: the cause is the load identification. Default left at 1 (not changed without the user).
- Kalman load identification (user, 2026-12-07; simulation only, Firmware: Adam only): controller_settings LoadIdMethod
  "Adam" | "Kalman", LoadIdKalmanQ [0.02 S, 1 A] per sqrt(s), LoadIdKalmanR (default 10 A); control_task load_id_update.
  First version with both Adam rows (I_load and I_load' = G V'), R 1 A: G -> 0 within 30 ms, IDC to its 150 A limit (DC:
  IL +14 A; variac + rectifier +93 A): I_load holds -C V_load', both sides of the derivative row are differences of the same
  estimates, correlated noise. Load-current row only: stable with DC and generator; with the variac R 1 A still diverged
  (random-walk MK: V_HV -20 V at 2 and 5 kHz; results/filters_loadkf_20261207_232629_1kHz ... , gen _232921 ...): the regressed
  I_load = sum(a IL) - C V_HV' swings 5-37 A between samples (360 Hz aliased). R 3 / 10 A (results/filters_loadkfr_20261207_233106_1kHz,
  _233130_2kHz, _233159_4kHz, _233231_5kHz; gen _233306 ... _233356): R 10 stable everywhere; vs Adam (burst, step RMS):
  variac MK V_HV 0.57 / 4.90 / 1.56 / 1.11 -> 0.36 / 0.38 / 0.39 / 0.39 V; variac + rectifier IL bias -1.99 / -1.47 / -1.62 /
  -2.59 -> +0.17 / +0.38 / +1.62 / -0.41 A (4 kHz: +1 to +3 A per step, cause not checked), IL step 1.93 / 1.41 / 1.54 / 2.43 ->
  0.60 / 0.52 / 1.65 / 0.50 A; generator MK V_HV 0.69 / 0.16 -> 0.15 / 0.03 V at 1 / 2 kHz, even at 4-5; DC even.
  Also seen: the regressed load current reads ~7 % low with every source (DC, 5 Ohm: 24.7 A at 133 V vs 26.6 A), so both methods
  settle at G ~0.16-0.18 S with IDC > 0 (cause not checked: dead time / losses in a = 1 - d?).
- Best options (user, 2026-12-08: best = lowest IL1 step error; ripple-scale variants dropped from the page): every option
  rerun offline on the same data (results/filters_all_dv_20261207_235316_1kHz ... _235809_5kHz, filters_all_gen_20261208_000028_1kHz
  ... _000337_5kHz), merged by tools/filter_scorecard (results/filters_scorecard.csv). Burst sampling wins everywhere except the
  variac at 4 kHz (DMA). DC and generator 1-4 kHz: model Kalman + load KF (DC 0.14 / 0.10 / 0.08 / 0.08 A, 4.4-5.4x better than
  the per-signal Kalman; generator 0.11 / 0.08 / 0.09 A, ~2x); generator 5 kHz: + rectifier + load KF (0.08 A, near tie).
  Variac: model Kalman + rectifier + load KF at every rate (0.60 / 0.52 / 0.45 / 0.50 A, 5.8-13x better than the per-signal
  Kalman). The load KF beats Adam in every best cell.
- Speed sweep (user, 2026-12-07, results/rectifier_20261207_205650): generator at 1800 / 3464 / 6000 / 8400 rpm
  (150-700 Hz). The cc model's error grows with the speed (0.23 / 0.31 / 0.45 / 0.64 V at 9-54 A; mode II 0.9-3.1 V at
  63-126 A), roughly in proportion to V0: about 1 % and 3 % of the no-load voltage. Max power at ~126 A at every speed:
  1.4 / 3.1 / 5.6 / 8.0 kW; I_sc 164 A and I_crit ~1.4 A at every speed. At 8400 rpm the 6 f ripple grows past
  140 A (4.5 V pp at 180 A).
- CasADi plant fixed (user, 2026-12-07): without source L, I_g(V_src) = inverse of the ideal-source curve
  (common/rectifier_peak_ideal), piecewise linear (40 points, fmax ramps). Boost + variac 43.9 V, R_load 5 Ohm, mean
  100-150 ms: V_LV 42.48 (was 43.22) vs GSSAM_expint + Simscape 42.44; V_HV 66.87 vs 66.13 (rest: the converter part of
  the averaged plant). Generator branch unchanged.
- Gotcha: the current-source orientation of Foundation Controlled Current Source: positive current flows into the
  node at its second electrical port (RConn2); the load is RConn2 -> bus, LConn1 -> ground. ode15s stalls at the
  i >= 0 clamp of the continuous-conduction model (ode45 used).

## Technical Decisions

Decided conventions live in `CLAUDE.md`; decisions of each work item in `task_plan.md`.

## FBLIN gains by pole placement (2026-12-05, DC only)
Linearized loop s^2 + Kp s + Ki, Kp = 8/ts, Ki = 16/(zeta ts)^2, zeta 0.707, ts 30 ms: Kp 267, Ki 35556 (the PI zero
at Ki/Kp = zeta*wn gives ~21 % overshoot in the ideal loop, ~26 % with ZOH + sensor RC; PM 54 deg at 47 Hz).
Old: frequency response 100 Hz / 60 deg, Kp 628, Ki 43465 (ideal 27 ms, 7.5 % overshoot).
DC, plant metrics (rise ms / settling ms / overshoot % / final error A), old -> new:
- Kalman Q x100: 3.2 / - / 44 / -0.54 -> 13.2 / - / 57 / -1.22 (noise seen 1.9 -> 2.7 A std)
- Model Kalman: 5.1 / 146 / 14 / -0.135 -> 9.1 / 152 / 25 / -0.138
- Model Kalman + plant ID: 6.2 / - / 33 / -0.024 -> 8.1 / - / 28 / -0.059
results/boost_LV-dc_HV-resistor_20261205_164357 (old: _121631).
With the reference prefilter (pole on the PI zero; linear prediction with ZOH + sensor RC: 4.3 % overshoot,
29 ms settling, 10 ms rise), results/boost_LV-dc_HV-resistor_20261205_165718, DC (rise / settling / OS / final):
- Kalman Q x100: 14.5 / - / 57 / -1.22 (unchanged: its own lag dominates)
- Model Kalman: 15.9 / 150 / 22 / -0.137
- Model Kalman + plant ID: 19.1 / - / 17 / -0.076
The zero was not the main cause: the plant still overshoots 17-22 % and settles in ~150 ms against 4.3 % / 29 ms
predicted. Seen in the runs: before the step the current sits at 9.5-10 A for an 8.2 A reference (start error
2-3.6 A) and after the peak it decays slowly over ~100 ms. Cause not checked (candidates: model mismatch the
integrator must absorb while V_HV rises with the load pole, ~77 ms; the bumpless start).
Diagnosis runs (DC, FBLIN + prefilter, ADC noise off, plant switch resistances R_closed = R_open = 0 and gate delay 0:
the plant = the controller model): Model Kalman results/..._20261205_170452: rise 14.9 ms, settling 87 ms, OS 18 %,
start error 0.17 A (was 2.0: the start error was the R_on mismatch); ADC samples results/..._20261205_170538:
rise 15.8, settling 96, OS 19 %. So neither noise, model mismatch nor the observer causes the overshoot. Against
the linear prediction the current rises slower from ~27 ms, then overshoots (integrator). Likely cause (not
verified): V_HV rises during each 1 ms hold (262 V/s mean in 25-50 ms, the load capacitor charging) while the law
uses V_HV of the sample: L dIL/dt falls short by (1 - d) dV_HV/dt T/2, ~0.5 A/ms against the ~0.8 A/ms commanded.
Check: use V_HV + dV_HV/dt T_ctrl/2 (x_dot_hat) in duty_fb_lin.
Mid-hold voltages (controller_settings MidHold: V_LV, V_HV + dV/dt T_ctrl/2 in duty_fb_lin), same noiseless exact-model
case: Model Kalman results/..._20261205_171302: rise 11.9 ms (was 14.9), settling 65 (87), OS 18.7 % (18.2);
ADC _171338: 12.8 / 70 / 18.2 %. Faster, overshoot unchanged. Per hold, the plant gives ~0.48 of the commanded
IL_dot all through the rise. At 30 ms (L*IL_dot in mV): law 97.5, model with the true hold means 56.4, plant 46.3.
Most of the gap is the IL*R_L term (R_L = 0.1 Ohm): the law uses IL of the sample, 12.09 A, the hold mean is 12.44 A
(+35 mV); the mid-hold V_HV error is -17 mV x (1 - d). L*IL_dot of 1 A/ms is only 80 mV against 12 V and 27 V terms,
so a few tens of mV of error halve the slope. Next check: IL at mid-hold too (IL + IL_dot T_ctrl/2).
Mid-hold IL too (MidHold: IL, V_LV, V_HV), same case: Model Kalman results/..._20261205_172041: rise 10.2 ms,
settling 34 ms, OS 12.8 %; ADC _172116: 11.2 / 41 / 12.3 % (prediction 10 / 29 / 4.3 %). Plant slope now ~0.68 of
the command (was 0.48). At 27 ms the remaining ~26 mV of L*IL_dot: V_HV at mid-hold 23 mV low x (1 - d) ~ 8.5 mV,
IL*R_L ~ 4 mV (the derivatives are one-update backward differences: they lag while V_HV and IL accelerate), and
~13 mV between the averaged law with the true hold means and the plant (not checked; ripple products?).
Discretization check (2026-12-05): the exact discrete loop (IL_dot = v held over each 1 ms, sensor RC sampled, Tustin
integral, discrete prefilter, ideal linearization) overshoots 4.4 %, settles in 28 ms (5 % / 4.9 % with one update of
computation delay); the Pade half-sample prediction (4.3 % / 29 ms) was right. So the loop's ZOH is not the remaining
overshoot (12.8 %); the linearization itself over the hold is (plant slope ~0.68 of the command): the law inverts the
continuous model at one instant (sampled or mid-hold extrapolated), not over the hold. Fix candidate: discrete-time
inversion (the duty whose averaged-model prediction over the hold gives IL(k+1) - IL(k) = Ts v).
Discrete-time inversion (controller_settings DiscreteInversion; control_task fblin_discrete_duty: Newton, 2 iterations,
on the model Kalman's averaged model over the hold with expm; MidHold off), same noiseless exact-model case:
Model Kalman results/..._20261205_173012: rise 10.2 ms, settling 41 ms, OS 8.5 % (controller estimate 6.8 %);
ADC + LoadID _173052: 11.6 / 35 / 5.3 % (estimate 4.8 %). Exact discrete loop prediction 4.4 % / 28 ms.
The plant now gives the commanded change (true / seen slope over 22-40 ms: 1.02 and 1.01). The rest with the model
Kalman (8.5 vs 5.3 %) is its estimate (0.07 A mean, 0.15 A max above the true current during the rise); cause of the
extra not checked.
Normal case with DiscreteInversion (ADC noise on, nominal plant, LoadID on for every filter so Kalman Q x100 has a
load model), DC, results/boost_LV-dc_HV-resistor_20261205_180126 (rise / settling / OS / final / start error), vs the
same without it (_165718):
- Kalman Q x100: 14.3 / - / 42 / +0.87 / 6.5 (was 14.5 / - / 57 / -1.22 / 3.4)
- Model Kalman: 9.3 / 149 / 9.4 / -0.136 / 3.6 (was 15.9 / 150 / 22 / -0.137 / 2.0)
- Model Kalman + plant ID: 9.1 / - / 11.2 / -0.139 / 5.5 (was 19.1 / - / 17 / -0.076 / 3.6)
The start (0-20 ms) is worse: the current starts 3-6 A above the 8.2 A reference and falls to it by 20 ms (the
load identification and the R_on mismatch at the start; not checked in detail).

