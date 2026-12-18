# Converter control – closed-loop simulation

Equations of the control laws, their gains and the tests of every variation, one page per controller: [`docs/pi.html`](docs/pi.html),
[`docs/fblin.html`](docs/fblin.html), [`docs/model_free.html`](docs/model_free.html); what they share and the best of each:
[`docs/index.html`](docs/index.html). Its tests: `current_control_test.m` with `docs = true` (2026-12-18: Boost, 32.8 V (generator: 3000 rpm, 37.8 V no-load), 2.5 ohm,
open loop at 8.8 A until 20 ms, then closed loop at 16 A per phase, t_end 100 ms, 1 kHz, PWL; 6 runs; sources `sides.LV` = DC, generator, variac; model Kalman filter). It runs the best variation of each control method (RMS against the
design, mean of the sources; FL discrete: burst and DMA tie, the firmware's burst kept; user, 2026-12-18): PI and FL discrete with the prefilter, both with burst sampling. The variations of each method are
studies, the same script with another run list: `pi_study.m`, `fblin_study.m`, `model_free_study.m`.
The page plots the runs itself (interactive: source, signal, checkboxes) from `docs/tests_data.js` (`tools/write_tests_data.m`:
metrics and the time series, the plant's phase-U current and voltages averaged as the metrics, PWM period
or the variac's 360 Hz period, `tools/plant_average.m`, with the true signal's min / max per 0.1 ms for the page's y switch, and the duty). The figures of `tools/plot_control_results.m`
(`PlantAverage`) stay in the results folder.

## Current-control comparison on the switching model

`current_control_test.m` (settings `plant = "Simscape"`, `convs = ["Boost", "Buck"]`, V_LV 24 V, V_HV 48 V, IL_ref 5 A,
`d0 = NaN`, `observers`; the study below) runs `../simulink/interleaved_3ph_converter.slx` (through
`../simulink/simulate_converter.m`) for each converter case in `convs` (Boost, Buck;
Bidirectional too, with the source on either side, see `../common/converter_mode.m`) with each
current-control law derived in `../control_design`:

| Law | Derivation | Generated (control_design/generated) |
|---|---|---|
| PI | `controlLawPICurrentExpr` | `PICurrent_duty`, `PICurrent_gains_*` |
| FeedbackLinearization | `controlLawFeedbackLinearizationExpr` | `FeedbackLinearization_duty_*`, `FeedbackLinearization_gains` |
| ModelFree (simulation only) | `controlLawModelFreeExpr` (the controller: the DMA block, `controller_settings`; `modelFreeEstimatorCoeffs`: the windows of `script_modelFree`) | `ModelFree_duty`, `ModelFree_alpha_*` (the FL's gains) |

Test: start in the open-loop steady state of `p.d0` and run open loop (duty `p.d0`, the observer
running) until 20 ms, when the controller takes over with the reference `IL_ref` per phase
(`controller_settings(..., IL_ref=, t_ref=, OpenLoopStart=true)`: `control_task` closes the loop at
the first change of the reference, bumpless: the integrator is preloaded with the open-loop duty).
The step's start (metrics, designed response) is the plant's mean current over the last 5 ms before
the switch. Every source at the same loaded LV voltage (2026-12-09): the generator runs at `rpm_gen` =
3000 rpm (37.8 V no-load; never below the engine's idle, `p.rpm_min` = 1800 rpm: `converter_params`
raises a lower `V_src` to the no-load voltage there) and sags under the start load to V_op = 32.8 V
(found with d0 together: d0 = 0.58 at 12 V scaled for the same start current, 0.306); the DC source
is set to V_op and the variac's position (0.120) gives the same loaded mean; V_HV = 62.7 V after the step by design (2.5 ohm
equivalent). The AC sources start at their loaded operating point (`tools/loaded_start.m`:
open-loop pre-runs, a whole number of AC periods long; `p.V_src_start`, the mean bus voltage, and
`p.src_op`, the source's Simscape state at the end of the last pre-run: winding currents, rectifier,
bus capacitor; `simulate_converter` starts from both), so the open-loop phase current is flat from
t = 0 (generator: within 0.03 A until the switch). After the step to
16 A the sources differ again (the drop depends on the power): V_LV 32.8 V DC, 31.6 V variac,
30.4 V generator. `only_runs`: a subset of the runs by label. Operating point: LV 24 V, HV 48 V (Boost and Bidirectional by default: source on
LV, load on HV; Buck: source on HV, load on LV), load resistor sized for these voltages at
`IL_ref`; `t_end` = 0.3 s.

Gains (`design.method` in the script):

- `"FrequencyResponse"` (default): the crossover + phase-margin method of
  `../external/cascaded_PI_Bacon/PI_design.m` (`../control_design/lib/piGainsFrequencyResponse.m`),
  on each law's own plant, with the half-sample ZOH of the 1 kHz controller and the sensor RC
  filter (`p.f_sensor`, 1 kHz):
  - feedback linearization: not by frequency response since 2026-12-05 (it was the loop `1/s`, fc = 100 Hz,
    PM = 60°): always pole placement, below.
  - PI: the small-signal duty → phase current of the averaged model with the load-side
    capacitor and load (`../control_design/lib/currentPlantSmallSignal.m`). That plant has
    an LC resonance (~150–280 Hz, gain ~45× its DC gain) above what a 1 kHz controller can
    cross, and the PI must be almost a pure integral (PI phase −88° at fc); with more
    proportional action it is unstable. The Bacon design crossed at 2 kHz with a 10 kHz
    controller.
    `design.pi_discrete = true` (default): discrete design, on the plant + sensor filter
    discretized with ZOH at 1 kHz (`../common/control/zoh_discretize.m`) and the Tustin PI
    the controller runs (`piGainsFrequencyResponse(..., Ts=p.T_ctrl)`, exact, no delay
    approximation); fc = 100 Hz. The closed-loop poles are checked
    (`../control_design/lib/piClosedLoopPolesDiscrete.m`); an unstable design stops the
    script. With `false`, the continuous design (ZOH as half a sample of delay) is only
    stable up to fc ≈ 5 Hz. The firmware computes the same gains itself (`Firmware/main/gains.c`). In both, the current settling is set by the plant's own load
    pole (boost R_load·C ≈ 77 ms): ~120 ms (buck) to ~220 ms (boost).
    Study 2026-11-29 (`results/20261129_185852`): boost clean (no overshoot, settles in
    238 ms); buck / Bidirectional with the source on HV reach 5 A on average but with a sustained irregular
    ±0.4 A oscillation that the averaged model with the same gains does not show (smooth,
    5.00 A): the phase-current ripple (~7.5 A p-p) passes the 1 kHz sensor filter
    (~1/20) and is sampled at 1 kHz, and the strong PI integral reacts to it.
    Study 2026-11-29 at 2 kHz (`f_ctrl = 2e3`, `observers = ["None", "Kalman"]`,
    `results/20261129_220457`): with the ADC samples every case settles without
    oscillation (PI 130–250 ms, feedback linearization 7–15 % overshoot, 73–93 ms); the
    firmware Kalman filter (calibration.h covariances) makes buck / Bidirectional with the source on HV unusable
    (PI: sustained ±0.7 A oscillation; feedback linearization: slow ~6 Hz oscillation,
    not settled) and the boost feedback linearization overshoot 46 %.
    Same study with the ADC noise on (placeholder 3 counts, mean of 4; 2026-12-01,
    `results/20261201_134009`; the model also has the gate-driver delay since then): the PI
    with the ADC samples is unaffected (no visible noise; settles 205–260 ms); feedback
    linearization with the ADC samples carries a ±0.5–1 A noise on the current (the measured
    voltages enter the duty directly) and never stays within ±2 %; with the Kalman filter the
    results are as without noise (unusable in buck / Bidirectional with the source on HV).
    With a digital low-pass on every signal (`observers = ["None", "Kalman", "LowPass"]`,
    boost and buck, 2026-12-01, `results/20261201_140807`): feedback linearization keeps
    about two thirds of the noise of the ADC case (overshoot 35 % / 49 % instead of 54 % /
    61 %, still never within ±2 % in buck); the PI is unchanged in the boost but in the buck
    the filter's lag makes it oscillate (±0.2 A, 10 % overshoot, never settles), where with
    the ADC samples it settles in 205 ms.
    With the low-pass at 25 Hz (`lowpass_fc`, `results/20261201_143120`): the noise is gone
    but the lag behaves as the Kalman filter's: feedback linearization swings slowly (45 % /
    53 % overshoot, not settled, −2.9 % / +2.0 % at 300 ms) and the buck PI oscillates ±0.5 A;
    only the boost PI, too slow to notice, is unchanged. Filtering the current is what hurts:
    the voltages and the current need different cutoffs.
- `"PolePlacement"`: the generated gain functions of `../control_design` (ts, ζ). Feedback linearization
  (and the model-free law) always: s² + Kp·s + Ki with Kp = 8/ts, Ki = 16/(ζ·ts)², ζ = √2/2, ts = 30 ms
  (Kp 267, Ki 35 556; the 100 Hz design settled in 27 ms). The reference goes through Ki/(Kp·s + Ki)
  (`controller_settings` `RefPrefilter`, simulation only), cancelling the PI's zero, so the step follows the
  poles alone (ζ = 0.707: 4.3 % overshoot in the linear loop).
  The continuous law inverts the model at the sample and holds the duty for 1 ms: during a step the plant gave
  about half of the commanded current change per hold (18 % overshoot on a noiseless plant with the exact model,
  where the exact discrete loop gives 4.4 %). `Mode="FeedbackLinearizationDiscrete"` inverts the averaged model
  over the hold instead: 8.5 % (Model Kalman) / 5.3 % (ADC samples) there; with ADC noise and the nominal plant,
  Boost DC, Model Kalman: 9.4 % instead of 22 %, rise 9.3 ms instead of 15.9 (`results/..._20261205_180126`,
  details in `findings.md` and the control page). Their PI
  assumes a frozen load-side voltage, wrong here: the PI barely moves (study 2026-11-29).
  FL, FL discrete and the model-free law share these gains, which do not depend on the operating point: they
  differ only in how they turn u_IL into a duty. The model-free law is the continuous FL with F estimated. In velocity form it is
  u(k) = u(k-1) + (u_IL - IL_dot measured)/alpha, so an error in the measured slope holds the duty back. The DMA-block
  estimate costs (Boost DC, 2026-12-09, GSSAM) +6 ms rise, +6-8 points of overshoot and 0.35 A phase spread (F constant),
  2 A phase spread (F linear). The continuous inversion's overshoot grows with V_HV (FL 20 % at 12 V, 32 % at
  32.5 V; FL discrete 8 / 14 %).
  `Mode="ModelFreeDiscrete"` (2026-12-16, simulation only) inverts the model-free law over the hold. With F and alpha
  constant that gives the same duty as the continuous law; what changes it is the load-side voltage, which moves from the
  hold where F was measured to the next one. Its mean moves by Ts*(V' + dV'/2): V' measured over the last hold, dV' the
  effect of the new duty through C. Needs L and C, no load identification, R_L or drops (`control_task`
  `mf_discrete_duty`). Boost, ~32.8 V, PWL, DMA,
  prefilter, against the continuous law (F constant): RMS vs design DC 2.39 -> 0.98 A, generator 2.88 -> 2.24 A, variac
  (360 Hz average) 2.29 -> 1.93 A; overshoot DC 38 -> 29 %, generator 49 -> 49 %, variac 45 -> 52 %. FL discrete stays
  better (0.60 / 0.83 / 0.57 A).
  The model-free laws are not in the firmware: out of the page's tests since 2026-12-18 (user), run by `model_free_study.m`.

Output: `results/<stamp>/` (`metrics.csv`: rise / settling time, overshoot,
steady-state error, phase spread, load voltage; `results.mat`; figures). Not tracked by git.
`ss_error_A` is the mean of the last 10 ms minus the reference: with `settling_ms` NaN the response is still moving
and it is not a steady-state error. `runs.mat`: `runs` (cell, case x run: the `simulate_converter` result, `t_dc` /
`IL_avg` the PWM-period averages, `est` what the controller used at the control rate: `t`, `IL`, `V_LV`, `V_HV`,
`IL_ref`, `D_bot`, `D_top`, `duty`), `rows` (the metrics table, same order), `P`, `best`, `settings`. Quick check at
the shared point without the generator pre-runs (minutes): a copy of the script with `V_op = 32.807; d0_op = 0.3056`
and `src = struct('DC', struct())` in place of the operating-point section (DC only; reproduces the full run).

The model's controller is *Controller > Control logic*, a MATLAB Function written as the
firmware control task (`Firmware/main/control_step.c`, called by `control.c`): measurements → Kalman filter (optional)
→ plant identification (R_L, VD, optional) → load identification (G, IDC, optional) →
current error and its integral (Tustin, anti-windup: integrate only while the duty is
inside its limits) → `switch` on the mode (open / PI / feedback linearization) → duty
clamp [0, 0.9] → dead-time compensation (complementary gating, simulation only). It runs at
`p.T_ctrl` (1 kHz) on the sensor + ADC signals. Modes (`pwm_mode`, set by `simulate_converter`
from `converter_mode`), the firmware's three: 0 boost, 1 buck, 2 complementary
(`PWM_MODE_COMPLEMENTARY`, synchronous-bridge law as `model.c`, valid for either power direction).
Where the load is, `ctrl.load_hv` (`controller_settings`, from `p`), drives the observer models,
the HV-current estimate and the load identification; the firmware fixes it per mode (LV only in
buck). The complementary mode with the load on LV (the Bidirectional with the source on HV) is
simulation only. Currents: the controller uses them as measured (LV -> switch node), flipped only
in the buck mode, as the firmware; references and results are in the source -> load direction, and
`ctrl.ref_sign` (-1 only for the Bidirectional with the source on HV) converts the reference. The Bidirectional's duty command (`p.d0`, `p.duty_profile`) is the low IGBT's,
and so is the firmware's complementary duty since 2026-12-16 (it was d_top: recordings before then hold 1 - d). Until 2026-12-03 the
Bidirectional with the source on HV was a mode 3 with its own (buck, non-synchronous) law and the current toward
the load.

| File | What it does |
|---|---|
| `current_control_test.m` | The best variation of each control method (PI, FL discrete; `docs = true`: the page's data) with each observer, or a study's run list (settings at the top: `plant` (any of `simulate_converter`, CasADi included), converters, side circuits, operating point, observers, identification, ADC noise, gains); metrics of both the plant and the controller (`tools/step_metrics`) and `rms_design_A` (RMS of the plant's current minus the designed FL response), `metrics.csv`, `best.csv` (best run of each method by each metric of `rank_by`), `runs.mat`, figures in the results folder (`docs = true`: also `docs/tests_data.js`, the control page's data). `only_runs` (labels or methods, e.g. `"PI"`) reruns some laws; `merge_from` (default `"latest"`) takes the others from the newest results folder of the same cases, so the best sets, figures and page data still cover every run. To add a controller: a law in `current_control_duty`, a mode in `controller_settings`, its gains in `current_control_gains` and its runs in the script |
| `pi_study.m`, `fblin_study.m`, `model_free_study.m` | The variations of each control method, each `current_control_test.m` with its own run list (same settings, metrics and figures; results in `results/pi_*`, `fl_*`, `modelfree_*`). PI: burst and DMA sampling (gains: `pi_design_sweep.m`). FL: continuous and discrete inversion, burst and DMA, with and without the prefilter. Both also with the algebraic estimator (`BlockAlgebraic`, y = a + bt on each DMA block) instead of the model Kalman filter: slower with the PI, not usable with the FL. Model-free (not in the firmware, DMA only): F constant, F linear, MF discrete, with FL and FL discrete as references |
| `controller/controller_settings.m` | Settings struct `ctrl` of the model's controller (mode, gains, reference, nominal model, observer / identification flags and settings from the firmware's `calibration.h`, `observer.c`). Default: open loop (what the GSSAM study uses). `Mode="FeedbackLinearizationDiscrete"` (control mode 2, simulation only): feedback linearization with the duty corrected so that the averaged model (the model Kalman's, exact over the 1 ms hold) reaches the commanded current change, `IL(k+1) - IL(k) = T_ctrl*u_IL` (Newton, 2 iterations; switches the load identification on). `Mode="ModelFree"` (control mode 3, simulation only, needs `p.adc_mode = "DMA"`): F of IL_dot = F + alpha*u estimated on each phase's DMA block of the last control period (all its readings under one duty; algebraic estimator, `ModelFreeF` `"Constant"` degree 1 | `"Linear"` degree 2, F at the middle of the next hold; `Mode="ModelFreeDiscrete"`: inverted over the hold, F constant only), F and the current error on the raw readings, alpha from the observer's V_HV when `Observer` is on, `ModelFreeAlpha` `"Measured"` | `"Fixed"` (at `ModelFreeVHV`). `ObserverMethod`: `"ModelKalman"` (default since 2026-12-08, the filter study's choice; with `LoadIdMethod="Kalman"` and `ModelKalmanSource="Auto"`, the rectifier model with a variac on LV: see below), `"Kalman"` (firmware), `"SavitzkyGolay"` or `"AlgebraicEstimator"` (sliding windows of `2*ObserverWindow + 1` samples, ultra-local model of degree `ObserverOrder`, `../observers/derivative_filters`; simulation only, out of the filter comparisons), `"ModelKalman"` (one Kalman filter on the averaged converter model with the applied duty, x = [IL; V_LV; V_HV] plus the sensor RC outputs, load current G·V_load + IDC from the load identification (Kalman by default, or the firmware's Adam), exact discretization every period; `ModelKalmanQ` process noise, measurement noise from the ADC noise of `p`; simulation only), `"BlockAlgebraic"` (2026-12-08, needs `p.adc_mode = "DMA"`: algebraic estimator on each channel's DMA block of the last control period, value and derivative at the control instant; simulation only). The model-free law uses the raw DMA readings for F and the current error; the observer (when on) gives only alpha's V_HV (2026-12-09). ADC sampling: `p.adc_mode` = `"Burst"` (firmware) or `"DMA"` (`p.f_dma` = 40 kHz per channel, the channels in turn; the controller gets the blocks, `ctrl.adc_block` readings; simulation only) |
| `controller/control_task.m` | The controller algorithm (one update of the firmware control task, state in persistent variables), written as `Firmware/main`: the loop of `control_step.c` in the same order, one local function per C function with its name (`kf_update_states`, `plant_id_update`, `model_estimate_i_high`, `adam_update`, `duty_open` / `duty_pi` / `duty_fb_lin` (the laws: main-switch duty, affine in the error integral), `pwm_update_duty`, ...), then the simulation-only ones (other observers, model-free law, bumpless start); the dead-time compensation is outside, `controller/dead_time_compensation.m` (block *Dead-time compensation* between the Controller and the Plant); differences from the firmware marked "Firmware:". The *Control logic* block only calls it, and `simulate_converter(p, Plant="CasADi")` runs the same function, so both always use the same code (`clear control_task` before a run outside Simulink) |
| `controller/firmware/` | The firmware's own C control core as a MEX: `firmware_control_task.m` (interface of `control_task`; the C state resets with `clear firmware_control_task`), `build_firmware_control.m` (one binary per PWM mode and control rate from `Firmware/main/control_step.c`, `gains.c`, `model.c`, `observer.c`, `optim.c`; `Board=true`: every choice as `control_config.h` has it, for the emulated bench; rebuilt when a source changes; binaries git-ignored), `firmware_control_mex.c` (gateway). `control_task` passes each period to it when `ctrl.code = 1` (`simulate_converter(..., ControllerCode="Firmware")`, any plant) |
| `compare_filters.m` | The observer study (remade 2026-12-08), open loop: one Boost run per LV source (generator at 3464 rpm, variac; same no-load V_LV 43.9 V; HV resistor 5 Ω) and control rate (1, 2 kHz) on the GSSAM, duty staircase 0.3 → 0.7 → 0.3 (20 ms ramps); the waveforms with the ripple and the true PWM-period averages saved (`data.mat`; `load_data=` reruns offline); ADC samples made offline per sampling (burst of 4, or the DMA mean at 40 kHz per channel, `tools/filter_adc_sample`); the filters ADC / KF (load current a state) / KF + load ID / KF + source model + load ID / KF + balance run through `control_task`; signals IL1, V_LV, V_HV, I_load as values and derivatives (the derivative reference: period average, then the centred difference over one control period); metrics (`tools/filter_metrics`) bias, noise, step RMS, delay per duty change, and `ise_norm` = (1/T)∫e² dt over the run with `rms_run` = its root (`metrics.csv`, `metrics_steps.csv`); figures per rate, source, signal and sampling (a row per filter: estimate and error over the whole run), and `load_current_*` (option 1 vs 2); `docs = true` copies them to the observers page. Observers page `#study` |
| `pi_design_sweep.m` | PI design sweep (crossover x PI phase) at the DC test point: linear loop (margins, poles, settling) and the candidates in closed loop (PWL since 2026-12-18); `results/pi_sweep_*`, figure `docs/img/pi_sweep.png` (`docs/pi.html`). Chose 180 Hz / -60 deg (2026-12-09) |
| `compare_dma_noise.m` | Burst vs DMA mean against the ADC noise (3 / 12 / 24 counts) over 5 noise seeds: generator, KF + load ID, 1 kHz, offline on the study's `data.mat` (`results/dma_noise_*`; `docs = true`: the page's figure). Observers page `#adcnoise` |
| `tools/current_control_gains.m` | Gains of a law (frequency response or pole placement); `current_control_test` designs every source's gains at the DC source's point |
| `tools/current_test_point.m` | `p` at a test operating point (source voltage, load resistor for `IL_ref`, `f_ctrl`) |
| `tools/filter_scorecard.m` | `filter_scorecard(result_dir, page)`: from one `compare_filters` run's `metrics.csv` writes the observers page's "Best options" block (between the `scorecard` markers): a switch picks the criterion that chooses the winner (IL1 step error, IL1 or V_HV √(ISE/T)); per criterion the best option per source and rate and one scorecard per rate (KF + balance left out) |
| `tools/filter_adc_sample.m` | ADC samples of a `compare_filters` run per sampling (burst, DMA mean), sensor RC and noise per reading; optional noise seed |
| `tools/filter_metrics.m` | Per duty change: noise before it, RMS error during the ramp and 10 ms after, 63 % delay |
| `tools/loaded_start.m` | Loaded start of an AC source: open-loop pre-runs at `p.d0` until the mean source-bus voltage settles; sets `p.V_src_start` and `p.src_op` (the source's Simscape state at the end of the pre-run; `simulate_converter` starts from both) |
| `tools/step_metrics.m` | Step response of a run: the plant's true phase-mean current (PWM-period averages) and what the controller used (`res.est`, 5 ms moving mean, noise variances) |
| `tools/plot_control_results.m` | Figures of closed-loop runs (plant vs controller, or several controllers: what each used, or with `PlantAverage=T` the plant's signals averaged over T; `current_control_test` draws each ADC sampling in its own image, `*_burst_*` / `*_DMA_*`); the current plots always show the designed FL response (gains `Expected=[Kp Ki]`, default the first FL / model-free run's) |
| `tools/write_tests_data.m` | Data of the control pages' test widget (`docs/tests_widget.js`): `docs/tests_data.js` (main page), `pi_data.js`, `fblin_data.js`, `model_free_data.js` (each study's, with `docs = true`): each source's metrics per run and the time series the page plots |
| `tools/plant_average.m` | The plant's true signal (GSSAM dense output when logged) averaged over T, centred: the comparison figures (`PlantAverage`) and the page's series |
| `tools/expected_current.m` | Designed response of the feedback linearization (perfect cancellation, PI zero cancelled by the prefilter): `Ki/(s^2 + Kp s + Ki)` on the reference, black dotted in the current figures of `current_control_test`; with `false` (no prefilter) `(Kp s + Ki)/(s^2 + Kp s + Ki)`, gray dotted |

## Controller on a CasADi plant

`current_control_test.m` with `plant = "CasADi"` runs the firmware controller (`control_task`, the code of the
Simulink block) on an averaged plant integrated with CasADi (`simulate_converter(p,
Plant="CasADi")`: averaged model, order 0 of `interleavedConverterModel`, component values from
the data dictionaries, load resistor, sensor RC filters; CVODES over one control period with the
duty held; it also returns the controller's estimates per period, `res.x_est`, `res.theta_load`,
`res.theta_sys`): no ripple and no dead time (the
controller gets `t_dead = 0`, as with the GSSAM plants), ADC noise as `sensor_noise`
(`p.var_*/p.adc_samples`, `adc_noise = false` to switch it off). Without noise it reproduces the
switching study at 2 kHz (`results/20261129_220457`): overshoot / settling, e.g. boost
feedback linearization 6.2 % / 66 ms (switching 7.3 % / 73 ms), buck PI 0 % / 130 ms (0 % /
130 ms). With the ADC noise placeholder (3 counts) the feedback linearization moves the boost
current by about ±1 A: its feed-forward of the measured voltages passes their noise to the duty.

`ControllerCode="Firmware"` (any plant: CasADi and the Simulink ones) runs the firmware's C code instead of
`control_task`'s MATLAB (same plant, same measurements; `res.controller_code`): `simulate_converter` sets
`ctrl.code = 1` and `control_task` passes each period to the MEX (in the Controller block through
`coder.extrinsic`), so one test script runs both. The gains, model values and Kalman noise come from `ctrl` (PI:
Kp = `Kp_i`, Ti = `Kp_i/Ki_i`; closed loop needs both > 0); what the firmware lacks is warned and ignored
(other observers, Kalman load ID, reference prefilter, bumpless start, discrete inversion) or refused
(model-free law, DMA blocks). Checked 2026-12-10 on the Boost (DC LV, 5 Ω HV), Kalman observer:
open loop identical (plant current within 1e-6 A); feedback linearization within 0.14 A (6.9 vs 7.0 A
with the reference at 8 A, both); PI (designed gains, 180 Hz / -60 deg) 8.02 vs 8.04 A. Bidirectional
(CasADi): PI 8.02 vs 8.04 A. 2026-12-10, every plant (CasADi, GSSAM_expint, Simscape, SPS) and converter:
open loop and PI match, the FL laws give the same duty to 1e-7 (`findings.md`, *Code comparison on every plant*); rerun 2026-12-18 with
the firmware's `kf` and `mkf` (`findings.md`, *Control page rerun*): FL needs `mkf`. The
start differs by design: `control_task` preloads the integrator (bumpless), the firmware starts at duty 0 as on
the bench (`findings.md`, *Firmware C code in the simulation*).

CasADi is not in the repository (~260 MB, a different build per OS / MATLAB). The scripts
call `setup_casadi` (`../common/`), which finds it on the path, in the folder saved on that
machine (`getpref("Conversores", "casadi_path")`), in `CASADI_PATH`, or in
`~/Documents/casadi-*`, and saves what it found. On a new machine: download the MATLAB build
from https://web.casadi.org/get/ and run `setup_casadi("<folder>")` once.

Currents in the controller are in the control direction: as measured (LV → switch node) in the
Boost and the Bidirectional, toward the load in the Buck (the sign of the GSSAM buck states).

## The observers' dataset

`../observers/observer_dataset.m` (since 2026-12-05) simulates the dataset of the observer tests; see `../observers/README.md`.

## Measurement filters (compare_filters)

2026-12-05 (`results/filters_20261205_104416`): Boost, V_LV 43.9 V (DC; generator at 6000 rpm, before the 2026-12-07 EMF fix: now 3464 rpm at the same voltage; generator rerun on its own: `results/filters_gen_20261207_*`, observers page;
variac), R_load 5 Ω, open-loop duty 0.3 → 0.7 → 0.3 in 20 ms ramps, ADC noise 12 counts (mean of
4), 1 kHz, GSSAM_expint. Mean over the 8 changes, IL1 [A], DC / generator / variac:

| Filter | IL1 noise (10 ms before) | IL1 error (ramp + 10 ms) |
|---|---|---|
| ADC sample | 0.094 / 0.094 / 3.1 | 0.24 / 0.16 / 2.8 |
| Kalman (the firmware's calibration.h until 2026-12-18) | 0.054 / 0.020 / 7.4 | 3.6 / 0.94 / 7.4 |
| Kalman, Q ×100 (calibration.h since 2026-12-18: `KalmanQScale` 1) | 0.058 / 0.058 / 5.3 | 0.73 / 0.19 / 4.8 |
| Savitzky-Golay (2×6 ms) | 0.030 / 0.030 / 6.8 | 2.1 / 0.45 / 6.4 |
| Algebraic (2×6 ms) | 0.029 / 0.029 / 8.2 | 2.3 / 0.51 / 7.6 |
| Model Kalman | 0.027 / 0.051 / 2.8 | 0.19 / 0.12 / 2.5 |
| Model Kalman + plant ID | 0.045 / 0.051 / 2.7 | 0.27 / 0.12 / 2.5 |

The model-based Kalman filter is the only one with less noise than the ADC and no lag; its
source-voltage process noise is 0.05 V for AC sources (0.0005 V for DC: with that it drifted
up to 10 V from the generator's sag). Variac: the 360 Hz ripple sampled at 1 kHz aliases; every
filter's "noise" is that ripple, and the plant identification drifts on it (V_HV estimate
+10 V). A first-order low-pass at 100 Hz, added for the variac only (`results/filters_20261205_112052`):
IL1 6.2 / 5.7 A, between the window filters and the model Kalman (scored against the aliased average).
The variac's reference is now `y_dc` averaged over one rectifier ripple period (1/360 s, centred;
the controller does not act on that ripple; `results/filters_20261205_112755`). IL1 noise / error:
algebraic 0.41 / 1.8 A, Savitzky-Golay 1.1 / 1.9, low-pass 100 Hz 2.5 / 2.5, firmware Kalman
0.68 / 3.2, ADC 7.4 / 6.7, model Kalman 8.1 / 7.3 (it predicts the ripple from the measured source
voltage). Closed loop (current_control_test, 12 V, 16 A step, 2.5 Ω, same day): the PI with
Savitzky-Golay or algebraic saturates (their delay at the PI's 100 Hz crossover); the feedback
linearization with the model Kalman has the smallest overshoot (DC 14 % vs 64 % on the ADC
sample) and steady error (-0.14 A vs -0.38 A).

Since 2026-12-06 the filter study is open loop only (it looks for the best state estimate; the closed-loop runs of
2026-12-05 are kept in `results/` as data). Figures and metrics with the 3 filters left (ADC, Kalman, model Kalman; plant ID evaluated separately), redrawn from the
114101 samples: `results/filters_20261206_111607`. Since the ADC sampling study (2026-12-06, DMA vs the firmware's
burst, observers page "ADC sampling"): `results/filters_20261206_121040`, with the ripple in the samples. DC, model
Kalman, IL1 noise / step [A]: burst 0.030 / 0.20, DMA 100 kHz + SG 0.017 / 0.12; DMA at 20 kHz (= f_PWM) keeps the
ripple as a bias, the block mean lags 0.5 ms. With V_LV in the DMA scan and 40 / 60 kHz added (samples rebuilt from
121040's waveforms): `results/filters_20261206_124433`; 40 kHz per channel (200 kS/s for 5 channels) gets most of
the gain (DC, model Kalman + SG: 0.021 / 0.10). Mean vs SG mean at 40 / 60 kHz: `results/filters_20261206_132835` (within 3 %). Since 2026-12-07 only the DMA mean is kept (the average is the quantity wanted): `results/filters_20261207_150544`; figures per sampling (burst / DMA 40 kHz mean, chosen by a switch on the observers page): `results/filters_20261207_151610`.

Earlier run, 2026-12-01: open-loop duty step 0.38 → 0.62, ADC noise 3 counts (mean of 4), 2 kHz
(`results/filters_20261201_162218`, data from `filters_20261201_155146`). Noise = std of the
error in steady state; step = RMS error in the 10 ms after the step (boost / buck):

| Filter | IL1 noise | IL1 step | load-side V noise | load-side V step |
|---|---|---|---|---|
| ADC sample | 0.026 / 0.026 A | 3.0 / 3.4 A | 0.068 / 0.045 V | 0.50 / 0.58 V |
| Kalman (per signal, firmware) | 0.040 / 0.010 A | 24 / 14 A | 0.052 / 0.022 V | 6.5 / 4.8 V |
| Low-pass 200 Hz | 0.014 A | 11 / 9.5 A | 0.033 / 0.022 V | 2.1 / 2.0 V |
| Low-pass I 200 Hz, V 100 Hz | 0.014 A | 11 / 9.5 A | 0.021 / 0.015 V | 3.9 / 3.2 V |
| Low-pass 25 Hz | 0.009 / 0.004 A | 26 / 15 A | 0.006 V | 9.9 / 6.5 V |
| Model Kalman | 0.019 / 0.021 A | 0.14 / 0.55 A | 0.011 / 0.005 V | 0.06 / 0.94 V |

Only the model-based filter removes noise without lag: it predicts the step from the duty,
and with the sensor RC in its model it estimates the current ahead of the lagging ADC
sample. Without the RC states its source-voltage estimate dipped 0.7 V at the step. Its buck
voltage error comes from discontinuous conduction after the current peak (the averaged
model is continuous-conduction only). At 10 kHz (`filters_10kHz_20261201_160718`) the
low-pass filters remove about √5 more noise for the same lag, and the per-signal Kalman
(covariances per update) becomes about as good as the 200 Hz low-pass.

Load of the model-based filter (2026-12-01, same data): first a random-walk load current
(the table above); now I_load = G·V_load + IDC with [G, IDC] from the Adam load
identification of the firmware (`load_id_update`), on the differences of the estimates.
With the firmware rates (`alpha_load = [1, 100]·Ts`) G and IDC are not separable while the
voltage is constant: IDC takes the load current and G drifts to 0 (boost) / 0.43 S (buck,
true 0.625); the boost load-voltage noise rises to 0.048 V. With both rates ÷10, now the
default (`controller_settings`, and the firmware's `observer.c`; the old rates were
calibrated for another inductance), the boost gives 0.014 V and the right load current at
the end (G 0.141 S, true 0.156).
Source voltage in the model-based filter: a random walk (`ModelKalmanQ(2)`). Through the
model it is correlated with the currents, so a current prediction error at a duty step
(per-phase PWM latch, gate delay, switch resistances: not in the model) moved it: 0.10 V
dip in the boost at 0.002 V per update. Default now 0.0005 V: dip 0.047 V (below the ADC's
own step error), voltages cleaner (boost V_HV noise 0.0055 V); it tracks real source
changes more slowly (~50 ms alone). `results/filters_20261201_171636`.
Generator source (2026-12-07, simulation only): `ModelKalmanSource="Rectifier"` replaces the random walk by
the rectifier's continuous-conduction average model (`generation_system`): states i_g (bridge current) and
V0 (no-load voltage, a random walk, `ModelKalmanSourceQ`), L_eq i_g' = V0 - R_eq(V0) i_g - V_LV,
C_LV V_LV' = i_g - I_LV, R_eq = 2 R_s + 2 R_on + 3 w L_s/pi with w from V0 (linearized every period:
extended Kalman). `compare_filters` filter "Model Kalman + rectifier" (generator only):
`results/filters_genrect_20261207_*` (offline on the `filters_gen_20261207_*` runs): current noise -30 %,
voltage steps -20 to -40 % at 1-2 kHz, current step error +0-27 %.
Variac (same option): C_LV V_LV' = I_g(V_LV, A) - I_LV, I_g the inverse of the peak-charging mean curve
(`common/rectifier_peak_ideal`, normalized: V + 2 Vf + R I = A phi(I/(C w A))), A a random walk; the curve's
360 Hz ripple is measurement noise for V_LV and (across L) the currents. `results/filters_varrect_20261207_*`
(offline on the 2026-12-06/07 variac runs): against the 360 Hz average, current noise 0.04-0.25 A (others
3.8-8.2 A), V_LV step 0.19 V, V_HV 0.21 V at 1 kHz burst, but the current reads 1.5-2.6 A low (the load
identification's conductance sets it). `ModelKalmanCurrentRipple` (default 1) scales the currents' ripple noise:
`results/filters_varripple_20261207_*` (1 / 0.5 / 0.25 / 0.1 / 0.03 / 0): smaller scales cut the bias but raise the
current noise and, at 1-2 kHz, move the error to V_HV; x0.25 works at 4-5 kHz (bias -0.25 A, noise ~1 A).
Load identification by Kalman filter (2026-12-07, simulation only): `LoadIdMethod="Kalman"` (the default since 2026-12-08; "Adam" is the
firmware's), [G; IDC] a random walk (`LoadIdKalmanQ` [0.02 S, 1 A] per sqrt(s)) on I_load = G V_load + IDC
(`LoadIdKalmanR` 10 A; the derivative row of the Adam regression left out: correlated noise drove G to 0).
`results/filters_loadkfr_20261207_*` (R 3 / 10 A), `filters_loadkf_20261207_*` (R 1 A: diverged with the variac):
no more load-ID failure with the variac at 2-5 kHz (V_HV step 0.36-0.39 V), variac + rectifier current bias -0.4 to
+0.4 A except +1.6 A at 4 kHz (Adam -1.5 to -2.6 A), generator V_HV step at 1 kHz 0.69 -> 0.15 V; DC even.
Plant identification (R_L, VD; firmware `plant_id_update`, Adam `[0.08, 0.1]·Ts`) with the
model-based filter, same data: the simulated plant has the nominal R_L, VD, so there is
nothing to correct; the identification drifts slightly (R_L 0.096 Ω, VD 0.791 V after
0.1 s) and the voltage biases grow (boost load side 0.006 → 0.047 V). The current bias
(+0.02–0.04 A) is the ripple sampling offset, not a parameter error. With wrong nominal
values in the filter (R_L 0.15 Ω, VD 1.0 V) the source voltage is biased by 0.35–0.42 V and
the step errors grow 2–10×; the identification moves the right way but at the firmware rates
only by 0.005 Ω / 0.01 V in 0.1 s (≥ 2 V/s would be needed to matter here).
Plant identification with the model-based filter now regresses on the *measured* voltages
(`control_task`): on the filter's estimates it drifted (R_L 0.5 Ω, VD 1.7 V at 100× the
rates), because the filter's source voltage absorbs an R_L / VD error. With the measured
voltages, filter started at R_L 0.15 Ω / VD 1.0 V (true 0.1 / 0.8) on the switching data:
source-voltage bias 0.42 → 0.007 V (boost) in 0.1 s at the firmware rates. Long run on the
CasADi plant (`results/plant_id_casadi_20261201`, plant R_L 0.13 Ω / VD 1.0 V, filter
starting at the nominal 0.1 / 0.8, duty steps every 2 s, 10 s): R_L and VD separate only at
operating-point changes (one operating point fixes only R_L·IL + VD·(1−d)); at the firmware
rates they reach 0.141 / 0.872 after 10 s (voltage biases 0.02–0.04 V), at 10× 0.132 / 0.996
(biases ≤ 0.004 V; identification off: 0.11–0.17 V).
30 s boost run, same setup (`results/plant_id_casadi_30s_20261201`): at the firmware rates
R_L / VD reach 0.135 Ω / 0.937 V after 30 s (biases 0.014–0.018 V); at 10× they are within
0.01 Ω / 0.05 V of the truth after 5 s and then wander around it (0.126 Ω / 1.02 V at the
end) with voltage biases below 0.001 V; off: 0.12–0.16 V.
Same test on the GSSAM (order 3, exact step; `results/plant_id_gssam_30s_20261201`; duty
profile `p.duty_profile`, a step every 2 s): the GSSAM has the nominal 0.1 Ω / 0.8 V, the
filter starts at 0.13 / 1.0. Identification off: voltage biases 0.12–0.16 V; firmware rates:
VD still 0.87 V after 30 s (biases 0.012–0.019 V); 10×: R_L 0.094 Ω / VD 0.824 V (the GSSAM's
switch resistances and gate delay make its equivalent values differ slightly from nominal),
biases ≤ 0.002 V. Same conclusion as the CasADi run.
**Plant-identification rates are now 10× the first ones** (`controller_settings`
`plant_alpha = [0.8, 1.0]·T_ctrl`, and `alpha_sys` in `Firmware/main/observer.c`), from these
runs. In the runs below "×1" means the first rates.
Buck, same tests (CasADi and GSSAM results in the same folders, `*_buck.*`). CasADi (plant
0.13 Ω / 1.0 V, filter from 0.1 / 0.8): off: voltage biases 0.15–0.17 V; ×1: R_L 0.143 Ω /
VD 0.891 V after 30 s, biases 0.016–0.017 V; ×10: 0.123 Ω / 1.04 V (wanders around the
truth, as in the boost), biases < 0.001 V. GSSAM (nominal 0.1 / 0.8, filter from
0.13 / 1.0): off: biases 0.15–0.17 V; ×1: 0.086 Ω / 0.908 V, biases 0.012–0.014 V; ×10:
0.083 Ω / 0.914 V, biases ≤ 0.003 V. In the buck GSSAM the identified values don't settle on
one pair: they switch with the duty (R_L 0.08 / 0.09 Ω, VD 0.91 / 0.96 V at the two
operating points), the averaged model's buck error (see `gssam/README.md`, error near zero
current) taken up by the equivalent R_L / VD. The voltages stay unbiased; after each duty step
the load-side error peaks at about 0.08 V for ~0.5 s while the parameters move.
