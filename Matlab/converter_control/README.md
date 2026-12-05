# Converter control – closed-loop simulation

Equations of the control laws (PI, feedback linearization), their gains and the closed-loop tests:
[`docs/index.html`](docs/index.html). Its test figures: `current_control_test.m` with `docs = true` (both laws, 12 V DC
or variac + rectifier source, setting `sides.LV`, 2.5 ohm; `test = "ModelFree"`: the FL and the four model-free variants, `<src>_modelfree_compare_*.png`, alpha measured vs fixed `<src>_modelfree_alpha_compare_*.png` and `metrics.csv` (rise, overshoot, 2 % settling on a 5 ms moving mean; variances of the raw phase-U current and duty); `test = "ModelFreeWindow"`: window sweep 2-50 periods of both estimators, `<src>_modelfree_window_*.png`) with `tools/plot_control_results.m`: per law, the true plant signal (ripple included), what the
controller used (`res.est` of `simulate_converter`) and the reference over the duty; comparing laws, only what
each controller used and its duty.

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
| ModelFree (simulation only) | `controlLawModelFreeExpr`, `modelFreeEstimatorCoeffs` | `ModelFree_duty`, `ModelFree_alpha_*` (the FL's gains) |

Test: start in the open-loop steady state of `p.d0`, the controller holds that current
(bumpless start: the integrator is preloaded), then the reference steps to `IL_ref` per
phase at 20 ms (`ctrl.IL_ref_profile`, `controller_settings(..., IL_ref=, t_ref=)`). Operating point: LV 24 V, HV 48 V (Boost and Bidirectional by default: source on
LV, load on HV; Buck: source on HV, load on LV), load resistor sized for these voltages at
`IL_ref`; `t_end` = 0.3 s.

Gains (`design.method` in the script):

- `"FrequencyResponse"` (default): the crossover + phase-margin method of
  `../external/cascaded_PI_Bacon/PI_design.m` (`../control_design/lib/piGainsFrequencyResponse.m`),
  on each law's own plant, with the half-sample ZOH of the 1 kHz controller and the sensor RC
  filter (`p.f_sensor`, 1 kHz):
  - feedback linearization: the linearized loop `1/s`; fc = 100 Hz, PM = 60°.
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
    stable up to fc ≈ 5 Hz. In both, the current settling is set by the plant's own load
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
- `"PolePlacement"`: the generated gain functions of `../control_design` (ts, ζ). Their PI
  assumes a frozen load-side voltage, wrong here: the PI barely moves (study 2026-11-29).

Output: `results/<stamp>/` (`metrics.csv`: rise / settling time, overshoot,
steady-state error, phase spread, load voltage; `results.mat`; figures). Not tracked by git.

The model's controller is *Controller > Control logic*, a MATLAB Function written as the
firmware control task (`Firmware/main/control.c`): measurements → Kalman filter (optional)
→ plant identification (R_L, VD, optional) → load identification (G, IDC, optional) →
current error and its integral (Tustin, anti-windup: integrate only while the duty is
inside its limits) → `switch` on the mode (open / PI / feedback linearization) → duty
clamp [0, 0.7] → dead-time compensation (complementary gating, simulation only). It runs at
`p.T_ctrl` (1 kHz) on the sensor + ADC signals. Modes (`pwm_mode`, set by `simulate_converter`
from `converter_mode`), the firmware's three: 0 boost, 1 buck, 2 complementary
(`PWM_MODE_COMPLEMENTARY`, synchronous-bridge law as `model.c`, valid for either power direction).
Where the load is, `ctrl.load_hv` (`controller_settings`, from `p`), drives the observer models,
the HV-current estimate and the load identification; the firmware fixes it per mode (LV only in
buck). The complementary mode with the load on LV (the Bidirectional with the source on HV) is
simulation only. Currents: the controller uses them as measured (LV -> switch node), flipped only
in the buck mode, as the firmware; references and results are in the source -> load direction, and
`ctrl.ref_sign` (-1 only for the Bidirectional with the source on HV) converts the reference. The Bidirectional's duty command (`p.d0`, `p.duty_profile`) is the low IGBT's;
`control_task` turns it into the firmware's complementary duty (d_top = 1 - d). Until 2026-12-03 the
Bidirectional with the source on HV was a mode 3 with its own (buck, non-synchronous) law and the current toward
the load.

| File | What it does |
|---|---|
| `current_control_test.m` | Every closed-loop test (settings at the top: `test` "Laws" / "ModelFree" / "ModelFreeWindow", `plant` (any of `simulate_converter`, CasADi included), converters, side circuits, operating point, observers, identification, ADC noise, gains); metrics of both the plant and the controller (`tools/step_metrics`), `metrics.csv`, `runs.mat`, figures (`docs = true`: the control page's). To add a controller: a law in `current_control_duty`, a mode in `controller_settings`, its gains in `current_control_gains` and its runs in the script |
| `controller/controller_settings.m` | Settings struct `ctrl` of the model's controller (mode, gains, reference, nominal model, observer / identification flags and settings from the firmware's `calibration.h`, `observer.c`). Default: open loop (what the GSSAM study uses). `Mode="ModelFree"` (control mode 3, simulation only): F of IL_dot = F + alpha*u estimated on the last `2*ModelFreeWindow` periods (default 25), `ModelFreeEstimator` `"Algebraic"` | `"SavitzkyGolay"`, `ModelFreeAlpha` `"Measured"` | `"Fixed"` (at `ModelFreeVHV`). `ObserverMethod`: `"Kalman"` (firmware), `"SavitzkyGolay"` or `"AlgebraicEstimator"` (sliding windows of `2*ObserverWindow + 1` samples, `../observers/derivative_filters`; simulation only), `"LowPass"` (first-order digital low-pass on every signal, `LowPassCutoff` for the currents (default 200 Hz) and `LowPassCutoffV` for the voltages (default the same); simulation only), `"ModelKalman"` (one Kalman filter on the averaged converter model with the applied duty, x = [IL; V_LV; V_HV] plus the sensor RC outputs, load current G·V_load + IDC from the firmware's Adam load identification, exact discretization every period; `ModelKalmanQ` process noise, measurement noise from the ADC noise of `p`; simulation only) |
| `controller/control_task.m` | The controller algorithm (one update of the firmware control task, state in persistent variables), written as `Firmware/main`: the loop of `control.c` in the same order, one local function per C function with its name (`kf_update_states`, `plant_id_update`, `model_estimate_i_high`, `adam_update`, `duty_open` / `duty_cascade` / `duty_fb_lin` (the laws: main-switch duty, affine in the error integral), `pwm_update_duty`, ...), then the simulation-only ones (other observers, model-free law, bumpless start, dead-time compensation); differences from the firmware marked "Firmware:". The *Control logic* block only calls it, and `simulate_converter(p, Plant="CasADi")` runs the same function, so both always use the same code (`clear control_task` before a run outside Simulink) |
| `compare_filters.m` | The observers' filtering only, without the loop: one open-loop switching run per converter (`simulate_converter`, its `res.adc`) (duty step, ADC noise on) saves the ADC samples and the true PWM-period averages (`data.mat`); every filter then runs offline on them through `control_task` (noise left in steady state, error and lag after the step) |
| `tools/current_control_gains.m` | Gains of a law (frequency response or pole placement) |
| `tools/current_test_point.m` | `p` at a test operating point (source voltage, load resistor for `IL_ref`, `f_ctrl`) |
| `tools/step_metrics.m` | Step response of a run: the plant's true phase-mean current (PWM-period averages) and what the controller used (`res.est`, 5 ms moving mean, noise variances) |
| `tools/plot_control_results.m` | Figures of closed-loop runs (plant vs controller, or several controllers) |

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

Open-loop duty step 0.38 → 0.62, ADC noise 3 counts (mean of 4), 2 kHz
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
