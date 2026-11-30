# Converter control – closed-loop simulation

## Current-control comparison on the switching model

`compare_current_control.m` runs `../simulink/interleaved_3ph_converter.slx` (Simscape plant, through
`../gssam/simulate_switching.m`) for every converter (Boost, Buck, Bidirectional) with each
current-control law derived in `../control_design`:

| Law | Derivation | Generated (control_design/generated) |
|---|---|---|
| PI | `controlLawPICurrentExpr` | `PICurrent_duty`, `PICurrent_gains_*` |
| FeedbackLinearization | `controlLawFeedbackLinearizationExpr` | `FeedbackLinearization_duty_*`, `FeedbackLinearization_gains` |

Test: start in the open-loop steady state of `p.d0`, the controller holds that current
(bumpless start: the integrator is preloaded), then the reference steps to `IL_ref` per
phase at `p.t_step`. Operating point: LV 24 V, HV 48 V (boost: source on LV, load on HV;
buck / bidirectional: source on HV, load on LV), load resistor sized for these voltages at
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
    238 ms); buck / bidirectional reach 5 A on average but with a sustained irregular
    ±0.4 A oscillation that the averaged model with the same gains does not show (smooth,
    5.00 A): the phase-current ripple (~7.5 A p-p) passes the 1 kHz sensor filter
    (~1/20) and is sampled at 1 kHz, and the strong PI integral reacts to it.
    Study 2026-11-29 at 2 kHz (`f_ctrl = 2e3`, `observers = ["None", "Kalman"]`,
    `results/20261129_220457`): with the ADC samples every case settles without
    oscillation (PI 130–250 ms, feedback linearization 7–15 % overshoot, 73–93 ms); the
    firmware Kalman filter (calibration.h covariances) makes buck / bidirectional unusable
    (PI: sustained ±0.7 A oscillation; feedback linearization: slow ~6 Hz oscillation,
    not settled) and the boost feedback linearization overshoot 46 %.
- `"PolePlacement"`: the generated gain functions of `../control_design` (ts, ζ). Their PI
  assumes a frozen load-side voltage, wrong here: the PI barely moves (study 2026-11-29).

Output: `results/<stamp>/` (`metrics.csv`: rise / settling time, overshoot,
steady-state error, phase spread, load voltage; `results.mat`; figures). Not tracked by git.

The model's controller is *Controller > Control logic*, a MATLAB Function written as the
firmware control task (`Firmware/main/control.c`): measurements → Kalman filter (optional)
→ plant identification (R_L, VD, optional) → load identification (G, IDC, optional) →
current error and its integral (Tustin, anti-windup: integrate only while the duty is
inside its limits) → `switch` on the mode (open / PI / feedback linearization) → duty
clamp [0, 0.7] → dead-time compensation (bidirectional, simulation only). It runs at
`p.T_ctrl` (1 kHz) on the sensor + ADC signals.

| File | What it does |
|---|---|
| `compare_current_control.m` | The comparison (settings at the top). To add a controller: a law in `current_control_duty`, a mode in `controller_settings`, its name in `laws` and its gains in `law_gains` |
| `controller/controller_settings.m` | Settings struct `ctrl` of the model's controller (mode, gains, reference, nominal model, observer / identification flags and settings from the firmware's `calibration.h`, `observer.c`). Default: open loop (what the GSSAM study uses). `ObserverMethod`: `"Kalman"` (firmware), `"SavitzkyGolay"` or `"AlgebraicEstimator"` (sliding windows of `2*ObserverWindow + 1` samples, `../observers/derivative_filters`; simulation only) |
| `controller/current_control_duty.m` | The laws, written as in `control.c` (main-switch duty, affine in the error integral). Checked against the generated functions |

Currents in the controller are in the control direction: boost as measured (LV → switch
node), buck / bidirectional toward the load (the sign of the GSSAM buck states).

## One run and the observers' dataset

`script_converter_control.m` runs `../simulink/interleaved_3ph_converter.slx` once (Simscape
plant, `simulate_switching`) with a Controller from `controller_settings` (default open loop),
plots the ideal signals and the ADC samples, and (`save_data = true`) overwrites
`data/boost_data.mat`, used by `../observers/`: `IL_m`, `LV_m`, `HV_m` (ADC samples every
`Ts = p.T_ctrl`, times `td`), `IL`, `LV`, `HV`, `I_load` (ideal, times `tc`). The committed
`boost_data.mat` is still the dataset of the former `boost_control` model (3 s, load steps); the
older controller code it used (`controller/controller_0107.m`, `matlabfunction_0207_ukf.m`) is
kept but no longer called; `controller_mtlbfun.m` is used by `../observers/test_observer.m`.
