# Task Plan: Conversores backlog

Open work of the project (replaces `TODO.md` since 2026-12-05). Item numbers (#N) are kept from
`TODO.md`, so older references ("TODO.md item 2") map to #2 here. Details and evidence of each
item: `findings.md`; finished work: `progress.md`.

## Goal

A validated simulation of the interleaved 3-phase converter (GSSAM + switching plants + firmware
controller) that matches the bench, ready to move control laws to the firmware.

## Next Step

Filter chosen (user, 2026-12-08): model-based Kalman + Kalman load identification; with the variac also the rectifier
source model (removes the 360 Hz ripple). Next: check it closed loop and in the Simulink Controller block (findings,
Untested), the ~7 % low load current of the load identification, then the firmware port.

## Current Phase

Phase 2

## Phases

### Phase 1: Review fixes of the 2026-12-03 change (converters, profiles, model-free)

- [x] AC sources (Generator, Variac) allowed on either side (user, 2026-12-05)
- [x] One list of source circuits (`common/source_circuits.m`)
- [x] `ismember(p.hv_circuit, "DC")`: now `ismember(..., source_circuits())` (covers AC sources on HV)
- [x] TODO.md -> task_plan.md / findings.md / progress.md
- [x] CLAUDE.md trimmed
- **Status:** complete

Deferred: the duty conversion in `control_task` (`model_duty`, the `1 - d_cmd` at the top): the user
will rewrite it later (#20).

### Phase 2: GSSAM at zero current (DCM study)

- [ ] #1 Zero current not modelled (main averaged error after the step); validity flag meanwhile
- [ ] #2 DCM modelling study: buck third interval (d2), Bidirectional A(d_eff, delta), cost, validation
- [ ] #5 Ripple error right after the step rose with the new duties (probably #1/#2)
- [ ] #6 Bidirectional (source HV) residual at R_load = 0.5 Ohm
- [ ] #18 Dead-time edge shift with zero crossings (per-edge model, with #2)
- **Status:** pending

### Phase 3: GSSAM order choice and residuals

- [ ] #3 Agree the threshold of `gssam_order_gain` (order 12 meanwhile)
- [ ] #4 Buck / Bidirectional (source HV) V_LV ripple floor, cause not verified
- [ ] #13 ode45 GSSAM at order 3 worse than exact step
- **Status:** pending

### Phase 4: Placeholder parameters (bench / datasheet)

- [ ] #8 `gate_driver.t_delay` (50 ns block default) -> driver datasheet
- [ ] #9 `p.adc_noise_counts` = 12 -> bench data
- [ ] #10 `diode.Vf`, IGBT `R_on`, component tolerances
- [ ] Generator K_e / R / L; variac / grid impedance
- **Status:** pending

### Phase 5: Simulation and controller

- [ ] #11 Start-up bump (accepted for now)
- [ ] #14 / #19 Dead-time compensation: ramp instead of sign (light load), firmware after bench tests
- [ ] #15 Code Analyzer leftovers (`run_gssam_study`, `plot_gssam_comparison`)
- [ ] #20 Rewrite the duty conversion of `control_task` (user)
- [ ] #21 Rerun the Bidirectional (source LV) GSSAM runs set aside after the latch fix (2026-12-03:
  17 runs in `gssam/results/backup_before_rename_20261203/stale_latch_ic`), then delete that backup (231 MB)
- [ ] #22 Docs: `gssam/docs/index.html` says "low-IGBT duties 0.617 -> 0.383, the boost's" for the
  Bidirectional (source LV) study: the low IGBT goes 0.383 -> 0.617 (that was d_top)
- [ ] #23 `converter_control/results/plant_id_casadi_20261201/plant_id_long.m` (git-ignored) still uses `p.d1`
- [ ] Better averaged rectifier in the CasADi plant (light-load peak charging), if used with the generator
- **Status:** pending

### Phase 6: converter_control folder cleanup (asked 2026-12-05)

- [x] Layout: root = test scripts, `tools/` = helpers (as `gssam/`), `controller/` as is
- [x] One test script, `current_control_test.m`, instead of `control_test` + `compare_current_control` +
  `simulate_controller_casadi` (plant / converters / laws / observers as settings); `tools/step_metrics`
  with both metrics (plant and controller)
- [x] `script_converter_control.m` -> `observers/make_observer_dataset.m` (data in `observers/data/`);
  IL sign fixed (`gssam_leg(p).i_dir`)
- **Status:** complete

### Phase 7: HTML pages (asked 2026-12-05)

- [x] Shared `docs/style.css` + `docs/site.js` and a site bar; GSSAM and control pages use them
- [x] Project page `docs/index.html` (converter, simulation map, studies, status snapshot, folders)
- [x] `Matlab/observers/docs/index.html` (estimation in the controller) and `experiments.html`
- [ ] Folder split of `observers/` (methods used vs experiments): user said pages only for now
- **Status:** complete

### Phase 8: control_task as the firmware (user, 2026-12-05)

- [x] One local function per C function, same names and order as `control.c` (behaviour unchanged, user's choice)
- [x] Laws of `current_control_duty.m` moved in (`duty_cascade`, `duty_fb_lin`, `duty_model_free`); file removed
- [x] Behaviour differences marked "Firmware:" in the code and listed in findings.md
- **Status:** complete

### Phase 9: Filter comparison on DC / generator / variac (user, 2026-12-05)

- [x] Default plant GSSAM_expint (order 12) in compare_filters and observer_dataset; f_ctrl = 1 kHz (firmware) in current_control_test
- [x] Duty staircase in `common/test_profiles.sldd` (`build_test_profiles`, `duty_profiles(p, "dictionary")`)
- [x] `converter_params(..., V_src=)`: generator rpm / variac ratio follow the source voltage (were stale when V_LV was set afterwards, e.g. current_test_point)
- [x] compare_filters: Boost, sources DC / Generator 6000 rpm / Variac at 43.9 V, R_load 5 Ohm, 6 filters, per-step metrics
- [x] Run compare_filters, open loop and closed loop (2026-12-05)
- [x] Estimation page: open loop only (user, 2026-12-06: the study looks for the best state estimate; closed-loop runs kept as data), one 3x1 figure per source and signal (estimate, error, ramp), 3 filters (ADC, Kalman = Q x100, Model Kalman; plant ID evaluated separately)
- [ ] Evaluate the plant identification on its own (separate algorithm, user 2026-12-06)
- [x] ADC sampling: firmware burst vs DMA (20 / 100 kHz per channel; mean, SG, algebraic per control period), offline from one waveform run per source (user, 2026-12-06; simulation only, no firmware change): results/filters_20261206_121040, observers page "ADC sampling"
- [x] DMA reduction: only the block mean kept (user, 2026-12-07; SG / algebraic dropped); figures: each filter on burst and DMA 40 kHz mean: results/filters_20261207_150544
- [x] Filter study at f_ctrl = 2 kHz (user, 2026-12-07): results/filters_20261207_152234_2kHz (findings); 4 and 5 kHz: _154620_4kHz, _155158_5kHz
- [ ] Load identification with the variac at 2 kHz converges to a constant-current load (G ~ 0): evaluate the load ID on its own
- [ ] Model-based Kalman with the block average as its measurement (the DMA mean's 0.5 ms lag modelled), if DMA is pursued
- [x] ADC sampling with V_LV in the DMA scan, rates 20 / 40 / 60 / 100 kHz (user, 2026-12-06): results/filters_20261206_124433
- [ ] Firmware DMA (ESP32 continuous ADC mode, ADC1; rate a multiple of f_PWM, >= 2 readings per period: 40 kHz x 5 channels) once a sampling is chosen
- [x] Choose the filter (user, 2026-12-08): model-based Kalman + Kalman load ID; + rectifier model with the variac
- [x] Defaults switched to it (controller_settings: ObserverMethod "ModelKalman", LoadIdMethod "Kalman", ModelKalmanSource "Auto"); block compiles (5 ms)
- [ ] Closed-loop check of the chosen filter (current_control_test, Observer=true) per source
- [x] Average model of the rectified AC source checked against the switching circuit (user, 2026-12-07): generation_system/scripts/rectifier_average_model.m, models/rectifier_test.slx (findings)
- [x] CasADi plant: variac (no source L) with the ideal-source peak-charging curve (user, 2026-12-07)
- [x] Generation system page (Matlab/generation_system/docs/index.html, linked from every page) and night-mode button on every page (user, 2026-12-07)
- [x] Rectifier average model in the model-based Kalman, generator (user, 2026-12-07: ModelKalmanSource="Rectifier"; results/filters_genrect_20261207_*)
- [x] Variac version (mean peak-charging curve, user 2026-12-07): results/filters_varrect_20261207_*
- [x] Model-based Kalman equations on the observers page (user, 2026-12-07)
- [x] Variac model: smaller current-ripple weight tested (ModelKalmanCurrentRipple; results/filters_varripple_20261207_*): fixes the bias at 4-5 kHz (x0.25), not at 1-2 kHz
- [x] Best-options summary and scorecard on the observers page (user, 2026-12-08: best = lowest IL1 step error; tools/filter_scorecard, results/filters_all_*)
- [x] Kalman load identification (user, 2026-12-07: LoadIdMethod="Kalman", R 10 A; results/filters_loadkfr_20261207_*): variac bias -0.4 to +0.4 A except +1.6 A at 4 kHz
- [ ] Load current regressed by the load ID reads ~7 % low (G 0.16-0.18 S instead of 0.2 S); variac + rectifier +1.6 A at 4 kHz
- [ ] Variac model: current bias from the load identification at 1-2 kHz (Adam); tune process noise (both sources); closed-loop / Simulink-block check (findings, Untested)
- [x] Generator EMF per phase (report): sqrt(3) fix, generator runs at 3464 rpm for 43.9 V (user, 2026-12-07)
- [x] Rerun the filter study's generator cases after the EMF fix (2026-12-07: results/filters_gen_20261207_*, 1 / 2 / 4 / 5 kHz)
- [ ] Rerun the current-control generator tests after the EMF fix (on hold: user)
- [ ] rectifier_test.slx layout / audit once the method is accepted (validate first, prettify after)
- **Status:** in_progress

## Key Questions

1. #3: what gain threshold (per Gflop) picks the GSSAM order, and should it scale with the run's cost?
2. #2: should the Controller's dead-time compensation also act on the GSSAM plants? (convention change: ask)

## Decisions Made

| Decision | Rationale |
|----------|-----------|
| Backlog kept in planning-with-files files at the repo root (legacy mode) | user, 2026-12-05: replaces TODO.md |
| AC sources allowed on HV too | user, 2026-12-05: no reason to limit the project; tests use LV |
| Filter: model-based Kalman + Kalman load identification; + rectifier source model with the variac | user, 2026-12-08: lowest current step error at every source and rate (observers page "Best options"); the rectifier model removes the variac's 360 Hz ripple |

## Errors Encountered

| Error | Attempt | Resolution |
|-------|---------|------------|
|       |         |            |
