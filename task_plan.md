# Task Plan: Conversores backlog

Open work of the project (replaces `TODO.md` since 2026-12-05). Item numbers (#N) are kept from
`TODO.md`, so older references ("TODO.md item 2") map to #2 here. Details and evidence of each
item: `findings.md`; finished work: `progress.md`.

## Goal

A validated simulation of the interleaved 3-phase converter (GSSAM + switching plants + firmware
controller) that matches the bench, ready to move control laws to the firmware.

## Next Step

Observer study remake (user, 2026-12-08, Phase 11): run, scorecard and observers page done
(results/filters_20261208_231744). Chosen (user): KF + source model + load ID for every AC source (the default now); burst
or DMA mean after the bench's ADC noise measurement. 11.15 closed-loop rerun done (2026-12-09). Full control rerun at the shared 32.5 V point done (page data, 2026-12-09). Next: the model-free F-linear variac runaway, the ~7 % low load current of the load identification, the firmware port.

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

- [x] #1 Zero current: modelled by the plants PWL, GSSAM_DCM (2026-12-10) and Triangle (2026-12-14); buck 1 Ω run DC error
  GSSAM_expint 257 mA, GSSAM_DCM 15 mA, Triangle 9.6 mA. GSSAM_expint stays CCM on purpose; which plant is the default is #28.
  The validity flag was not made (superseded by the DCM plants).
- [x] #2 DCM modelling study: Phase 12 (Matlab/dcm, page, plants PWL / GSSAM_DCM)
- [x] #5 Ripple error right after the step (~3 %): not a model error but the metric (2026-12-14, user asked; findings
  *#5 and #13*). In the buck / Bidirectional HV the load-side V ripple is 57 uV while the step's transient moves the mean
  0.23 V in the 5-period window: every pair of models differs there by ~1.5 uV (2.5-3.3 %), Simscape against SPS too
  (0.16 % before the step). Figure: `plant_models/results/ripple_step_20261214/ripple_step_buck_R1.png`.
  Correction after #4's fix: that shared ~1.5 uV was Simscape's sparse log; now SPS 0.013 uV, PWL 0.001 uV, GSSAM_expint
  0.26 uV, Triangle 1.3 uV in the buck (findings *#5 and #13*, Correction)
- [x] #6 Bidirectional (source HV) residual at 0.5 Ω: the start of the run (#11); from 10 ms 1.9 mA (PWL 1.0 mA) (2026-12-14)
- [x] #18 Dead-time edge shift with zero crossings: per edge in PWL (dcm_gates), GSSAM_DCM and the Triangle (#62 / #63);
  GSSAM_expint is #64
- **Status:** complete (#5 closed 2026-12-14: the metric)

### Phase 3: GSSAM order choice and residuals

- [x] #3 Default order per converter since 2026-12-16 (`gssam_order`: GSSAM_expint 21 / 39 / 33, GSSAM_DCM 21 / 21 / 33, GSSAM ode45 6 / 12 / 15 for boost / buck / bidirectional; user; findings *Order studies 2026-12-16*). Before: default order 36 (user, 2026-12-15: the time difference is small; 12 before). Threshold of `gssam_order_gain` not needed; 2026-12-14 evening rerun (after #4): suggested boost 36,
  buck 24, Bidir. HV 27, Bidir. LV 36 (V 36 / 18 / 27 / 36, IL 24); order 12 V ripple 2.1 / 0.44 / 0.45 / 2.1 %
- [x] #4 Buck / Bidirectional (source HV) V_LV ripple floor: the reference's sampling (2026-12-14, findings *#4*). Simscape
  logs at its solver steps (166 in 2 periods, up to 1.67 us apart): straight lines between them cut the 60 kHz ripple's peaks
  1.7 %. Fixed (user, both): Simscape / SPS also log on a T/120 grid (`p.sw_log_spp`), and `compare_models` reads both
  sides' ripple at the plant's own instants, time-weighted (findings *#4*). Every V ripple number moves (with the ESR below)
- [x] #70 Capacitor ESR 21 mOhm (user measured, 2026-12-14): supported in every plant and in the symbolic references,
  but 0 in use (user: the Simscape generator runs > 20x slower with it); `capacitor.ESR_nominal` keeps 21 mOhm (findings
  *Capacitor ESR*). 2026-12-15 (user): 21 mOhm in use on every bus except one fed by a rectifier (`ESR_bus`), ode23t kept;
  the local fixed-step solver (option 5) was tested and dropped (findings *ESR option 5*). Reruns with ESR = 0, the denser log and the new ripple comparison: plants_20261214_184903,
  dcm_20261214_191801, sources_20261214_210933, order_*_20261214_22* (the battery ran out at 20:00; resumed 21:09).
  Plants, DCM, Triangle and GSSAM pages updated (2026-12-14). One-step delay of I_load into the
  GSSAM coupling block (Unit Delay "I_load of the previous step", breaks the generator / variac loop; no effect at ESR = 0): kept (user, 2026-12-15).
- [x] #13 ode45 GSSAM at order 3 worse than exact step: no longer (2026-12-14): order 3 V ripple error ode45 7.45 / 13.65 %,
  exact step 7.46 / 13.61 % (buck / boost 1 Ohm), the same at RelTol 1e-6 and 1e-8 (findings *#5 and #13*)
- **Status:** pending

### Phase 4: Placeholder parameters (bench / datasheet)

- [x] #8 IGBT switching delays from the SKiM450GD126D datasheet (`igbt.sldd`: td_on 250 ns, tr 55 ns, td_off 800 ns,
  tf 120 ns; user, 2026-12-15): every plant turns an IGBT on t_delay + td_on + tr/2 (328 ns) and off t_delay + td_off
  + tf/2 (910 ns) after its gate edge (`igbt_timing`): pulses 0.58 us longer, complementary dead time 2 -> 1.42 us
- [ ] #8b `gate_driver.t_delay` (50 ns block default) -> the gate driver's own datasheet. `Documentação/TE - Board SiC
  Modul SKYPER 42 LJ` (2026-12-15) is the adapter board's: no propagation delay; it points to the SKYPER 42 LJ Technical
  Explanation (not in the folder). Board defaults that matter: interlock off (2 us if R22 is fitted), digital input
  filter (adds delay). The board is made for SEMITRANS 3 modules (ours: SKiM450): confirm it is the bench's
- [x] #72 The Controller's dead-time compensation uses the effective dead time 1.42 us (user, 2026-12-15): workspace
  `t_dead_comp` = igbt_timing(p).t_dead (the MCPWM keeps t_dead = 2 us), dcm_leg t_comp the same; a complementary
  leg then conducts exactly d*T, so the GSSAM's complementary duty correction (gssam_ext) is 0
- [ ] #9 `p.adc_noise_counts` = 12 -> bench data
- [x] #10 Diode and IGBT conduction from the datasheet (2026-12-15): diode Vf 1.1 V, R_on 3.9 mOhm (r_T 3 + module
  terminals 0.9); IGBT V_CE0 1.0 V (#71) + R_on 2.5 mOhm (r_CE 1.6 + 0.9). 25 degC typ. Tolerances: none given
- [x] #71 IGBT threshold V_CE0 = 1.0 V in every plant (user, 2026-12-15): Simscape / SPS IGBT Vf = igbt.V_CE0; the averaged
  plants carry it on their VD input with the coefficient p.VI/p.VD (gssam_matrices, dcm_leg, tri_dead_time). Not in the
  CasADi plant (no device resistances either) nor in the Controller's model (#73)
- [x] #73 Device drops in the model-based Controller (user, 2026-12-15): FL, model Kalman and plant ID (both codes,
  `control_task` device_drops / firmware `leg_drops`) know VI, R_igbt, R_diode (ctrl, controller_settings); VD and R_L
  stay the identified ones. The complementary FL no longer neglects VD. The model-free law knows nothing (alpha
  unchanged). Check: the model's L*IL_dot at the GSSAM's open-loop steady state is 0.0 V in Boost, Buck, Bidirectional
  LV / HV (old model 0.36-1.09 V) at the effective duty. CasADi plant: VI and the switch resistances too (findings)
- [x] #24 Rectifier diodes: the datasheet's equivalent circuit for simulation, 0.79 V / 3.3 mOhm (user, 2026-12-15);
  `rectifier_average_model` rerun (generation_system/results/rectifier_20261215_075328), generation page updated
- [ ] Variac / grid impedance (placeholders R 20 mOhm, L 30 uH since 2026-12-09). Generator K_e / R / L: OK (user, 2026-12-15)
- Bench list with how to measure each value: `BENCH_MEASUREMENTS.md` (user, 2026-12-09)
- **Status:** pending

### Phase 5: Simulation and controller

- [x] #11 Start-up bump: no fix needed (user, 2026-12-15). Note kept in findings.md 11: phases V, W miss the end of the
  pulse that began before t = 0; the comparison windows start after it
- [x] #14 Firmware dead-time compensation: dropped (user, 2026-12-15): the integrator absorbs the dead time; the user
  adds a compensation later if the bench needs it. #19: one sign from the total current (below, #29)
- [ ] #15 Code Analyzer leftovers (`run_gssam_study`, `plot_gssam_comparison`)
- [ ] #20 Rewrite the duty conversion of `control_task` (user)
- [ ] #21 Rerun the Bidirectional (source LV) GSSAM runs set aside after the latch fix (2026-12-03:
  17 runs in `gssam/results/backup_before_rename_20261203/stale_latch_ic`), then delete that backup (231 MB)
- [ ] #22 Docs: `gssam/docs/index.html` says "low-IGBT duties 0.617 -> 0.383, the boost's" for the
  Bidirectional (source LV) study: the low IGBT goes 0.383 -> 0.617 (that was d_top)
- [ ] #23 `converter_control/results/plant_id_casadi_20261201/plant_id_long.m` (git-ignored) still uses `p.d1`
- [ ] Better averaged rectifier in the CasADi plant (light-load peak charging), if used with the generator
- [ ] #25 Feedback linearization with burst sampling does not start bumpless: pre-step error 2.3 - 5.9 A
  (DMA 0.02 A on DC; the PI 0.02 A either way); cause not checked (findings: Control page tests 2026-12-09)
- [ ] #26 Model-free law: discrete-time inversion over the hold (as FL discrete) would remove most of its overshoot
  (findings: Model-free law worse at the shared 32.5 V point); a law change, user's decision
- [x] #27 `runChecks(currentProject)` fails AllFilesUnderSourceControlInProject on `observers/docs/img/obs_*.png`
  (since commit 87dba03; fixed 2026-12-10: the 69 PNGs added to the project, runChecks 11/11)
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
- [ ] Go back to the observer experiments (`observers/docs/experiments.html`): not now (user, 2026-12-14)
- **Status:** pages done; the observer experiments later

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
- [ ] Load identification with the variac at 2 kHz converges to a constant-current load (G ~ 0): evaluate the load ID on its own (the Phase 11 runs show it again: variac, 2 kHz, KF + load ID)
- [ ] Model-based Kalman with the block average as its measurement (the DMA mean's 0.5 ms lag modelled), if DMA is pursued
- [x] ADC sampling with V_LV in the DMA scan, rates 20 / 40 / 60 / 100 kHz (user, 2026-12-06): results/filters_20261206_124433
- [ ] Firmware DMA (ESP32 continuous ADC mode, ADC1; rate a multiple of f_PWM, >= 2 readings per period: 40 kHz x 5 channels) once a sampling is chosen
- [x] Choose the filter (user, 2026-12-08): model-based Kalman + Kalman load ID; + rectifier model with the variac
- [x] Defaults switched to it (controller_settings: ObserverMethod "ModelKalman", LoadIdMethod "Kalman", ModelKalmanSource "Auto"); block compiles (5 ms)
- [x] Closed-loop check of the chosen filter, generator and variac, 1 kHz, every law (user, 2026-12-08): results/boost_LV-{generator,variac}_HV-resistor_20261208_*, control page Tests
- [x] DMA sampling in the model (p.adc_mode) + block algebraic estimator (ObserverMethod "BlockAlgebraic"), GSSAM sensors on y, model-free on raw samples (user, 2026-12-08)
- [x] Rerun the closed-loop tests (generator, variac) after the 2026-12-08 sensor / model-free changes, burst and DMA + block algebraic (user, 2026-12-08): results/boost_LV-{generator,variac}_HV-resistor_20261208_{085354,104831,111445,113240}, control page
- [ ] Variac + DMA + model Kalman: final current 0.25-0.31 A low (estimate bias with the block mean and the rectifier model), cause not checked
- [ ] Decide the sampling (burst / DMA mean) for the firmware DMA item: output of Phase 11 (block algebraic left out of the remake, user 2026-12-08)
- [ ] Layout of sensor_noise "ADC sampling" and GSSAM meas / outputs (crossings), then run_model_audit
- [x] ~~Closed-loop check of the chosen filter with the DC source~~ dropped (user, 2026-12-08): what works with the generator works with DC (the 1 kHz sensor RC)
- [x] AC-source runs do not start at rest (user 2026-12-09: fixed, `p.V_src_start` from `tools/loaded_start`); the winding currents' start dip fixed too (`p.src_op`, the pre-run's Simscape operating point)
- [x] DC and variac at the generator's loaded LV voltage in the control test (user 2026-12-09: V_op 32.5 V, d0 0.309, variac 0.115)
- [x] Control page data: full rerun at the shared 32.5 V point, AC sources from their pre-run state (results/..._20261209_185307; page and artifact updated)
- [ ] Model-free F linear with the variac runs away at the switch (duty 0.31 -> 0.77, peak ~72 A, 730-820 % overshoot; findings.md)
- [x] Diode-bridge zero-crossing chatter (ode23t, pwl diodes): intermittent stop; fixed by #77 (adaptive zero crossing on Simscape runs with an AC source, user 2026-12-15)
- [ ] Model-free at 1 kHz: window of 50 periods too slow (50 ms); rerun with 6-10 periods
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
- [x] Rerun the current-control generator tests after the EMF fix (2026-12-08, with the default observer)
- [ ] rectifier_test.slx layout / audit once the method is accepted (validate first, prettify after)
- **Status:** in_progress

### Phase 10: Pages remake: bilingual, didactic, wide (user, 2026-12-08)

- [x] Shared: language switch EN | PT-BR (both texts in each file, `lang="en"` / `lang="pt-BR"`; browser's language until
  chosen), wide layout `body.wide` with a side table of contents (`.page`, `.toc`), derivation steps (`.derive`), photo pins
  (`.annot`), loop map (`.loop`), interactive plot styles (`.widget`)
- [x] Home page `docs/index.html`: platform photo (U V W = boost, L1 L2 L3 = bidirectional, user), IGBT module, one-leg
  derivation (switch node -> volt-second balance -> ratio per converter, ripple, DCM limit), interleaving derivation
  (ripple of the sum (1-3d)/(1-d)) with an interactive plot, control loop map, studies, simulation, status 2026-12-08
- [x] Load identification page `Matlab/observers/docs/load_id.html` (2026-12-08)
- [ ] Signal conditioning page `docs/signal_conditioning.html`: empty skeleton (user, 2026-12-08); to cover the sensors,
  the resistor / op-amp / RC conditioning circuit, the microcontroller and the PWM generation circuit
- [ ] Photo labels to confirm with the user: capacitor (6) = LV bus at the rectifier output, blue parts = current sensors
- [x] GSSAM page (2026-12-08): bilingual, idea section with an interactive truncation plot (the triangle's Fourier
  truncation reproduces the study's I_L error column exactly), steps 1-6 derived (PWM coefficients and |U_k|, the three
  harmonic-balance rules, exact step by variation of constants + Van Loan, flop count), history notes in folds
- [x] Current control page (2026-12-08)
- [x] Estimation page (2026-12-08)
- [x] Observer experiments page (2026-12-08; not linked from the other pages for now, user)
- [x] Generation system page (2026-12-08)
- **Status:** in_progress

### Phase 11: Observer study remake (user, 2026-12-08)

Cases and reasons: findings.md "Observer study remake: cases (2026-12-08)". Open loop, offline filters, as before.
2 sources x 2 samplings x 2 rates x 4 algorithms = 32 cases, from 2 simulations (one waveform run per source; the
sampling and the rate are applied offline to the same waveforms).

- [x] 11.1 "KF without load ID" (user: option 2, 2026-12-08): controller_settings `ModelKalmanLoad "RandomWalk"`, the load
  current one more KF state (random walk, `ModelKalmanLoadQ` 3 A/sqrt(s)), no load ID in the filter. Fifth algorithm
  (user: option 1) `ModelKalmanLoad "Balance"`: I_load = sum(a IL) - C dV_HV/dt of the measurements, a known input.
  Default stays `"LoadId"`. Simulink Controller compiles with both (10 ms generator runs)
- [x] 11.1c Option 2 process noise tuned on the generator (user): q = 3 A/sqrt(s) kept (minimum ramp RMS at both rates and
  samplings); the remaining ramp error is a duty-rate model mismatch, not lag (findings)
- [ ] 11.1d Cause of the KF's duty-rate error on the ramps (I_load jumps at ramp start / end), if it matters for the choice
- [x] 11.1b Figure: load current, option 1 (balance) vs option 2 (state), both sources, default colors: results/filters_20261208_174842/load_current_r1kHz_burst.png (option 1 noise 4.4 / 12.3 A vs 0.07 / 1.15 A, generator / variac)
- [x] 11.2 compare_filters: sources ["Generator", "Variac"]; filters ADC / KF / KF + load ID / KF + source model + load ID / KF + balance
  (Kalman load ID; source model = `ModelKalmanSource "Rectifier"`, KF rows `"RandomWalk"`); per-signal Kalman removed
- [x] 11.3 compare_filters: rates [1 2] kHz in one script and one results folder; one simulation per rate and source (the
  duty ramp is a staircase of one step per control update, duty_profiles: 4 runs, not 2)
- [x] 11.4 Derivatives: keep control_task's x_dot_est (dropped now: `[~, ~, x_est]`); true reference = derivative of the
  PWM-period average, exactly (x(t + T/2) - x(t - T/2))/T from the instantaneous waveform (variac: the same over 1/360 s
  for the ripple-averaged reference); signals dIL1/dt, dV_LV/dt, dV_HV/dt
- [x] 11.5 Derivative metrics: bias / noise_std / step_rmse as for the values; delay against the ramp's plateau (the true
  derivative goes 0 -> plateau -> 0 over each 20 ms ramp, the values' "level before the next change" is 0 again)
- [x] 11.6 DMA scan of adc_sample aligned with the model's (controller_settings adc_block_coeffs / sensor_noise: control
  instant = a tick of channel 1); today the offline scan starts at the period start
- [x] 11.7 Check: generator, burst, 1 kHz, KF + load ID against filters_gen_20261207_* / filters_loadkfr_20261207_* (same
  value metrics expected); done on the full run's numbers
- [x] 11.8 Full run (2 simulations + 32 offline cases); metrics.csv with a value / derivative column
- [x] 11.9 filter_scorecard: value and derivative rows; best per source (generator, variac separately: the variac's observer
  may differ, user)
- [x] 11.10 Observers page: filter study remade (case matrix, the moving-average derivative identity derived, value and
  derivative tables per source / rate / sampling, figures); old study in a dated fold; READMEs, progress, findings
- [x] 11.12 DMA lag hypothesis (user): block fits tested, then dropped (user: 2 readings per PWM period at fixed phases); only the DMA mean kept (findings)
- [x] 11.13 Burst vs DMA mean vs ADC noise, 5 seeds x 3 / 12 / 24 counts (compare_dma_noise, results/dma_noise_20261208_231241): burst wins the current up to 12 counts, DMA mean at 24; the choice waits on the bench's measured ADC noise
- [x] 11.14 Observers page (user): noise comparison added, KF + balance out of the scorecard, study rerun with sqrt(ISE/T), winner-criterion switch (results/filters_20261208_231744)
- [x] 11.11 Choice (user, 2026-12-08): KF + source model + load ID for every AC source (controller_settings ModelKalmanSource "Auto" now picks the rectifier model with a generator too); burst or DMA mean decided after the bench's ADC noise measurement
- [x] 11.15 Closed-loop check of the chosen observer (generator and variac, KF + source model + load ID) in current_control_test
  (2026-12-09: generator burst / DMA and variac burst / DMA rerun, control page updated; findings)
- **Status:** in_progress

### Phase 12: DCM modelling study, standalone (user, 2026-12-09 night: "take decisions on your own")

Folder `Matlab/dcm/`, nothing outside it changed except docs/index links and the logs. Serves #1, #2, #5, #18.
- [x] 12.1 Literature: local `Artigos/DCM/` + web search; d2 constraint (Sun 2001 via Mao 2018 eq. 19)
- [x] 12.2 Exact switched model (event-driven, zero-current events, dead time with the diode of the current's sign)
- [x] 12.3 Harmonic model with per-period intervals (order 0 = full-order averaged model), two interval predictors
- [x] 12.4 Validate the exact model against Simscape (cases at R_load <= 5 Ohm, 12 V)
- [x] 12.5 Study: errors and cost of each model per case; results/ + figures
- [x] 12.6 Page `Matlab/dcm/docs/index.html` (articles, method, results), links, README
- [x] 12.7 Ported into interleaved_3ph_converter (user, 2026-12-10): plants `PWL` and `GSSAM_DCM` of simulate_converter;
  standalone dcm_exact / dcm_harmonic / dcm_reference deleted, run_dcm_study through simulate_converter (rerun 2026-12-10)
- [x] #28 GSSAM_DCM as the default plant: dropped (user, 2026-12-14): faster and better options exist, as the shape-based
  model (Triangle). Learnings: `Matlab/dcm/LEARNINGS.md`
- [x] #29 / #19 The compensation block takes the sign of the total current (user, 2026-12-15): Bidirectional source HV
  5 Ohm open loop, compensation on: phases 0.305 A each in PWL, 0.323-0.330 A in Simscape (per-phase sign: +0.83 / -0.71 /
  +0.83 A, bistable)
- [x] #30 Exact model pre-step error 21-25 mA: the start transient (#11) in the 5-20 ms window; 15-20 ms 2.2 / 0.11 mA (2026-12-14)
- [x] #31 DCM plants with the generator, the variac, the ZIP load and LoadCurrent (2026-12-13, run_dcm_sources); AC source on HV
  still without a Simscape reference (buck generator chatters at 4.9 us)
- [ ] #51 GSSAM_DCM with the ZIP load: 0.18-0.29 A hold error on the falling duties (PWL 1 mA); suspect the "edge" predictor near zero current.
  Rerun 2026-12-15 (new devices, dead time, boost_zip 0.71 s): mean error per falling segment -16 / -9 / -6 mA, RMS 68-74 mA (a slow
  ±0.05 A swing around Simscape's mean); rising and high duties 0.1-1.1 mA mean; whole run 43 mA RMS (PWL 2.8 mA). Narrowed, not closed.
  2026-12-15 evening (order 36, #76 in; scratch check51b / zoom51): the error is not a hold error but the instant of a DCM -> CCM
  jump inside each constant-duty hold of the falling half (d 0.6 / 0.5 / 0.4 / 0.3, at ~0.50, 0.56, 0.615, 0.67 s): the current
  rises from the DCM boundary to CCM by itself (ZIP load, constant duty) and GSSAM_DCM starts that rise 0.3-0.5 ms before Simscape
  (same shape, no lag elsewhere); 0.4-0.5 A RMS over those 5-10 ms, mean per hold -40..+9 mA, whole run 0.12 A RMS, max 1.1 A
  (PWL 8.5 mA, max 25 mA). The #76 input change makes no difference here (0.1211 vs 0.1217 A). Left: GSSAM_DCM's slight DCM bias
  that moves the jump (edge predictor at the boundary, or the order)
- [x] #52 gssam/benchmark_plants with PWL and GSSAM_DCM (2026-12-13, results/benchmarks/20261213_231643)
- [ ] #53 PWL / GSSAM_DCM final ripple error 0.37-0.39 % IL, 1.6 % V_LV vs GSSAM 0.26 / 0.64 % in the benchmark: not checked (T/30 sampling of the comparison?). 2026-12-14: PWL's V ripple error before the step is 3 uV spikes at
  every T/3 in the ripple figure of #5, as linear interpolation between T/30 samples would give: likely, not checked.
  2026-12-14 evening, after #4: PWL's part was the comparison (now 1e-5 % IL, 0.001 % V, median). Left: GSSAM_DCM's
  0.32 % IL in CCM against GSSAM_expint's 0.26 % at the same order (V 1.2 % against 2.1 %)
- [x] #79 (done 2026-12-16, user: PWL is the default plant of simulate_converter; scripts that pin GSSAM_expint keep it until their studies are rerun) Default plant: PWL is now faster than GSSAM_expint at its chosen orders (median 0.71 s against 1.2 s per 0.1 s) and more
  accurate in every case (DCM included). Whether PWL should replace GSSAM_expint as the default is the user's decision (2026-12-16,
  plants page *Choice*).
- [ ] #78 GSSAM_DCM load-side V ripple error 30 % (boost) / 26 % (Bidirectional, source LV) at every order, against
  GSSAM_expint's 1.1 % and its own 1.1 % in the buck (order studies 2026-12-16, results/order_*_dcm_20261216_*). Guess, not
  checked: the 21 mOhm load-side ESR (in use since 2026-12-15) is missing from GSSAM_DCM's output voltage; in the boost the
  capacitor current is the pulsed diode current, so the ESR dominates the ripple. Then redo its order study (user, 2026-12-16).
- [x] #50 Shared Simscape / SPS run cache in simulate_converter (run_cache; 2026-12-13, user)
- [x] #49 PWL with the variac (2026-12-15): the Source bus averaged V_src over T/3 and held it one step: PWL, Triangle and
  GSSAM_DCM lagged Simscape by 19 us (fit on the saved run). PWL / Triangle now average over one sample (gssam_p.h = T_sensor
  for the sampled plants): boost variac d = 0.7, 40 ms, IL error 0.40 -> 0.05 A RMS (PWL), 0.40 -> 0.08 A (Triangle), lag
  18.8 -> 1.6 us (the T_sensor delay); generator unchanged (24 mA). GSSAM_DCM keeps its T/3 step (same lag, 0.25 A): open,
  #76
- [x] 12.8 Speed-up (2026-12-11): both plants compiled, GSSAM_DCM per-phase rebuild + Taylor / cached propagators; PWL
  1.2-1.7x GSSAM_expint, GSSAM_DCM 12 edge 1.4-12x (results/benchmark_20261211_001928)
- [x] #65 GSSAM_DCM "edge" with DCMSubsteps > 1 diverges: refused by simulate_converter (2026-12-15)
- [x] #76 GSSAM_DCM with an AC source: its inputs (V_src) were the T/3 averages one step behind, 19 us late (0.25 A RMS with the
  variac, as PWL before #49). Solved 2026-12-15: its inputs averaged over the last sample, as PWL / Triangle (gssam_p.h =
  T_sensor; its phase starts every gssam_p.T_phase in gssam_dcm_step). 40 ms against Simscape: variac 0.313 -> 0.043 A RMS
  (PWL 0.033 A), generator 15 -> 13 mA (PWL 4.7 mA). Scratch check76
- [x] #32 (dropped 2026-12-16, user: the "average" predictor and DCMSubsteps removed) "average" predictor in the Bidirectional HV 5 Ohm still 12 s per 0.1 s (was 30-50x "edge"; now 2.6x): closed form or "edge" only
- **Status:** study done 2026-12-10 (results/20261209_233748; through the plants PWL / GSSAM_DCM: results/20261210_185227); sped up and rerun 2026-12-11 (results/20261211_000813, order 12 only; order choice a later study); #28-#32 open (#28, #29 await the user)

### Phase 13: Bench telemetry at 1 kHz (user, 2026-12-10; implemented, not run on the ESP32s)

Frame (binary, int16 scaled unless noted; groups in a uint16 mask, each frame carries its mask):
header magic(2) + seq uint16(2) + mask(2); always-sent groups G0 state+loop time (1+2+2), G1 z (5),
G2 x incl. I_HV estimate (6), G3 IL_ref used (1), G4 applied duty = read-back compare ticks uint16 (6);
CRC16(2). 49 B. Selectable: G5 controller duty (6), G6 d_cmd (3), G7 x_pred (6), G8 x_dot (6),
G9 x_dot_model (4), G10 theta_sys (6), G11 theta_load (2), G12 err_I + int_err_I (6), G13 raw ADC (5),
G14 KF p11/p12/p22 (18). State byte: PWM mode 2 bits, control mode/variant 4, 2 spare (overrun and duty clamp are derived
in Python from the loop time and G4 vs DUTY_MIN/MAX).
Compile-time settings, scales, period ticks: a header message at start / on request (CSV header).

- [x] #33 Telemetry frame + groups (firmware slave/master, Python binary decoder) (2026-12-10, untested on the bench)
- [x] #34 SPI exchange once per control period (master vTaskDelayUntil 1 ms; not synchronised to the slave: duplicates
  dropped, gaps seen by seq; data-ready GPIO if the gaps matter)
- [x] #35 UART at runtime 921600 (`B` command; worst-case bridge CP2102/CH340); raise when the chip is known
- [x] #36 Bug: `z` never copied to `params->z` (telemetry z = 0 in every bench CSV): z in G1 now
- [ ] #37 MCPWM resolution 1 MHz timer = 50 ticks (2 % duty steps, truncated): choose 10 or 160 MHz;
  quantize in the simulation too? (findings.md)
- [x] #38 Loop time by the CPU cycle counter (execution, period); overrun flagged in Python
- [x] #39 Scales per signal type (`TS_*` in communication.c; check the ranges on the bench)
- [x] #40 `model.c` Buck branch used `SIG_I_LOW` (undeclared): load current passed in (`model_load_current`, LV by
  the current balance in Buck); capacitor derivative fixed to (sum - I_load)/C in every mode (2026-12-10)
- [x] #41 closed loop: IL_ref from the `I` command; voltage loop optional, `VOLTAGE_CTRL` in config.h (OFF default;
  PI_EQ: IL_ref = IL_eq(Vout_ref) + PI, IL_eq only evaluated there); G3 = IL_ref used (user, 2026-12-10)
- [ ] #43 Voltage loop design (VOLTAGE_CTRL_PI_EQ gains are placeholders, Kp_V = 0: feed-forward only); the
  simulation's Controller has no voltage loop (matches the firmware with VOLTAGE_CTRL_OFF)
- [x] KF covariances p11 / p22 start at 1 for every signal (was `{1.0}`: first signal only)
- [x] #42 PLANT_ID_ON / LOAD_ID_ON did not compile (`observer.c`: includes, `SIG_V_IN` / `SIG_V_OUT`): fixed and
  ported from the simulation (plant ID on the KF's IL', every PWM mode; load ID on the load's side) (2026-12-10)
- [x] #44 Firmware C code in the simulation: `control_step.c` (hardware-free) + MEX, `simulate_converter(...,
  Plant="CasADi", ControllerCode="Firmware")`; firmware FL sign of L*u_IL fixed (Boost, complementary) (2026-12-10)
- [x] #45 Firmware PI start kept unloaded (user); strict anti-windup limits fixed in both codes (conditional
  integration); firmware complementary PI sign fixed (2026-12-10)
- [x] #46 `ControllerCode="Firmware"` on every plant: `control_task.m` dispatches on `ctrl.code` (2026-12-10)
- [x] #48 Code comparison on every plant (CasADi, GSSAM_expint, Simscape, SPS x 3 converters x open / PI / FL);
  firmware estimator start fixed (KF from the first measurement, ID / integral skip the first period) (2026-12-10)
- [ ] #47 FL poorly damped at 1 kHz in both codes (wanders ±2 A about the reference with noise, 0.9 A swing
  without; FL + plant ID unstable): gains / design check
- **Status:** in progress (#37, #47 open; bench run of #33-#42 pending; docs of #44-#48 done)

### Phase 14: Triangular-basis averaged model (user, 2026-12-13)

Order-0 GSSAM + ripple from the PWM-period shapes in C(t, d) (`Matlab/triangle/`, README there; plan:
~/.claude/plans/i-want-to-make-structured-lantern-*.md). Prototype in a MATLAB loop, validate first.

- [x] Equations (CCM): triangle per phase, Δ algebraic (not a state), V kernels P / G, jump map at the latches
- [x] Prototype + study on the GSSAM study's cases (results/20261213_235158): IL 0.28 %, boost V 0.13 % (GSSAM 12: 0.26 / 2.08 %)
- [x] #54 DCM (Low / High gating): unit-peak triangle, d2 from Sun's constraint, linear averaged rows (v_off/v_on held);
  mode from the edge AND the mean; dcm_cases (results/dcm_20261214_004857): period-mean IL after the step 7-25 mA (GSSAM 12:
  0.56-10.7 A), 5-10 mA at the end; buck (GSSAM study, iload) run DC error 9.7 mA vs 257 (#1 in the Triangle) (2026-12-14)
- [x] #55 `Plant="Triangle"` (user, 2026-12-14): Plant / Sampled (was PWL) / Converter variant (PWL converter, Triangle
  converter: `tri_step` compiled); = prototype to 0.1 mA, 0.19-0.21 s per 0.1 s (GSSAM 12 0.26-0.28); no loops; model_check,
  run_model_audit
- [x] #58 Deep-DCM residual of the Triangle (buck V_LV 30-34 mV): Sun's straight-segment area with R_L (R T/L 0.06); κ = exact
  pulse area / triangle area scales the constraint (tri_dcm_pulse): 21 µV, mean IL after the step 2-7 mA (2026-12-14)
- [x] #59 PWL at d = 0 kept an idle phase at zero although V_LV > V_HV + VD (2026-12-14): `pwl_step` conduction now releases
  an idle phase with no gate through the high diode when it is forward-biased (the test the high-IGBT branch already had).
  Boost PI: PWL 3.613 A / 10.838 V = Simscape (was 0 A / 2.4 V); the DCM study cases never reach the condition (margin
  >= 4.3 V), CCM checks identical
- [x] #60 Plant / Sampled layout (user, 2026-12-14): feedback below right to left, Source bus inports swapped (by name: identical
  results), Converter level tidied, Source bus / Circuits crossing removed; audit: no open finding in the test model. Was: Converter outputs 6 / 7 overlap (audit crossing), Converter
  inside (functional placement), prints
- [x] #56 Page `Matlab/triangle/docs/index.html` (user, 2026-12-14): derivation (CCM, voltage, output map / jump, DCM with κ, plant),
  widget (period shapes, checked against tri_ripple), CCM / DCM results and figures (triangle_figures); linked from the GSSAM
  and DCM pages, docs/README, CLAUDE.md
- [x] #57 GSSAM_expint's logged mean was a staircase (2026-12-14): logged every T_sensor, updated every T/3, read 0.27-0.40 A
  of step-window DC error. `simulate_converter` (gssam_results) keeps only the step instants. GSSAM study rerun (20261214_062156 /
  062354 / 062515): equal to the 2026-12-02 tables (those runs were logged per step). GSSAM_DCM updates every sample (no staircase)
- [x] #62 Dead time in the Triangle (user, 2026-12-14): per edge at each latch (`tri_dead_time`): the edge current picks the
  diode, which drives the current to zero; at zero it idles until the next gate (a first version passing it to the other
  diode oscillated with period 2). Equivalent d_eff and pulse shift; the Controller compensates (simulate_converter: Triangle
  in the dead-time plants, no t_dead_shift). results/dead_20261214_080008: source HV 1 Ω 78 mA RMS (PWL 77, GSSAM 258); source
  LV = the fixed shift; source HV 5 Ω (phases split by the sign compensation, #19) 0.42 A (PWL 39 mA, GSSAM 0.68 A)
- [x] #63 Triangle near zero current with the dead time (source HV 5 Ω): was 0.3 V off in V_LV (0.42 A RMS). Two causes, found
  against a dense PWL period at the same state: the idle's share (the leg's step is V_HV + VD with the low state at -VD, not
  V_HV) and the R i drop (3 % of the slope moved a zero crossing 0.8 µs). `tri_dead_time` now walks the period (exponential
  segments, device by gate and sign) and maps <v> onto the averaged leg: the needed duty to 4 digits; results/dead_20261214_081353:
  39 mA RMS (PWL 39), 60 mA max after the step (2026-12-14)
- [x] #64 Dead time in the GSSAM (user, 2026-12-15): as a duty correction of u in the complementary gating, gssam_ext =
  -i_dir*t_dead_eff/T (CCM, sign by the power flow; igbt_timing). Open loop without the compensation, 15 ms: GSSAM_expint
  within 7.4 mA (source LV, 24.26 A) / 4.4 mA (source HV) of Simscape, as PWL. Per-edge (zero crossings) still only in
  PWL / GSSAM_DCM / Triangle; the GSSAM's sign comes from the flow, not the phase current
- [x] #74 Dead-time compensation (user, 2026-12-15): never inside the Controller; the block outside is off by default
  (`p.dead_time_comp = false`, as on the bench: the integrator absorbs the dead time, the duty rises by t_dead_eff/T,
  2.8 %) and on only in plant comparisons (`model_cases`: run_plant_study, run_order_study). The control and observer
  studies' Bidirectional results on the pages were made with it on: they change on their next rerun
- [x] #75 CasADi plant: dead time and IGBT delays as the GSSAM's duty correction (igbt_timing gssam_ext) and the
  compensation block's duties (2026-12-15). Final IL against Simscape, R1 step cases: boost -10 mA, Bidirectional source LV
  -9 mA (compensation on and off: 20.19 / 17.95 A), source HV +3 / 0 mA
- [x] #66 FeedbackLinearizationDiscrete on the Bidirectional (source HV): constant 0.46 A offset at 3 A (GSSAM_expint, 2026-12-14).
  Gone after #73 (device drops in the Controller), 2026-12-15: 1 Ohm, ref 3 A at 20 ms, ts 30 ms / zeta 0.707, last 10 ms
  2.90-2.97 A per phase without observer, 3.045 A with it (continuous FL: 3.15-3.29 / 3.045 A). The Buck's damping stays #47
- [x] #67 LoadCurrent with Simscape / SPS: refused by simulate_converter (2026-12-15)
- [x] #77 Simscape with an AC source stops on the rectifier's zero-crossing chatter since the rectifier Vf 0.79 V (#24):
  boost_variac at t = 0.6 ns, boost_gen too; Vf 0.85 and 0.965 run, 0.90 stops at 2 ms (erratic: the open chatter item of
  Phase 9). Blocks every AC-source reference rerun. Solver settings tested (2026-12-15, user asked; findings *#77*): only
  adaptive zero-crossing location (`ZeroCrossAlgorithm` Adaptive, default threshold) works: both AC cases run at 0.79 V
  (10 ms in 34 s), and at 0.85 V it gives the plain settings' results to the digit (variac 12.3263 A, generator 10.4481 A)
  at +15 % time. Applied (user, 2026-12-15): simulate_converter sets it on Simscape runs with a Generator or Variac
  source (DC runs unchanged); boost_variac / boost_gen run at 0.79 V (10 ms in 33-34 s)
- [x] #68 Triangle at light load, Bidirectional (2026-12-15). Source LV 5 Ω step down: the current reverses (-11 A) in the
  transient, and the Triangle's averaged rows kept the power-flow devices' drops (low IGBT +VI, high diode +VD) where the low
  diode and the high IGBT conduct: ~2.1 V on the wrong side of L (with the dead time the walk folded it into d_eff, and so
  into the bus charge: +0.2 V on V_HV). Fix: mode 3 (complementary, mean current against the flow) with the reverse rows
  (tri_leg pLr / qLr; tri_matrices, tri_ripple, tri_dead_time). 0.1 s against Simscape (new devices): 283 -> 33 mA RMS
  (PWL 9 mA); the other eight step cases unchanged to the digit. Source HV 5 Ω "42 %" V ripple: of a ~10 uV ripple
  (Simscape 0.01 mV, Triangle 0.02 mV): left as is
- [x] #61 compare_filters' reference T/2 late: fixed 2026-12-14 (user). The references (value, derivative, the variac's 360 Hz
  average) come from the saved waveform, centred on tk (`period_references`); the study rerun on the 2026-12-08 simulations
  (results/filters_20261214_105039); observers page, scorecard and figures updated

### Phase 15: plant_models flattened, one study, standard plot functions (user, 2026-12-14)

User: no per-plant folders (the GSSAM is the CCM case of the DCM harmonic method), one study script for every plant
(+ one for the spectral plants' order), no dedicated figure scripts, standard plot functions for every image
(line widths, colours, sizes in one place; labels and titles as inputs), the minimum of functions.
Decided (user): files only (GSSAM_expint keeps its code, results unchanged); a main plants page (accuracy and time
study) linking each plant's page; the plot functions in plant_models now, other studies later (#69); one fixed
colour per plant (position in `plant_names`), black the reference.
- [x] 15.1 `common/plot/`: `new_figure`, `plot_signals`, `save_figure` (+ `plant_color`); `save_figure_fullscreen` stays for current_control_test until #69
- [x] 15.2 Flat `Matlab/plant_models/` (runtime functions, `symbolic/`, `docs/`, `results/`); single-caller helpers
  as local functions; project API paths; runChecks
- [x] 15.3 `compare_models` the one metric; `model_cases` takes the source / ZIP / dead-time cases
- [x] 15.4 `run_plant_study` (every plant or chosen runs, every case: accuracy, time, figures) replaces run_dcm_study,
  run_dcm_sources, run_triangle_*, triangle_figures, benchmark_plants
- [x] 15.5 `run_order_study` replaces run_gssam_study, gssam_ops, gssam_order_gain, replot / plot_gssam_comparison
- [x] 15.6 Checks: the plants equal before / after the move (benchmark numbers); rerun the studies for the pages
- [x] 15.7 Pages: `plant_models/docs/index.html` (plants page: study + links), gssam / sossam / dcm / triangle pages
  moved there, figures and numbers from the new runs; site bar, CLAUDE.md, READMEs, skill links
  (done 2026-12-14: plants page rebuilt from results/plants_20261214_122454; DCM page from dcm_20261214_123939 and
  sources_20261214_125329, the old run in a fold; Triangle page from the plants run, the older runs in a fold; GSSAM page
  rerun note; stale images removed; checked in headless Chrome EN light / PT dark)
- [ ] #69 Other figure scripts on the standard plot functions (compare_filters, compare_dma_noise,
  current_control_test, pi_design_sweep, rectifier_average_model)
- **Status:** 15.1–15.7 done; #69 open

## Key Questions

1. #3: what gain threshold (per Gflop) picks the GSSAM order, and should it scale with the run's cost?
2. #2: should the Controller's dead-time compensation also act on the GSSAM plants? (convention change: ask)

## Decisions Made

| Decision | Rationale |
|----------|-----------|
| Backlog kept in planning-with-files files at the repo root (legacy mode) | user, 2026-12-05: replaces TODO.md |
| AC sources allowed on HV too | user, 2026-12-05: no reason to limit the project; tests use LV |
| Filter: model-based Kalman + Kalman load identification; + rectifier source model with the variac | user, 2026-12-08: lowest current step error at every source and rate (observers page "Best options"); the rectifier model removes the variac's 360 Hz ripple. Reopened by Phase 11 (remains the default meanwhile) |
| Observer study remake: generator + variac only, 1 / 2 kHz, burst / DMA mean, ADC / KF / KF + load ID / KF + source model + load ID, values and derivatives; per-signal Kalman and block algebraic out | user, 2026-12-08: what works with the generator works with DC (1 kHz sensor RC); the variac is bench-only and may get its own observer; 4 / 5 kHz gained nothing before |

## Errors Encountered

| Error | Attempt | Resolution |
|-------|---------|------------|
|       |         |            |
