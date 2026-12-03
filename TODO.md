# To do

Pending work, updated 2026-12-02. Details of the GSSAM results: `Matlab/gssam/README.md`
and `Matlab/gssam/docs/index.html`. Test case since 2026-12-01: duty step 0.383 → 0.617 (was 0.4 → 0.6);
results marked "at 0.4 / 0.6" were not redone (their runs were deleted on 2026-12-02).

## GSSAM: open problems

1. **Zero current is not modelled.** This is the main source of the averaged error after the duty step
   (IL ≈ 0.26 A RMS over the run; 0.20 A at 0.4 / 0.6): the GSSAM current swings to −1.2 A while the
   switching model stays clamped near zero. Confirmed at 0.4 / 0.6 with R_load = 0.5 Ω: the valley stays
   above zero and the error falls ×17 in the buck and ×4.5 in the bidirectional mode. On hold while other
   solutions are considered.
   - Bidirectional: the dead time acts with the sign of the current at each edge and holds the valley near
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
   - Bidirectional (IGBT + diode, dead time): the current does not stop but the dead-time intervals take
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
   IL 24), buck and bidirectional 24 (V_LV 15, IL 24); with the earlier time criterion: 33 / 15 / 15. Order 12 stays the
   working choice until then. To decide too: whether the threshold should scale with the run's cost (more
   simulated time or more duty updates cost more per order).
4. **Buck / bidirectional V_LV ripple floor**: 1.04 % / 0.46 % (≈ 0.6 / 0.3 µV of 57 µV) from order 12 / 15,
   unchanged up to 45: not truncation; cause not verified.
5. **Ripple error right after the step rose with the new duties** (order 12): buck V_LV 1.76 → 2.73 %,
   bidirectional 1.68 → 2.99 %, flat with the order (so not truncation). Probably the same zero-current
   transient (items 1, 2); not verified.
6. **Bidirectional residual at R_load = 0.5 Ω** (0.046 A against 0.012 A in the buck, at 0.4 / 0.6). Probably
   dead time and its compensation; not verified.
7. (Done 2026-12-02, see *Done*.)
18. (Done 2026-12-02 for CCM, see *Done*; with zero crossings: per-edge model, together with item 2.)
19. **Dead-time compensation at light load (bidirectional boost).** At R_load = 30 Ω (low-IGBT duty 0.617)
   the current reverses (min -0.27 A, no DCM; the single boost sits at 0), but the compensation uses the
   sign of the filtered mean current (positive) while the current at the low IGBT's turn-on edge is
   negative (the low diode conducts during the dead time): it adds duty, and V_HV ends at 33.4 V like the
   DCM boost (GSSAM without dead time: 30.3 V). The firmware item "ramp instead of sign" (CLAUDE.md).
   Same in the bidirectional buck at light load (it removes duty): whenever the current crosses zero
   within a period the dead time leaves the pulse as commanded, and any sign compensation is wrong.

## Placeholder parameters (bench or datasheet data needed)

8. `gate_driver.t_delay` = 50 ns is the Simscape block default: use the real driver's datasheet value.
9. `p.adc_noise_counts` = 3 is a guess: estimate it from bench data.
10. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

## Simulation

11. **Start-up bump** (accepted for now): phases V and W miss the end of the period that began before t = 0
    (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
    15–80 % slower; the metric windows start after the bump.
12. (Done 2026-12-02, see *Done*.)
13. **ode45 GSSAM** at order 3: V_LV ripple error 10.1 % against 7.7 % for the exact step (benchmark
    2026-12-02); at order 12 they agree (0.60 / 0.64 %). Probably its tolerance against the µV ripple;
    not verified. (At 0.4 / 0.6 it had risen to 0.72 % at order 12 after the sensor change.)
14. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.
15. **Code cleanup** (Code Analyzer, pre-existing): `run_gssam_study` L153 / L161 "cannot be reached" (the
    `save_raw = false` branch), `plot_gssam_comparison` L83 preallocation.

## Machine

16. **CPU held at 400 MHz on the charger** (since 2026-12-01 ≈ 09:10; 0 thermal-throttle events; on battery
    1.6–2.2 GHz): the Dell adapter is not recognised (ID pin / cable / adapter). Every timing taken like this
    is ≈ 3× slow: check the core frequencies under load before any timing run. Since 2026-12-02 only the
    plant benchmark depends on timings (the order choice uses operation counts).
17. **Memory** (7.6 GB): one 17-order study grows MATLAB to ≈ 4.5 GB, which is not given back; restart MATLAB
    between studies when less than ≈ 2.5 GB is available. zram (3.7 GB, zstd) + 2 GB swap file + earlyoom
    set up on 2026-12-02 (zram compresses ≈ 4.6×, ≈ 2 GB more available); more physical RAM being looked into.

## Done

- 2026-12-02: four converter cases in the simulation (`common/converter_mode.m`): orientation Boost / Buck
  times gating single / complementary. New: BoostBidirectional (source on LV, the firmware's
  `PWM_MODE_COMPLEMENTARY`); BuckBidirectional is the former Bidirectional (simulation only). The model's
  `converter` now selects only the sides, `gating` the MCPWM, `pwm_mode` (computed in
  `simulate_converter`) the Controller; `control_task` gets mode 3 (complementary buck) and follows
  `control.c` in mode 2 (boost orientation, synchronous-bridge feedback linearization, VD neglected).
  Control design: cases BoostBidirectional / BuckBidirectional (generated laws regenerated); the
  frequency-response PI is designed on each orientation's main switch (the boost's d_top gain is
  negative); fixed the pole-placement PI of the bidirectional buck (its gains were negated twice).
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
  via `converter_params(..., SourceCircuit=, LoadCircuit=)`. Existing runs (Simscape, SPS, four
  cases) identical; the ZIP current matches its formula; audit 0 open. Fixed G_off unit in
  `generation_system/scripts` (uS value passed as S: 0.083 S leakage per diode). Open: generator
  K_e / R / L to be revised (bench: ~72 V rectified, not at top speed); GSSAM / SPS / CasADi with these
  circuits (GSSAM: the measured source voltage and load current as inputs).
- 2026-12-03: controller with the firmware's three modes only (`pwm_mode` 3 removed): the load side is
  `ctrl.load_hv` (observer models, HV-current estimate, load identification), the complementary mode
  uses the measured current and the firmware's synchronous law in either direction, and
  `ctrl.ref_sign` converts the reference (source -> load direction). Boost, Buck and BoostBidirectional
  bit-identical (18 closed-loop runs, CasADi and GSSAM); BuckBidirectional PI identical, its feedback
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
- 2026-12-02: bidirectional boost, dead-time edge shift in the GSSAM (CCM only). In CCM its current is
  positive at both dead intervals: the low IGBT turns on `t_dead` late, and the Controller's compensation
  restores the width by moving the falling edge, so the switching model's low pulse is `t_dead` late (the
  bidirectional buck's error is at the falling edge: compensated exactly, no shift). The GSSAM pulses now
  start `p.t_dead_shift` (= `t_dead`, set by `converter_params` for this case only) later, added to the
  gate-driver delay in `simulate_converter`; ignored when matching the switching reference. Study
  `boost_bidir_iload_80uH_R1/20261202_221939`: the boost's ripple errors at every order (order 12:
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
  identical to the published ones): suggested boost 36, buck 24, bidirectional 24.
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
