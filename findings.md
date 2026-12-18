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
   - Read 2026-12-09: Huang et al., *Second-order Extended State-space Model* (CSEE JPES 2025, now in `Artigos/`): CCM
     only, no DCM method; a series in T of the exact period map (commutator term), state = period-start samples.
     Reproduced its Table I/II (`gssam/tools/sossam_check.m`); our boost has rho(A)T = 0.063 and the averaged model is
     within 10 mA / 2.6 mV of the exact period mean, so nothing to adopt (page `gssam/docs/sossam.html`).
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
10b. Rectifier (`rectifier.sldd`, IXYS VUO110-12NO7): Vf = 0.965 V, R_on = 3.3 mOhm is the line through the 25 degC
   max. forward drops (1.13 V at 50 A, 1.46 V at 150 A). Not used: threshold voltage V0 = 0.79 V with slope resistance
   R0 = 3.3 mOhm (p. 3, equivalent circuit for simulation, 150 degC, die level) and rF = 4.5 mOhm (p. 2, loss calculation).
   R_on equals R0 by coincidence; V0 would raise the bus by 2 x 0.175 = 0.35 V. Since 2026-12-15 (user, #24) the code
   uses V0 / R0 (0.79 V, 3.3 mOhm); rerun: generation_system/results/rectifier_20261215_075328 (generator 3464 rpm no
   load 44.24 V, variac 43.90 V).
10. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

### Simulation

11. **Start-up bump** (no fix needed, user 2026-12-15; closed): phases V and W miss the end of the period that began before t = 0
    (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
    15–80 % slower; the metric windows start after the bump.
13. **ode45 GSSAM** at order 3: V_LV ripple error 10.1 % against 7.7 % for the exact step (benchmark
    2026-12-02); at order 12 they agree (0.60 / 0.64 %). Probably its tolerance against the µV ripple;
    not verified. (At 0.4 / 0.6 it had risen to 0.72 % at order 12 after the sensor change.)
14. **Dead-time compensation** exists only in the simulation: the block *Dead-time compensation* outside the
    Controller, on only in plant comparisons, one sign from the total current (#19 / #29). The firmware has none
    and the integrator absorbs the dead time (user, 2026-12-15); a firmware compensation only if the bench needs it.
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

- Simulation (2026-12-08, fixed): a generator run right after a variac run, model still loaded, failed to compile
  ("Invalid parameter type set at G_parasitic ... Got type string", Generator/AC source); alone it ran. Cause: the AC
  source's impedance_option (side_circuit.slx, `ac_source.impedance_option`: 0 ideal variac, 4 generator R + L) is a
  compile-time block setting, not re-read by a loaded model. Fix: simulate_converter reload_if_impedance_changed closes
  the (unmodified) model when the option differs from the last run's (root appdata).

### DCM study results (2026-12-10, Matlab/dcm, results/20261209_233748; page Matlab/dcm/docs/index.html)
- Rerun through the plants PWL / GSSAM_DCM of simulate_converter (results/20261210_185227): the same errors to 3-4
  digits in buck / boost (harmonic models) and for the exact model (PWL; its means vs Simscape's on the same T/30 samples:
  trapezoids over 30 samples alone cost ~1 mA); Bidirectional slightly different (the Controller's compensation, from
  its estimate, replaces the study's period-mean sign). Runs 0.1 s: PWL 3.5-6.5 s, GSSAM_DCM edge 16-21 s, average in the
  Bidirectional 218-389 s (DCMSubsteps 5).
- Exact event-driven switched model (`dcm_exact`, now PwlConverter / plant PWL) vs Simscape, 7 cases: period means <= 0.39 mA / 0.07 mV RMS after the
  step and at the end, waveform <= 0.17 mA; 1-3 s per 0.1 s (Simscape 37-286 s). Pre-step mean error 21-25 mA in the boost
  and Bidirectional LV cases (waveform 0.05 mA there): not investigated.
- Harmonic model with interval indicators (`dcm_harmonic`), averaged IL error after the step: GSSAM 0.57-1.94 A (buck),
  10.7 A (boost), 4.3 A (Bidir LV) -> "edge" 0.026-0.073 / 0.23 / 0.083 A, "average" 0.009-0.023 / 0.019 / 0.13 A.
  Waveform after the step: GSSAM 1.95-10.5 A -> "edge" 6-31 mA. Order 6 "edge": waveform error 2-4x order 12's.
- The "average" predictor (Sun's d2) held for a period oscillates (buck 3 Ohm phases -0.89/-0.42/-0.69 A vs exact
  -0.82 A each); 3 predictions per T/3 step fix it (`Substeps=3`).
- Learnings summary: `Matlab/dcm/LEARNINGS.md`; open items #28-#32 in task_plan.md.
- Bidirectional HV 5 Ohm, d 0.383: two steady states through the per-phase dead-time compensation sign: symmetric
  (4.853 V, exact and harmonic agree) and phase 2 reversed (+0.83/-0.76/+0.83 A, 4.41-4.47 V, where Simscape is).
  The harmonic models start symmetric: 0.73 A pre / 0.82 A step error in that case only.

### CCM vs DCM plants: execution time (2026-12-10, dcm/benchmark_dcm_plants, results/benchmark_20261210_195833)
The 7 DCM cases (0.1 s), simulate_converter TimingRuns=3 (exec only, compile excluded; "average" in the Bidirectional
timed once); accuracy = the DCM study's avg_IL_step (period-mean IL error after the step, vs Simscape).
| plant | exec per 0.1 s, buck/boost | Bidirectional | x GSSAM_expint | avg IL err after step |
|---|---|---|---|---|
| GSSAM_expint 12 (default, CCM) | 0.58-1.3 s | 0.95-1.1 s | 1 | 0.56-10.7 A |
| GSSAM ode45 12 (CCM) | 9.9-15.8 s | 14.7-17.7 s | 12-18 | - |
| GSSAM_DCM 12 edge | 26-34 s | 37-57 s | 23-61 | 19-830 mA |
| GSSAM_DCM 6 edge | 10-13 s | 16-21 s | 10-22 | 25-830 mA |
| GSSAM_DCM 0 average | 12-17 s | 346-462 s | 13-490 | 1-820 mA |
| PWL (exact) | 4.2-5.7 s | 5.0-5.9 s | 4-7 | <= 0.4 mA |
| Simscape | 15-93 s | 35-66 s | 25-113 | reference |
- No DCM model is close to GSSAM_expint: PWL, the fastest, is 4-7x slower; the harmonic GSSAM_DCM 10-60x.
- PWL dominates the other DCM models: exact and 2-10x faster than GSSAM_DCM. GSSAM_DCM cost (profile, buck 3 Ohm 10 ms,
  3.1 s exec): expm of the 101-state matrix every T/3 1.13 s, dcm_harmonic_matrices 1.02 s, prediction 0.27 s, rest
  Simulink + extrinsic calls. GSSAM_expint recomputes expm only when d changes and is compiled.
- Caveat: GSSAM_DCM 12 edge took 26-57 s here vs 16-21 s in the study run (results/20261210_185227); 4.7 GB of swap in
  use and cores often at 400-900 MHz (AC on, cpu0 median 0.8 GHz over the run). PWL and GSSAM_expint matched the study.
  Ratios within one run are the comparison; absolute times are pessimistic.
- Speedups not tried: PWL compiled (codegen, no extrinsic; 5x5 expm), Phi caching by interval signature in GSSAM_DCM.
  Done 2026-12-11: next section.

### DCM plants speed-up (2026-12-11, results/20261211_000813 + benchmark_20261211_001928)
User (overnight): make the DCM methods faster, then rerun; only order 12 (fair against GSSAM_expint 12).
- Both plants compiled in their MATLAB Function blocks (no coder.extrinsic): `pwl_state` / `pwl_step` (PwlConverter
  class deleted; bitwise-identical results), `gssam_dcm_step` called every sample with its state in a persistent
  variable (passing the 2.6 MB state struct through the block every sample was 3x slower). Fixed-size arrays everywhere
  (`dcm_gates` 1x4 + count, `dcm_intervals` struct of 8 slots, numeric predictor codes).
- `SimCompilerOptimization` on in the model: results identical, PWL 2.2x and GSSAM_expint 16 % faster; cold build ~84 s.
  `SimIntegrity` off would give ~15 % more on GSSAM_DCM: not done (it drops the bounds checks; ask).
- GSSAM_DCM: per T/3 only the changed phase's blocks rebuilt (`dcm_phase_matrices`; bus block built directly, = P1
  version to 0). Per sample: intervals keyed on positions mod T and lengths rounded to `dcm_quantum` (2^-30 T, option
  p.dcm_quantum); a key seen once -> Taylor of e^{A Ts} on x (dense A*x, ||A Ts||_1 ~ 2.6 -> 1 substep, ~30 terms,
  0.10 ms); seen twice -> expm of the Van Loan matrix (1.1 ms) cached (32 slots), then Phi x + G u (0.002 ms).
  Error vs uncached: <= 1.7e-7 A, 2.7e-8 V (q = 0: 1e-12). Larger quanta (2^-16..2^-24 T) gave no speed in DCM.
- In DCM the predicted extinction time drifts ~6e-5 T per period while the bus settles, so keys never repeat and the
  Taylor step is the cost (~5 s per 0.1 s); in CCM / near-CCM the keys repeat (0.7 s).
- Tried and dropped: sparse / index-loop A*x (6.2 s vs 1.7 s per 30 ms), precedence `(dt/k)*A*term` (4.1 s; fixed to
  `(dt/k)*(A*term)`).
- Bug fixed on the way: `dcm_gates` dropped the wrong interval at zero length (d = 0 in Low gating kept the low IGBT on;
  Complementary at the clamp kept low across the dead time). Study cases unaffected.
- Study rerun (models exact, h12_ccm, h12_avg, h12_edge, gssam; 11 min instead of ~45): errors identical to
  results/20261210_185227 to 4 digits. Benchmark (TimingRuns=3, spread <= 3 %, battery, cores 0.4-2.2 GHz), per 0.1 s:
| plant | exec per 0.1 s | x GSSAM_expint | before (2026-12-10) |
|---|---|---|---|
| GSSAM_expint 12 | 0.47-0.49 s | 1 | 0.6-1.3 s |
| PWL (exact) | 0.59-0.81 s | 1.2-1.7 | 4.2-5.9 s |
| GSSAM_DCM 12 edge | 0.68-5.5 s (DCM cases ~5 s) | 1.4-12 | 26-57 s |
| GSSAM_DCM 12 average (study run) | 0.9-12.8 s | 2-27 | 69-382 s |
| Simscape (cached) | 15-93 s | 30-200 | same |
- PWL is now close to the default GSSAM and exact: the DCM plant to use. GSSAM_DCM stays slower than PWL in every case.

### Triangular-basis averaged model (2026-12-13, Matlab/triangle, results/20261213_235158)
User's idea: order-0 GSSAM + the ripple as triangles in C(t). Details and table: `Matlab/triangle/README.md`.
- The pk-pk ripple cannot be a state: Galerkin on φ is degenerate (<φ φ'> = <(u-d) φ> = 0); projecting on (u - d)
  gives Δ = d(1-d) T (qL·w)/L algebraically. Model = 4 states + y = C(t, d) x + D(t, d) u + jump map at the duty latches.
- Against Simscape (iload, 80 µH, R 1 Ω, step 0.383 -> 0.617): IL ripple 0.28 % in all three (GSSAM 12 0.26 %); load-side V
  final ripple boost 0.13 % (GSSAM 12 2.08 %), buck 1.06 % (1.09), Bidirectional HV 0.51 % (0.64); DC error = GSSAM's.
- Jump map: holding Δ over a period and jumping on every latch counted the voltage drift twice (step-window IL error
  +46 mA). The jump now takes only the duty change, at the same states. Without it, V ripple right after the step is 72-74 %
  (buck / Bidirectional); with it 4.0-4.2 % (GSSAM 12 2.7-3.0 %). Boost 0.2 -> 0.5: IL ripple after the step 1.17 -> 0.19 %.
- Pitfalls on the way: results' IL is z (power-flow direction), not i_dir*z; the duty must be the profile's, not
  sw.est.duty (Bidirectional: the written duty has the dead-time compensation, 0.5 V DC error).
- Found on the way (#57): GSSAM_expint's y_dc (res.t_dc, IL_avg) is held over each T/3 step, so compare_gssam's
  dc_step_err (0.27-0.40 A in the GSSAM tables) is a staircase artifact: GSSAM 0 and the triangle model, same equations,
  agree to 0.1 mA at the step instants. Not fixed.
- Not verified: the 0.28 % IL floor attributed to the neglected R curvature (R T/L ≈ 0.06); an exponential basis would test it.

### Triangle model: DCM and the plant (2026-12-14, Matlab/triangle, results/dcm_20261214_004857, 20261214_005044)
- DCM rows (Low / High gating), z = i_dir IL: L dz0/dt = d (v_on + v_off) - (2 L v_off/(v_on d T)) z0 - R z0, capacitor
  pC z0 + qC d^2 T v_on/(2L) (exact means of rise + fall + idle with Sun's d2 = 2 L z0/(v_on d T) - d). Linear when
  v_off/v_on is held over the phase's period: the exact step stays. Mode per phase at its latch (tri_mode): DCM only
  when the current at the pulse start reaches zero inside the period (edge) AND Sun's d2 < 1 - d (mean). Mean alone:
  a period starting high after a duty step up counted as DCM (buck 1 Ohm iload: 0.71 A mean error after the step, V ripple
  349 %); edge alone: boost 5 Ohm down 93 mA. Both: 7-25 mA in every DCM case. DCM -> CCM gets the jump map.
- Start: the CCM steady state (as Simscape / PWL start). Starting at the model's own DCM steady state gave 0.5 A / 3.4 V
  errors in the first window of buck 5 Ω (Simscape still settling from the CCM start, RC = 60 ms).
- dcm_cases: Triangle period-mean IL after the step 7-25 mA (GSSAM 12 0.56-10.7 A), inst 15-19 mA, 5-10 mA at the end;
  V inst end 30-34 mV in buck 3 / 5 Ω (#58); Bidirectional = GSSAM 12 (no dead time). Plant = prototype within 0.1 mA.
  Execution per 0.1 s: Triangle 0.19-0.21 s, GSSAM_expint 12 0.26-0.28, PWL 0.30-0.41 (one session).
- GSSAM study cases (iload): the buck's run DC error IL 9.7 mA (GSSAM 12 257 mA: the undershoot to zero, #1), V ripple
  boost 0.10 % (2.08 %); Bidirectional unchanged (no DCM in complementary gating).
- Model: Plant / PWL renamed Plant / Sampled (variant `plant == "PWL" || plant == "Triangle"`), its PWL converter moved into
  the Variant Subsystem Converter (PWL converter / Triangle converter, same ports). PWL results identical after the move
  (buck 5 Ω inst IL errors to 5 digits). The Triangle's u is the input over (t - T_sensor, t] (the Unit Delay), as the PWL's.
- Configurations run (Triangle vs PWL, 30 ms, means of the last 10 ms): Boost generator (LV) 13.744 / 13.750 A, Buck ZIP (LV)
  1.322 / 1.322 A, Boost ZIP (HV) 9.262 / 9.267 A; Boost PI: Triangle = GSSAM 12 (3.613 A, 10.838 V), PWL 0 A (#59).
- No algebraic loop (Triangle and PWL x Boost, Buck, Bidirectional LV / HV, PI, generator), model_check clean.
- #58 (2026-12-14, results/dcm_20261214_052747): the deep-DCM residual (buck 3 / 5 Ω V 34 / 30 mV at the end) was all mean
  offset (period-mean error = instantaneous). The mean equation L dz0/dt = d v_on - d2 v_off - <R z> is exact for any shape,
  Sun's area relation z0 = i_pk (d + d2)/2 is not with R_L = 0.1 Ω (R T/L = 0.06): the exact exponential pulse's steady
  state gives the PWL's final V within 0.1 mV (3 Ω) / 4 mV (5 Ω, PWL not settled). Fix: κ = exact area / triangle area
  (≈ 0.985 at d = 0.617), held per period with g; on-interval charge exact (linear in v_on). Now V end 1.9 / 21 µV, mean IL
  after the step 3.6 / 2.2 mA (were 24 / 25), boost 5 Ω down 3.3 mA (10). tri_steady_state's "own" option removed: unused,
  and its fixed point on g flipped between CCM and DCM (8.48 / 7.02 V, true 7.42).

### #5 and #13 (2026-12-14, user asked)

#5, the ~3 % V ripple error right after the step, is the metric, not a model. Buck 1 Ohm
(figure `Matlab/plant_models/results/ripple_step_20261214/ripple_step_buck_R1.png`, Simscape, SPS, PWL, GSSAM_expint 12):
- The load-side V_LV ripple is 57 uV peak-to-peak (interleaving cancels it). In the step window (5 periods from 21 ms)
  the period mean rises 0.23 V and curves (910 V/s at its end): the ripple operator y - centred mean then carries
  -T^2/24 V'' = -930 uV, 16 times the ripple, the same for every model.
- Every pair of models differs there by 1-1.5 uV RMS, both in the period mean (7 ppm of the transient) and in the
  ripple: SPS - Simscape 2.54 %, GSSAM_expint 2.67 %, PWL 3.17 %, GSSAM_expint - SPS 2.77 % (before the step 0.16-0.5 %).
  The error grows over the window with the curvature (SPS by period: 0.5, 0.7, 1.8, 2.7, 4.6 %); its spikes fall at the
  same instants with the same sign for every model, so they are in the reference (Simscape's solver, RelTol 1e-8).
- Not the reference's interpolation: on Simscape's own solver instants the same numbers (SPS 2.53 %). The boost's
  V_HV ripple is mV: SPS 0.04 % there; the IL ripple error after the step is 0.004 % (SPS) to 0.4 % (PWL) everywhere.
- Done (user, 2026-12-14): `compare_models` reports `ripple_step_err_V` in volts (RMS; the other ripple errors stay % of
  the ripple). Order 12: buck 1.56 uV, Bidir. HV 1.75 uV, boost / Bidir. LV 55 uV (of 3.8 mV); the buck's levels off at 1.5 uV
  from order 9, the Simscape - SPS floor. Order studies recompared on their saved runs (results/order_*_20261214_1432*, figures
  regenerated); the DCM and Triangle pages' tables converted from the saved % (exact: % x Simscape's final p-p / 100).

**Correction (2026-12-14 evening, after #4's fix):** the shared 1-1.5 uV was Simscape's sparse log, not its solver. With the
T/120 grid in the windows and each plant read at its own instants (results/plants_20261214_184903), the step V ripple error,
buck 1 Ohm: SPS 0.013 uV, PWL 0.001 uV, GSSAM / GSSAM_expint 12 0.26 uV, GSSAM_DCM 0.22 uV, Triangle 1.26 uV (Bidir. HV 1 Ohm
the same); boost 1 Ohm: SPS 0.05, PWL 0.006, Triangle 25, GSSAM_expint 54, GSSAM_DCM 62 uV (of 3.8 mV). The earlier check "on
Simscape's own solver instants the same numbers" compared on the same sparse points, so it could not see it. The -930 uV
curvature term is still there, the same for every model; what is left is the models' own error.

#13 no longer reproduces: order 3, ode45 against the exact step, V ripple error final window buck 1 Ohm 7.45 / 7.46 %, boost
1 Ohm 13.65 / 13.61 %, IL 2.17 / 2.17 %; ode45 at RelTol 1e-6 and 1e-8 equal to 4 digits (2.4 / 2.8 s against 0.44 s). The
2026-12-02 gap (10.1 against 7.7 %) came from the metric of then (operator and windows changed since).

### #4 (2026-12-14, user asked)

The final-window V_LV ripple floor of the GSSAM in the buck (1.04-1.09 % from order 12 to 45, 0.6 uV of 57 uV) is the
reference's sampling, not the model (buck 1 Ohm, GSSAM_expint order 12; figure
`Matlab/plant_models/results/ripple_step_20261214/ripple_floor_buck_R1.png`):
- Not truncation: order 45 0.595 uV against 0.625 uV; the error's spectrum peaks at 60 kHz (3 f_sw, the ripple itself), the
  GSSAM ripple 1.73 % larger than Simscape's there (phase 0.16 deg); Sigma i_L agrees to 0.02 %.
- The parameters agree: C_LV 12 mF in both, ESR [0 0] in Simscape, SPS a pure C.
- Simscape logs V_LV at its solver steps: 166 samples in 2 periods, up to 1.67 us apart; linear interpolation between them
  cuts the peaks of the parabolic ripple. The GSSAM resampled at Simscape's instants: 60 kHz amplitude -1.67 % (now +0.04 %
  from Simscape), ripple error 1.09 % -> 0.33 % (0.19 uV), about the initial window's floor. SPS (238 samples) agrees with
  Simscape for the same reason.
- Fixed (user, 2026-12-14: both): Simscape / SPS log on a T/120 grid besides their solver steps (`p.sw_log_spp`,
  `OutputOption` AdditionalOutputTimes: same solver steps, execution unchanged; Refine 2 was 10x slower), inside the
  comparison windows only (`gssam_windows(...).log`: over the whole 0.71 s generator run the grid was 1.7 M points and
  MATLAB was killed out of memory, 3.5 GB; the plant and DCM studies' references, run before, keep the whole-run grid:
  same ripple numbers, the DC means from a few more points), and
  `compare_models` reads both sides' ripple at the plant's own logged instants, each instant weighted by the time it stands
  for (`common_instant_error`). Reading the plant at Simscape's instants instead was tried first: with the ESR the bus
  voltage jumps at the edges, and GSSAM_expint (402 points / period, denser than Simscape's 171) was read inside its own
  interpolated edges (boost V ripple error 3.8 % -> 0.03 % with the plant's instants). Every V ripple number moves.
  #53 (PWL's T/30 samples) is the same mechanism on the plant's side.

### Capacitor ESR 21 mOhm (2026-12-14, user measured)
**Set back to 0 in the models (user, same day): `capacitor.ESR` = 0, `capacitor.ESR_nominal` = 21 mOhm kept.** With it the
Simscape boost generator run (0.71 s, before: 2.67 M solver points, 754 s) went > 20x slower (20 ms not done in 6 min) and
MATLAB was killed out of memory twice: the LV bus, fed by the diode bridge, then jumps 21 mOhm x the phase current (~0.5 V)
at every PWM edge. The plant code below stays (with ESR = 0 it is the old model: `gssam_esr` returns A, B unchanged,
`gssam_bus` v_C); the side circuits' C_src back to r = 1e-6. The plant and DCM studies were rerun with the ESR at
15:51-16:46 (results plants_20261214_155140, dcm_20261214_162125: not used, superseded by the rerun with ESR = 0).

21 mOhm per bus (the 12 mF bank of each bus, LV and HV: `capacitor.sldd`, `p.ESR`), in every plant (user). With it the bus
voltage ripple is mostly ESR x ripple current: buck 1 Ohm V_LV 57 uV -> 7.0 mV p-p, boost 1 Ohm V_HV 3.8 mV -> 0.48 V.
- Simscape: `half_bridge_3ph` mask ESR; SPS: `half_bridge_3ph_sps` new mask parameter ESR (RC branches); the side
  circuits' C_src (GSSAM / Sampled inputs) r = ESR (was 1e-6).
- Averaged plants: the last state stays v_C; the bus voltage V = g (v_C + ESR (sum_i ic_i z_i - I_load)), g = 1/(1 +
  ESR/R_load) (`gssam_esr`, `gssam_bus`, `dcm_bus`). The inductors then see products of two phases' switching functions:
  taken exactly (`esr_products`: Fourier coefficients of the overlap pulse), not as the product of the two truncated series,
  which loses the product's mean (boost 1 Ohm: 6 mV of mean V_HV error at order 12, 44 mV in the Triangle / order 0).
- References: `interleavedConverterModel(..., ESR_on=true)` derives the same from the time-domain circuit (V solved with
  R_ESR, u_i^2 = u_i, u_i u_j = overlap pulse; placeholders during the projection), `build_symbolic_gssam` writes
  `gssam_ss(..., R_ESR)` (folder `*_esr`); `test_gssam_matrices` checks against them with the 21 mOhm (user: remake the
  references with the right value, not ESR = 0). CasADi uses the order-0 model with the ESR.
- Approximations: GSSAM_DCM's output uses the CCM pulse for ic; its DCM predictor V_load uses the v_C mean; the Triangle in
  DCM takes the phases as on / off over d / 1 - d for the ESR products and leaves the V-dependent part of i_in out of the bus
  algebra; the GSSAM coupling (circuits) uses I_load averaged over the last step; the CasADi generator's source-side ESR is
  left out; the Controller's models (control_task, observers) keep a pure C.
- First checks, buck / boost 1 Ohm step (final window, against the new Simscape): PWL V ripple 6e-6 % / 7e-5 %;
  GSSAM_expint order 12 2.1 % / 0.03 % (buck: the summed triangles keep harmonics 3, 6, 9, 12 only; Triangle 0.14 %).

### ESR 21 mOhm retried with adaptive zero crossing (2026-12-15 evening, scratch esr_test; CPU on the charger, 400 MHz)
Simscape, 10 ms, the capacitor dictionary's ESR overridden (setVariable):
- DC source (boost_R1_step): ESR 0 47 s, ESR 21 mOhm 46 s; total IL 7-10 ms 27.3013 -> 27.2783 A. The ESR costs nothing here.
- AC sources: boost_gen ESR 0 201 s (runs); boost_gen and boost_variac with ESR 21 mOhm both stall at t ~ 7e-13 s until the
  600 s limit (90 k / 600 k log points at that instant), with or without adaptive location (the plain settings stall the
  same). So the "> 20x slower" of 2026-12-14 is a stall at the start of the AC-source runs, not a cost per PWM edge, and
  it is not the #77 zero-crossing chatter. The runs had no stored operating point (p.src_op absent): not an op mismatch.
Options to allow the ESR (not done; the user's choice):
1. ESR on the buses without a rectifier only (the DC-source and load-side buses; the rectifier's bus keeps 0): works now, partial.
2. Find the stalling block first (Simscape statistics / solver profiler on a 1e-9 s run), then fix there: likely the diode
   bridge feeding a node that is no longer a pure capacitor (V_bus = v_C + ESR i jumps with the diode current).
3. A small capacitor without ESR in parallel with the bank on the rectifier bus (film / snubber, e.g. 1-10 uF; real DC links
   have one): the bus node stays a state, so the diode bridge sees a stiff node again. Physics change: small, to check.
4. Start the AC runs from an ESR-0 operating point and switch the ESR on after a few periods (or a pre-run's op with ESR):
   only if the stall is the consistent-initialization at t = 0.
5. Local fixed-step solver (Simscape partitioning / backward Euler, T/100-T/200) for the network: no event iteration; changes
   the reference solver, needs an accuracy check against the ode23t runs.
6. ESR as an output only (V_bus = v_C + ESR i_C computed in the logging): the solver sees a pure C; the converter then misses
   the ESR's ripple on its bus voltage (mean effect 0 in steady state). Cheapest, least faithful.

Option 4 tested (2026-12-15 evening, scratch esr_op; off the charger): 2 ms with ESR 0, the Simscape operating point at
2 ms, then 1 ms from it with ESR 0 and with 21 mOhm:
- Variac: ESR 0 9 s, ESR 21 mOhm 9 s: from a running state the ESR costs nothing. Its stall is the start only (the
  consistent initialization at t = 0).
- Generator: ESR 0 13 s, ESR 21 mOhm reached only 30 us in 307 s (time limit): it gets past the start but stays ~1000x
  slower. Its problem is not (only) the start: something in the generator circuit with the ESR (its winding L and the
  commutation overlap of the bridge) keeps the solver at tiny steps.

### ESR option 5: Simscape network on a fixed-step local solver (2026-12-15)

Scratch `opt5.m`: the Simscape plant's Solver Configuration with UseLocalSolver on (setBlockParameter, model unchanged),
10 ms open loop, off the charger. Reference: ode23t, ESR 0. IL_U diff = RMS of the phase-U current difference on a 50 ns grid,
7-10 ms; IL = time-weighted total mean 7-10 ms.

| Case | Solver | ESR | Wall | IL (A) | IL_U diff |
|---|---|---|---|---|---|
| boost_R1_step | ode23t | 0 | 9 s | 27.3013 | - |
| | partitioning T/1000 | 0 | 17 s | 27.3323 | 12 mA |
| | backward Euler T/1000 | 0 | 24 s | 27.3362 | 12 mA |
| | partitioning T/200 | 0 | 15 s | 27.2199 | 242 mA |
| | partitioning T/1000 | 21 mOhm | 15 s | 27.3126 | 5 mA |
| boost_variac | ode23t | 0 | 37 s | 14.1947 | - |
| | partitioning T/1000 | 0 | 18 s | 14.2715 | 36 mA |
| | partitioning T/200 | 0 | 13 s | 14.0274 | 86 mA |
| | backward Euler T/1000 | 0 | stopped 8.1 ms at 400 s | - | - |
| | partitioning T/1000 | 21 mOhm | 18 s | 13.7742 | 763 mA (ESR effect, not checked) |
| boost_gen | ode23t | 0 | 36 s | 10.5620 | - |
| | partitioning T/1000 | 0 | 18 s | 10.5816 | 14 mA |
| | partitioning T/200 | 0 | 12 s | 10.4887 | 47 mA |
| | backward Euler T/1000 | 0 / 21 mOhm | stopped 8.2 / 7.1 ms at 400 s | - | - |
| | partitioning T/1000 | 21 mOhm | 19 s | 10.6289 | 37 mA |

Partitioning T/1000 runs every case with the ESR (ode23t stalls with AC sources) and is faster than ode23t with AC
sources. Its waveform error vs ode23t (12-36 mA RMS, means 20-80 mA) is of the order of the averaged plants' errors, so
as the reference it would blur those comparisons: T/2000 and a check of the variac's 0.76 A ESR effect (e.g. PWL with
21 mOhm) are open. Not adopted.

Decision (user, 2026-12-15): no ESR on a bus fed by a rectifier; 21 mOhm on every other bus (`capacitor.ESR`, `simulate_converter`
`ESR_bus` = [LV HV] read by the Simscape / SPS power stages), ode23t kept. Check, 5 ms, total IL 3-5 ms, Simscape vs PWL:
boost_R1_step 28 s, 27.3096 / 27.2810 A; buck_R1_step 12 s, 3.5496 / 3.5545; bidir_hv_R1_step 10 s, 3.4431 / 3.4142;
boost_variac (ESR_bus [0 0.021]) 34 s, 11.4287 / 11.4249; boost_gen 29 s, 10.3329 / 10.3314. No stall.

## Telemetry rate budget (estimate, 2026-12-10)
Path: control ESP32 (1 kHz loop) -SPI 2 MHz, 176-byte frame (41 floats)-> comm ESP32 -UART 115200 ASCII-> PC. Today
10 Hz (SPI_POLL_PERIOD_MS = 100; the bench CSVs step 0.1 s). Limits, N = values per sample (today 17):
f_max = min(f_ctrl = 1 kHz, baud / (10 B_uart), 1 / (8 B_spi / f_spi + ~40 us)); B_uart ~ 14 + 7.4 N (ASCII "%.4f"),
10 + 4 N (binary float), 10 + 2 N (int16). N = 17: ASCII 82 / 659 / 1182 Hz at 115200 / 921600 / 2 M baud; binary
float 148 / 1182 / 2095 Hz. SPI as is: ~1.3 kHz (17 floats only: ~2.8 kHz). UART is the bottleneck; 1 kHz (every
control sample) needs ~921600 baud + binary, or 2 Mbaud ASCII, and the SPI poll synchronised / batched with the loop.
Not implemented (estimate only).

## MCPWM duty resolution (2026-12-10, from the IDF v4.4.2 driver source; not measured)
`pwm.c` keeps the legacy driver's default clocks: group 160 MHz / 16 = 10 MHz, timer 10 MHz / 10 = 1 MHz. At
20 kHz the period is 50 ticks: duty steps of 2 % (1 us), and `mcpwm_set_duty` truncates (floor of peak*duty/100),
so the applied duty is up to 2 % below the command. The simulation's MCPWM does not quantize the duty. Possible
fix (not done; awaiting the user): `mcpwm_group_set_resolution` / `mcpwm_timer_set_resolution` up to 160 MHz
(8000 ticks, 0.0125 %), or 10 MHz timer (500 ticks, 0.2 %) keeping the 100 ns dead-time units.

## Bench telemetry implementation (2026-12-10, Phase 13)
- Frame: `magic 0xCAFE | seq (control period counter) | mask | groups | CRC16/X-25`, built by the control ESP32
  (`telem_encode`, `communication.c`) and forwarded unchanged by the communication ESP32. Column table `telem_cols`
  (name, type, scale) in `telem_values_t` order (types.h), checked by a static assert; the PC reads it from `INFO`.
  Default frame 51 B (G1 has 6 values: the I_HV pseudo-measurement included), every group 211 B.
- SPI master: one exchange per control period (1 ms), transfer length from the mask of the last frame (the slave owns
  the mask, so the master follows a `G` change after one dropped frame). Not synchronised with the control loop: a
  period may come twice (dropped by seq) or be skipped (gap). The slave's per-transaction `ESP_LOGI` removed (1 kHz).
- UART: driver with a 4 kB TX buffer, stdout through the driver; a frame is forwarded only with 1 kB left for text.
  `B <baud>` switches at runtime.
- Applied duty (G4): `mcpwm_get_duty` x period ticks, rounded (exact for up to 8000 ticks); sent as ticks.
- Loop time: `esp_cpu_get_ccount` / `esp_clk_cpu_freq`; the first period saturates (65535 us, flagged as overrun).
- Checks: xtensa-gcc `-fsyntax-only -Wall -Wextra` for Boost / complementary, COMMS_MODE on, IL_OUT_WITH_SENSOR (clean);
  the encoder compiled on the host and decoded by `telemetry_frame.py` (every value within 1/2 LSB, seq wrap,
  saturation flags, a corrupted byte dropped by CRC); `serial_telemetry.py` against a fake ESP32 on a pty (INFO,
  G, gaps, a duplicate, overruns, CSV).
- Found on the way, fixed the same day (user): `model.c` Buck branch used `SIG_I_LOW` (#40): `model_derivatives` takes
  the load current of the capacitor's side (`model_load_current`: I_HIGH in Boost / complementary, sum(IL) - C V_LV'
  in Buck, as the simulation's `load_balance`). The capacitor derivative was `sum - I_load/C` (sum not divided by C):
  now `(sum - I_load)/C` in every mode (simulation: C V' = sum(a IL) - I_load). #41: in OP_MODE_STANDALONE the `I`
  command was ignored (IL_ref = IL_eq + a Kp_V = 0 voltage loop). User (2026-12-10): IL_eq only makes sense inside a
  voltage loop (with a fixed voltage, as in open loop, it means nothing), and whether a voltage loop needs it depends
  on its method. Now `VOLTAGE_CTRL` (config.h): OFF (default) IL_ref = `I` command, IL_eq never evaluated; PI_EQ
  IL_ref = IL_eq(Vout_ref) + PI of the regulated side's voltage error (closed loop only; placeholder gains, #43).
  OP_MODE_INTEGRATED with a voltage loop is a compile error (the larger system gives IL_ref). G3 = IL_ref used;
  `vctrl` in TINFO. `p11` / `p22` were `{1.0}` (first signal only): 1 for every signal now.
- #42 (fixed the same day): PLANT_ID_ON / LOAD_ID_ON didn't compile (`observer.c`: no calibration.h / math.h /
  optim.h includes, `SIG_V_IN` / `SIG_V_OUT` / `SIG_I_OUT` undeclared, `clamp_array` only in control.c). Ported the
  simulation's equations (control_task.m plant_id_update / load_id_update): the plant ID regressed on the model's IL'
  (`x_dot_model`, computed from theta_sys itself: zero residual, nothing learned), now on the KF's `x_dot_hat`; Buck
  and complementary residuals added (load side by PWM_MODE as model.c); load ID on LV in Buck (I_load by the
  balance). `clamp_array` moved to optim.c.

## Firmware C code in the simulation (2026-12-10)

`Firmware/main/control.c` split: `control_step.c` / `.h` (hardware-free: laws, Kalman, identification, voltage
loop; `control_params_t` with the old hard-coded values as `control_params_default`, `control_state_t`,
`control_refs_t`), `control.c` the ESP32 glue (ADC -> `control_step` -> PWM -> telemetry). Hardware-free headers
`control_config.h` (mode selections `#ifndef`, overridable with `-D`) and `control_types.h`; `config.h` /
`types.h` include them. The MEX (`converter_control/controller/firmware`) compiles `control_step.c`, `model.c`,
`observer.c`, `optim.c` unchanged.

Found by it: **the firmware's feedback linearization had the sign of L*u_IL inverted** in Boost and complementary
(`d = 1 - (num + L u)/den`, `d_top = (num + L u)/V_HV`): positive feedback on the current error, the boost
current ran away (phases at -12 / 107 / 99 A within 60 ms in the CasADi run). Fixed to `- L u`, as
`control_task.m` (`duty_fb_lin`) and L IL' = V_LV - R_L IL - (VD + V_HV)(1 - d); Buck keeps `+` (the simulation's
too). After the fix: Boost FL within 0.14 A of `control_task`.

Comparison (Boost, LV DC, HV 5 Ohm, Kalman, CasADi, 80 ms, reference 9.26 -> 8 A at 20 ms):
- Open loop: plant current within 1.2e-6 A; estimates within 0.012 (IL, V) / 0.04 A (I_HV) after 10 periods,
  the start differs (the first KF steps), 1e-7 after 200 periods (step-level test, random measurements).
- Feedback linearization (Kp_i 440, Ki_i 9.87e4): IL 6.9 (MATLAB) vs 7.0 A (firmware), duty 0.272 / 0.278.
  Both settle ~1 A below the 8 A reference: same in both codes, not from the port (later: not an offset, see #47).
- PI (Kp_i 6.3e-4, Ki_i 0.04): MATLAB 9.17 A (duty 0.38), firmware 3.75 A (duty 0.018). Not a port error: the
  firmware has **no bumpless start** (duty 0, integrators 0 at boot and when the mode switches from open loop,
  the integrator does not run in open loop), and `duty_in_range` is strict (`d > DUTY_MIN`), so at duty 0 the
  integrator stays frozen and only Kp err moves the duty. On the bench: closing the loop from an open-loop
  duty drops the duty to Kp err (≈ 0) at once. Decision for the user (behaviour change): preload the integrator
  at the switch (as `control_task`), and/or integrate when the error drives the duty out of saturation.
- `controller_settings` leaves Kp_i = Ki_i = 0 without gains: the wrapper refuses closed loop then (it used to
  fall back to the firmware's built-in gains).

### Anti-windup, complementary PI, Simulink plants (2026-12-10, user)

User: keep the firmware's start (duty 0, integrator 0: no preload, as on the bench), fix the strict limits.
- Anti-windup, firmware and `control_task.m` alike: `d > DUTY_MIN && d < DUTY_MAX` froze the integral for good
  once the duty sat on a limit (duty 0 at start: only Kp err moved it). `>=` would disable the anti-windup (a
  clamped duty is always inside), so now conditional integration: the integral stops only while the driven duty is
  at a limit and the error pushes it further out (`integrator_free`; direction +1 Boost / Buck, -1 complementary,
  where raising d_top lowers IL). No other strict limit comparison in the firmware or `control_task.m`.
- Similar sign bug: the firmware's complementary PI wrote `duty_top = u` (positive feedback); now `1 - u`, as
  `control_task`. (Unnoticed so far because Kp_pi there is 3.8e-6.)
- The firmware's KF started at x = 0 (`control_task` at the first measurement): changed the same day, see
  *Code comparison on every plant* (it steered the identification).
- #46: `control_task.m` dispatches on `ctrl.code` (coder.extrinsic in the Controller block); no `.slx` change.
  GSSAM_expint Boost PI: steady state 8.03 / 8.04 / 7.96 (firmware) vs 7.99 / 8.05 / 8.06 A; the start differs
  (plant at the d0 = 0.38 steady state, firmware at duty 0: IL swings to -22.5 A in the GSSAM, below the zero
  current a diode boost can't reach, #1). FL in both codes settles ~1 A under the reference (Boost 6.9 / 7.0,
  Bidirectional 6.4 / 7.1 A with ref 8): shared by both codes (later: a poorly damped loop, not an offset, #47).

### Code comparison on every plant (2026-12-10)

`control_task.m` vs the firmware C code (`ControllerCode`), 80 ms, reference at 85 % of the open-loop current at
20 ms (Boost / Bidirectional 7.9 A, Buck 1.1 A), PI gains 180 Hz / -60 deg, FL pole placement (ts 20 ms, zeta 0.7),
Kalman observer, load ID Adam in both. Mean phase current over the last 20 ms, MATLAB / firmware [A]:

| Plant | Converter | Open | PI | FL |
|---|---|---|---|---|
| CasADi | Boost | 9.264 / 9.264 | 7.948 / 7.923 | 6.758 / 6.817 |
| CasADi | Buck | 1.323 / 1.323 | 1.127 / 1.110 | 1.647 / 1.214 |
| CasADi | Bidirectional | 9.264 / 9.264 | 7.947 / 7.923 | 6.238 / 6.800 |
| GSSAM_expint | Boost | 9.268 / 9.268 | 7.937 / 7.913 | 6.592 / 6.737 |
| GSSAM_expint | Buck | 1.323 / 1.323 | 1.130 / 1.116 | 0.525 / 0.980 |
| GSSAM_expint | Bidirectional | 9.268 / 9.268 | 7.936 / 7.913 | 5.953 / 6.544 |
| Simscape | Boost | 9.269 / 9.271 | 7.936 / 7.896 | 6.598 / 6.748 |
| Simscape | Buck | 1.326 / 1.326 | 1.126 / 1.068 | 0.668 / 0.988 |
| Simscape | Bidirectional | 9.268 / 8.229 | 7.935 / 7.902 | 5.961 / 6.799 |
| SPS | Boost | 9.269 / 9.270 | 7.936 / 7.893 | - |
| SPS | Buck | 1.329 / 1.329 | 1.127 / 1.069 | - |
| SPS | Bidirectional | 9.270 / 8.230 | 7.934 / 7.899 | - |

- Open loop identical (CasADi / GSSAM within 1e-6 A) except Bidirectional on the switching plants: the
  simulation's dead-time compensation (complementary gating on Simscape / SPS only, `simulate_converter`
  t_dead), which the firmware does not have (convention). PI: same steady state everywhere (within 0.06 A).
- FL: the laws are the same (the firmware's duty rebuilt by `control_task`'s FL formulas from its own telemetry:
  within 1e-7 in the three modes) and without noise Boost / Buck FL agree to 1e-5 A once settled; the FL rows
  differ because the FL loop is poorly damped at 1 kHz (#47) and the two codes start differently (bumpless
  preload vs duty 0).
- Firmware fix found here: the estimator start. The firmware's KF started at x = 0 (first derivative ~z/Ts) and
  the identification took its first Adam step on that; with beta1 = 0.94 it set the direction for many steps
  (Boost R_L went down to 0.057 while the simulation's went up to 0.126). Now as `control_task`: the prediction
  starts at the first measurement, identification and integration skip the first period (`s->started`). After
  it, open loop with plant + load ID: theta within 4e-4, estimates within 5e-6 in the three converters.
- Load ID (both codes): IDC ~15 A (Boost) / 3.6 A (Buck) for a pure resistor after 80 ms (still converging).
- FL + plant ID unstable in both codes (R_L, VD at their lower bounds, Boost IL 2.6 A at 80 ms in MATLAB).

#47 (FL "offset"): not an offset: the FL current wanders about the reference (Boost CasADi 9.5 -> 6.2 -> 8.7 ->
5.5 -> 6.5 A over 300 ms with ADC noise; without noise still 9.56 A against 7.9 at 150 ms, swing 0.9 A); the
estimate follows the plant current. Poorly damped FL loop at 1 kHz with these gains (Kp 400, Ki 8.16e4).

How to compare the two controller codes (learned in #44-#48):
- Same law check, independent of the trajectory: rebuild the firmware's duty from its own telemetry (`tv`:
  estimates, theta, integral) with `control_task.m`'s formulas; a closed-loop difference alone does not tell a
  port bug from a different start on a poorly damped loop.
- Remove the noise (`p.adc_noise_counts = 0`) to separate code differences from noise-driven wander.
- Compare open loop with identification on first: it checks the observer and the identification without the
  loop's feedback, and it is what exposed the estimator-start bug.
- Gains: pass designed gains (`current_control_gains`) explicitly; `controller_settings` leaves them at 0.
- The MEX keeps state in C statics: `clear firmware_control_task` before each run (`simulate_converter` does it;
  a `SimulationInputOnly` caller must). `build_firmware_control` rebuilds when any source or header is newer.
- Pass MEX commands as char (`'step'`), not string.
- The Buck has no steady state at the Boost's 8 A per phase: take the reference relative to the open-loop current.

### #57 and #59 (2026-12-14)

- #57: GSSAM_expint's `y_dc` (res.t_dc, IL_avg) is sampled every T_sensor = T/30 but updates only at the T/3 steps (runs of
  10 equal samples), so interp1 in compare_gssam reads a staircase. Right after the duty step the mean moves about 0.8 A per
  T/3 step (boost), so the staircase alone gives a step-window RMS error near half a step. Step-window DC error IL against
  Simscape: logged 0.396 / 0.391 A (boost, order 0 / 12), 0.272 / 0.272 A (buck); the same logged values read only at their
  updates, linear in between: 7.1 / 5.5 mA, 3.9 / 3.9 mA; the period average of the order-12 waveform itself: 0.4 / 0.1 mA.
  Script: scratch check57 (step window of gssam_windows, iload, 80 µH). The initial / final windows are not affected (the
  mean is flat there).
- #57 fixed: `gssam_results` keeps the GSSAM_expint y_dc samples at the step instants (t/h integer). When the plant's sample
  rate became T_sensor, y_dc kept updating once per step; the 2026-12-02 study runs were logged per step, so their tables were
  right. Reruns 2026-12-14 equal them (order 12 step-window DC error IL boost 5.52 mA, buck 3.86, Bidirectional HV 3.86; whole
  run 9.2 mA / 0.257 / 0.261 A). Plant benchmark's GSSAM rows: whole-run 0.2607 A unchanged. GSSAM_DCM: updates every sample.
- #61 (found with #57, variac Boost, 60 ms, scratch check57_obs): after the fix y_dc(t) equals the waveform's centred average
  [t - T/2, t + T/2] within 0.5 mA; compare_filters takes y_dc at tc = tk + T/2, i.e. the average over [tk, tk + T], T/2 later
  than its documented reference (rms 75 mA against [tk - T/2, tk + T/2]; old staircase vs new 25 mA). Saved 2026-12-08 data:
  true IL1 vs the waveform's centred average at tc 7-137 mA rms (generator / variac). Fixed 2026-12-14 (user):
  `compare_filters` builds every reference from the saved waveform (`period_references`: the centred period average at tk, the
  variac's 360 Hz average of it centred at tk, the derivatives as before), so a saved data.mat gets the same references as a new
  run. New vs saved IL1 reference: generator 24 / 14 mA rms (1 / 2 kHz), variac 274 mA rms (its 360 Hz ripple on the mean).
  Rerun on the 2026-12-08 simulations (results/filters_20261214_105039): derivative metrics unchanged (the filters' outputs
  are the same); IL1 value errors lower, generator 1 kHz burst step error KF + source model + load ID 0.130 -> 0.099 A (now the
  best; KF + load ID 0.112 -> 0.128 A); variac step 0.603 -> 0.591 A. The chosen option wins 9 of 12 summary cells (was 7).
- #59: cause in `pwl_step` conduction: an idle phase with gate 0 returned IDLE without the diode test, so it stayed at zero
  until the next turn-on, which at duty 0 never comes. Boost PI (duty saturating at 0 after 1 ms, V_HV falling from 17 V
  through R_load): from 6.2 ms V_HV < V_LV - VD, Simscape's high diode conducts, the PWL kept 0 A and V_HV fell to 2.4 V. Fix:
  the forward-bias test V_LV - V_HV - VD > 0 for an idle or zero-current phase with no gate (HIGH_POS, idle cleared),
  checked at every interval start (events and samples). After: 3.613 A / 10.838 V = Simscape; max |dIL| vs Simscape 0.034 A
  in 3-10 ms (old 4.6 A), 0.003 A in 10-20 ms. The 0.126 A peak at 1 ms is pre-existing (the run is unchanged before 6.2 ms).
  This run also exercises the dcm_gates d = 0 path (Untested changes, 2026-12-11) in Low gating.

### #62 Dead time in the Triangle (2026-12-14)

- Physics used (`triangle/tri_dead_time.m`): complementary gates, each turn-on t_dead after its PWM edge. In a dead interval
  the current's sign picks the diode (IL > 0 high diode, node V_HV + VD; IL < 0 low diode, node -VD) and that diode always
  drives the current towards zero. If it reaches zero both diodes block: IL = 0, node at V_LV, until the next gate turns on.
- First version (all-or-nothing shift by the edge current's sign): chattered at the zero-crossing case. Second (partial shift, the
  current passing to the other diode at zero): wrong physics, and its duty is steep in the edge current (0.32 per A); latched
  per period it oscillated with period 2 (d 0.617 / 0.583, circulating current 1.18 / -1.31 A). Third (idle at zero):
  stable, per-period gain 0.1-0.16.
- Edge current at turn-off: the low gate raises IL at (V_LV + VD)/L while negative (low diode) and V_LV/L above zero. Using
  V_LV/L throughout flipped phase U's turn-off edge to the wrong diode (Simscape +0.09 A, predicted -0.06 A) and left V_LV
  0.3-0.4 V low before the step in the 5 Ω case.
- Source on LV: the per-edge rule = the fixed `p.t_dead_shift` (prototype, D_bot = d0 + t_dead/T: the same state to 6
  digits). The Triangle's 5 mA offset to Simscape there (GSSAM 12: 1 mA) is the averaged CCM steady state's, there before.
- Source on HV 5 Ω: before the step the Controller's sign(IL) compensation gives phases U, W D_bot 0.577 and V 0.657 (#19);
  the phases settle with a circulating current (Simscape +0.83 / -0.71 / +0.83 A, still drifting: V reaches -0.76 A by 20 ms).
  The equilibrium is set by the edges' idle times: very sensitive (0.007 of duty ≈ 0.1 A). Triangle +0.88 / -0.93 A,
  V_LV 4.11 vs 4.41 V; the 3 ms after the step inherit it (1.39 A max). Open: #63.
- #63 fixed: a dense PWL period (pwl_step at T/3000, constant D_bot 0.577 / 0.657 / 0.577) reproduces Simscape's equilibrium
  (-0.826 / +0.770 A, V_LV 4.41). At that state the straight-segment rule gave d_U 0.5937 where the averaged rows need 0.5865:
  (1) the idle's share of high is (V_LV + VD)/(V_HV + VD) in the leg's own terms, not V_LV/V_HV; (2) the R i drop (R 0.1 Ω,
  i ≈ 1.7 A, 3 % of the 5.2 V slope) moves phase U's zero crossing 0.8 µs (turn-off edge current 0.071 vs 0.097 A). The
  period walk with exponential segments and the leg's v_L(u) = a + b u gives 0.5865 / 0.5990 (needed 0.5865 / 0.5989).
- Source on HV 1 Ω: the large transient within 3 mA; 160 mA at 23.1-23.6 ms, where the mean comes back to 0.8 A and the edges
  idle (the same regime as the 5 Ω case).
- The duty step of `duty_profiles("step")` at 20 ms is written by the Controller at 21 ms (writes every 1 ms); a window from
  20 ms misses it (first run of run_triangle_dead_time measured 20-20.25 ms).
- Untested-changes run (2026-12-14, 30 ms, period-mean IL / load-side V, Triangle against PWL unless noted). PI (the
  control test's design, 180 Hz / -60 deg discrete), reference step at 10 ms: Bidirectional source HV 3 A 2.0 mA RMS / 25 mA max,
  source LV 12 A 2.0 / 10 mA (PWL vs Simscape 68 mA RMS, 0.96 A max at the start), Buck 3 A 2.0 / 26 mA. Open loop: Bidirectional
  LV generator 14 mA RMS (0.17 A max, start), Boost LV variac 4.4 mA, Buck HV generator 3.2 mA, Bidirectional HV ZIP 5.3 mA,
  Boost LoadCurrent 5 A 6.2 mA. Bidirectional source HV 0.5 Ω: Triangle = PWL (1.7 mA), both = Simscape after 10 ms (1 mA;
  2.2 A max in the first 3 ms, the start-up bump, #11). Bidirectional source LV 5 Ω d 0.1 (light load, edges near zero):
  0.6 mA (PWL = Simscape to µA). SourceOperatingPoint: Boost generator restarted from the Triangle's src_op starts flat
  (13.745 A against 13.739 A at the end of the first run), then 7.3 mA RMS from PWL.
- FL (pole placement, Kp 267) on the Bidirectional source LV, ref 12 A at 10 ms: PWL / Triangle / GSSAM 12 against Simscape
  85 mA / 0.32 A / 1.22 A RMS. The loop leaves the phases ±2 A apart and swinging (#47, poorly damped); it amplifies the
  plants' small differences, and the Triangle sits between PWL and the GSSAM. Not a Triangle defect; the FL damping is #47.
- A first PI run with pole-placement gains (ts 30 ms) gave Kp < 0: the per-phase currents drifted apart 3 A for 20 ms in
  every plant (Triangle 0.23 A RMS from PWL). The control test's frequency-response design does not do it.

### Untested-changes run (2026-12-14)

Scratch scripts (not in the repo); 30-80 ms runs, period means. Results per entry of *Untested changes*:
- #59 PWL release, High gating: Buck d 0.05 with LoadCurrent -5 A into the LV bus (no resistor): V_LV charges and clamps at
  12.97 V (V_HV + VD + 1.67 A x R), -1.667 A per phase back to HV through the high diode. No Simscape reference: the Simscape
  plant ignores LoadCurrent without an error (V_LV stays at 0.3 V; #67). Complementary with edges near zero: Bidirectional
  source LV 5 Ω d 0.1, PWL = Simscape to 2 µA.
- dcm_gates zero-length fix: Boost d = 0 PWL = Simscape (5 nA); Bidirectional at the duty clamp d 0.02 15 µA.
- GSSAM_DCM options, buck 3 Ω duty step against PWL (IL period-mean RMS): order 12 "edge" 24 mA, order 6 50 mA, order 0
  "average" + 5 substeps 18 mA ("average" without substeps 0.47-0.51 A, as the help says), "ccm" 0.99 A (no DCM, expected).
  **"edge" with DCMSubsteps > 1 diverges** (2: 9.0 A, 5: 5.5 A, 10: 1.9 A RMS): the re-prediction inside the period
  reads the current at a pulse start already passed (#65).
- PWL / GSSAM_DCM closed loop, PI buck 3 Ω 0.76 A: PWL vs Simscape 0.5 mA RMS, GSSAM_DCM vs Simscape 8 mA; boost PI 8 A
  GSSAM_DCM vs PWL 7 mA. ControllerCode="Firmware" on PWL: same final current (0.764 A); 0.5 A RMS over the run from the
  firmware's start at duty 0.
- Firmware MEX (GSSAM_expint 12, 80 ms, reference at 20 ms), final mean MATLAB / firmware: Buck PI 2.903 / 2.872 A (ref 3,
  still settling), Bidirectional source LV PI 8.005 / 8.015 A, Boost generator PI 12.006 / 12.077 A, Boost ZIP PI 8.27 / 8.01 A
  (30 ms). Complementary FL (Bidirectional source LV, ref 8): 6.86 / 4.46 A, both off the reference (FL damping, #47): the FL
  sign fix is not confirmed by this. The firmware refuses the Bidirectional with the load on LV (documented).
- ModelFreeF="Model" (needs adc_mode "DMA"): equal to FL to every printed digit in the Buck (3.297 A) and the Bidirectional
  source LV (6.682 A): the buck and complementary F branches are right. Model-free with RefPrefilter (Buck 3.08 A) and on the
  Bidirectional source HV (3.33 A) run.
- KF load options on the Buck (PI, ModelKalman): RandomWalk 2.65 A, Balance 2.72 A at 30 ms (ref 3, 20 ms after the step);
  no full profile.
- DMA: Boost DC FL + BlockAlgebraic 7.85 A (ref 8), Buck PI 2.56 A (30 ms), Bidirectional source HV FL + BlockAlgebraic 2.88 A,
  Boost PI with p.f_ctrl = 2000 set after converter_params 8.11 A (whether the 2 kHz reached every derived field not checked).
- New controller defaults: Buck PI with Observer on 2.65 A (30 ms); Bidirectional source HV PI with Observer 3.007 A (80 ms).
  FL there: 4.84 A without and 5.21 A with the observer (ref 3; #47).
- FeedbackLinearizationDiscrete: Buck 3.81 A (ref 3, 7.7 A max), Bidirectional source HV 3.458 A with a constant 0.46 A offset
  (RMS = max over the window; #66).
- CasADi with the generator (PI 12 A: 12.22 A) and the variac (open loop) runs: ac_source_values there is fine.
- #5: the ripple error right after the step is not the zero current: GSSAM_DCM (zero current and dead time modelled)
  3.25 / 3.24 % (buck / Bidirectional HV) vs GSSAM_expint 2.73 / 2.99 %; at 0.5 Ω (no zero crossing) 3.06-3.56 % in both.
- #6: the Bidirectional HV 0.5 Ω residual is the start of the run (#11): PWL (exact) has the same 2.16 A max in the first ms;
  from 10 ms GSSAM_expint 1.9 mA, PWL 1.0 mA from Simscape.
- #30: the exact model's pre-step error is the start transient too: Boost 5 Ω down 114 mA (1-5 ms), 38, 2.9, 2.2 mA
  (15-20 ms); Bidirectional LV 135, 43, 1.2, 0.11 mA. The study's pre window (5-20 ms) included the tail.

### plant_models reorganization (2026-12-14, user)

`Matlab/gssam`, `dcm`, `triangle` and the new `benchmark` moved under `Matlab/plant_models/` (project paths
re-added, `runChecks` 11/11). Merges, each checked to give the same numbers:
- `plant_models/common/model_cases` (was `dcm/dcm_cases`) also holds the GSSAM study's three cases; its p equals the
  study's `converter_params(..., Inductor="inductor_80uH")` + `duty_profiles(p, "step")` (isequaln, all three).
  `run_gssam_study` (`case_name`), `run_triangle_study`, `triangle_figures` take their cases from it.
- `dcm_period_means` folded into `common/signal/period_average` (`[x_avg, t_c] = period_average(t, x, T)`: one mean
  per whole period): Simscape and PWL runs equal to 4e-12.
- `switching_reference` removed (`simulate_converter(p, Plant="Simscape", Refresh=...)`); `saved_runs` moved to
  `Matlab/common/` (run_cache uses it). The GSSAM runs' key keeps the field `switching_reference` (= `sw.cache_name`).
- `tri_leg` reads `dcm_leg`'s two CCM conduction states instead of `gssam_matrices` order 0: the coefficients equal
  in Boost, Buck, Bidirectional both sides; Triangle runs (30 ms, step, dead time) equal to 9e-14 A.
- `compare_gssam` -> `plant_models/common/compare_models` for any plant's result: the GSSAM path unchanged (a saved
  buck study's metrics recomputed: difference 0); sampled plants get the centred period mean at each of their
  samples (a first version made one mean per period and interpolated: 0.115 A step-window error for Simscape
  against itself; fixed); averaged plants (CasADi, 1 ms samples) are compared only at their samples, no ripple.
- `dcm/benchmark_dcm_plants` and the GSSAM benchmark replaced by `plant_models/benchmark/benchmark_plants`: every
  plant of `simulink/plant_names` (the one list; `simulate_converter` validates `Plant=` against it) on every case of
  `model_cases`, open loop (user: the controller does not change the plant's cost), timing runs 3 (1 for GSSAM ode45).

### Plant benchmark (2026-12-14, plant_models/benchmark/results/20261214_092716)

Every plant on the 8 cases of `model_cases`, open loop, 0.1 s, battery (cores 0.8-1.7 GHz). Execution median [s]:
CasADi 0.17, Triangle 0.39, GSSAM_expint 0.48, PWL 0.63, GSSAM_DCM 1.9 (0.67-5.7: ~5 s in DCM), GSSAM ode45 9.4, SPS 10.5
(saved runs), Simscape 49 (11-93). DC error of IL_U, RMS over the run, median / worst: SPS 12 / 39 mA, PWL 8 / 44 mA,
Triangle 13 / 176 mA (#68), GSSAM_DCM 40 / 404 mA, GSSAM / GSSAM_expint / CasADi 0.57 / 4.7 A (no DCM, no dead time).
After the step, worst: PWL 2.2 mA, Triangle 28 mA, GSSAM_DCM 1.06 A. Final-window IL ripple error (median): GSSAM 12
0.26 %, PWL 0.37 %, GSSAM_DCM 0.40 %, Triangle 0.48 %. The first four cases' accuracy was recomputed after the
compare_models fix (the run started with the interpolating version); timings untouched.

### plant_models flattened, one study, standard plots (2026-12-14, user, Phase 15)

- One folder `Matlab/plant_models/` (no gssam / dcm / triangle / benchmark / common): the runtime functions, `symbolic/`,
  `docs/` (plants page `index.html` + `gssam`, `sossam`, `dcm`, `triangle`), `results/` (old results in `results/old_*`).
  Single-caller helpers became local functions (`tri_shapes`, `tri_dcm_shape` in `tri_ripple`; `tri_leg` in `tri_params`;
  `gssam_dcm_state` in `gssam_dcm_step`). Check: PWL, Triangle, GSSAM_expint 12, GSSAM_DCM 12 "edge" on buck_R5_step and
  bidir_hv_R5_step before and after the move: max |difference| 0, same time vectors (8 runs).
- Two studies: `run_plant_study` (every plant or chosen runs on every case; replaces run_dcm_study, run_dcm_sources,
  run_triangle_study / _dcm / _dead_time, triangle_figures, benchmark_plants) and `run_order_study` (replaces
  run_gssam_study, gssam_ops, gssam_order_gain, plot_gssam_comparison, replot_gssam_study). `simulate_triangle` (the
  Triangle prototype, Jump=false option) removed: the plant replaces it; the no-jump-map comparison is not rerun.
- `compare_models` the one metric: + `dc_err_Vsrc` (source-side bus), and for sampled plants (PWL, Triangle, SPS) Simscape's
  period mean from the same instants (the DCM study's rule: the trapezoid error at T/30 no longer counts as the model's).
  The DCM study's own metrics (phases pooled, its three fixed windows) are gone: the DCM page's tables use compare_models'.
- `model_cases`: + group "source" (the six cases of run_dcm_sources) and `bidir_lv_R1_step` (the order study's
  Bidirectional, source LV).
- Standard plot functions `common/plot/new_figure`, `plot_signals`, `save_figure`; one fixed colour per plant (plant_names).
- Order study rerun, orders 0, 1, 3, …, 45 (results/order_*_20261214_12*): the GSSAM page's table and suggested orders
  (boost 36, buck 24, Bidir. HV 24, Bidir. LV 36) unchanged to the printed digits. Changed against the page: order 45's
  expm count 7.5 Gflop (page 11.2: n_updates from the profile's rows); Bidir. LV DC error 16 mA / 2.9 mV (page 0.051 A /
  10 mV, 2026-12-02).
- Triangle with an ideal DC source: source-side bus period mean 4.5 mV from Simscape's in every step case (6.1 mV in the
  staircase cases; PWL 1e-12 V), the same in every case: the Triangle's V_src output; not checked.
- Reruns for the pages (2026-12-14, on the charger): `run_plant_study` every plant × the 9 step cases
  (results/plants_20261214_122454, 14 min), `Name="dcm"` with GSSAM_DCM's predictors (results/dcm_20261214_123939, 14 min),
  `Name="sources"` on the 6 staircase cases (results/sources_20261214_125329, 25 min, single runs); order study
  0, 1, 3, …, 45 on the four 1 Ω cases (results/order_*_20261214_12*, 22 min).
- `compare_models`' "step" window is the 5 periods (0.25 ms) right after the duty update at 21 ms (`gssam_windows`), not
  21–40 ms as the removed DCM study used: GSSAM_DCM "edge", buck 3 Ω, 200 mA there against 61 mA over 21–40 ms (the DC
  state; checked by hand on the same run: 60.6 mA, 33.6 mA from its waveform's period mean). The DCM page's numbers changed
  for that reason, not the model's; the pages now say which window.
- PWL after the step ≤ 0.7 mA in every case (morning run 2.2 mA: Simscape's mean then not taken at PWL's instants). Over the
  whole run PWL reaches 31–44 mA (boost 5 Ω, Bidir. HV 1 Ω, Bidir. LV 5 Ω) outside the windows (first periods, step
  transient); not investigated.
- GSSAM_DCM "ccm" predictor, Bidir. HV 5 Ω: 2.96 A DC error over the run against GSSAM_expint's 0.51 A (same harmonic
  model without intervals); not investigated.
- Triangle with the resistor load: boost V ripple error at the end 3.8 % (PWL 3.8 %, GSSAM 12 2.1 %); with the measured
  load current (earlier run) it was 0.10 %. Cause not checked.
  Resolved by #4 (2026-12-14 evening): it was the comparison's interpolation; read at each plant's instants the boost's is
  Triangle 0.021 %, PWL 0.0006 %, GSSAM_expint 12 2.1 % (plants_20261214_184903).

## Untested changes

The list to run, in order: `PENDING_TESTS.md`. Here the details.

- 2026-12-17 #97 Bluetooth link (`Firmware/main/bluetooth.c`, `console.c`, `uart_task.c`, sdkconfig): xtensa-gcc `-fsyntax-only -Wall
  -Wextra` clean on every source, COMMS on / off x Boost / Buck / complementary, with the sdkconfig resolved by IDF's confgen. Not
  run: `idf.py build` (app size with Bluedroid: expected under the 1 MB single-app partition, check it), the UART link unchanged
  (commands, INFO, 1 kHz frames: the parser moved verbatim, the frame path now goes through `console_frame`), pairing with the PIN
  (SSP is off: legacy PIN; check the PC asks for it), INFO / commands / recording over Bluetooth from `bench.html` and from the
  script on `/dev/rfcomm0`, frames/s and gaps over SPP at 51 B and with more groups, the SPI master's 1 ms period with BT on
  (`bad SPI frames` log, `t_period_us`), a client dropping mid-run (reconnect, converter keeps its command), the control ESP32
  boots with `bt_release_memory` (BT on in the shared sdkconfig). IDF's choices with BT on: interrupt watchdog check level 5.

- 2026-12-18 #100 `Firmware/web/serve.py`: started by `run_bench_emulator`, emulator runs and PNGs saved in
  `results/emulator/` (user, 2026-12-18). Not run: a board on Web Serial from `http://127.0.0.1:8000` (a secure context: should
  work as from file://), a long run's write rate (one POST per 0.5 s flush).
- 2026-12-18 #100 Bench data folder: checked on the page's self-test (fake folder) and the script's profile lookup only. Not run:
  the real folder picker and IndexedDB handle in Chrome (pick `Firmware/bench_data`, reload: profiles listed; after a browser
  restart the permission prompt at Connect / Simulation; with no folder, Connect / Simulation open the picker and refuse a
  folder not named `bench_data`; Connect's port chooser right after the folder picker, or a second click), a PNG saved next
  to the run, a run written to `results/bench/` from the board and to
  `results/emulator/` from the page and from the script on the emulator (`PORT = 'socket://...'`), the script's `F` list.
- 2026-12-18 #104 Observers: syntax check clean (3 PWM modes x sensor on / off), not run on an ESP32. To check on the board: `O` commands,
  `t_exec_us` with `O mkf` (12 sparse 7x7 products + covariance; must stay well under 1 ms), `state` as u16 in page and script. Also not run:
  mkf with the generator / variac, with `IL_OUT_WITH_SENSOR` (I_HIGH measured), plant ID in closed loop with mkf.
- 2026-12-18 #105 Gains computed in the firmware: syntax check clean, not run on an ESP32. To check: `t_exec_us` of the period of an `M pi`
  (about 35 4x4 matrix products: must stay under 1 ms; with the source off only the voltage test runs), `Kp_i` / `Ki_i` of group 15 against
  `current_control_gains`. Also not run: the source switched on after `M pi`, a generator / variac (the ripple of the voltage read).
- 2026-12-17 #99 Emulated bench: run in every mode 2026-12-18 (*Emulated bench: every mode and its speed*). Not run: an AC source on HV,
  `V` (no effect in the current modes).
  The decoder fix (lines start at their layout tag) also changes the bench path: check with #85 that INFO is read on the first try.
- 2026-12-17 #96 `Firmware/web/bench.html` checked only against the simulated ESP32 (`mock_serial.js`) and the decoder against
  `telemetry_frame.py`. Not run: a real port. Check with #85: connect (does closing and reopening the port to change the baud
  reset the ESP32 through DTR / RTS? the page then retries the whole sequence once), INFO and the groups, `M` / `D` / `I`
  answered, a 1 kHz recording without gaps (frames/s 1000), the CSV against one from `serial_telemetry.py` (same header,
  `t_ctrl_s`), unplug / replug, a profile with the tab in the background.

- 2026-12-16 `Plant / Sampled` split: `SideSolver="Fixed"`, `SourceOperatingPoint=true` and `p.src_op` run on PWL only (identical
  to the old model); on Triangle their new block paths (`Plant/Triangle/Source bus/Source/Circuits/...`) are not run. Check: a 5 ms
  Boost generator run of each on Triangle, before (git `HEAD` model and `simulate_converter`) and after, compare `res.IL`, `res.V_LV`.
- 2026-12-16 #94 `generation_system/models/simulacao_gerador.slx` laid out again: wiring and parameters compared equal, not simulated.
  Check: run it with its script before and after (git) and compare `Iout`, `Vout`.
- 2026-12-16 #26 `ModelFreeDiscrete` run on the Boost only. Not run: Buck and Bidirectional (load on LV: `mf_discrete_duty`'s
  other branch; complementary signs). Check: `current_control_test` with convs = those, "MF discrete (DMA)" vs "MF, F constant (DMA)".
- plant_models reorganization (2026-12-14): superseded the same day by Phase 15 (the scripts replaced by
  `run_plant_study` / `run_order_study`, both run: *plant_models flattened*).
- 2026-12-14 #62 Triangle dead time: tested 2026-12-14 (#62 section, untested-changes run). Still not run: the
  algebraic-loop audit (no .slx change; tri_p gained the field t_dead).

- 2026-12-14 #59 PWL diode release: the onset delay (≤ T_sensor) against Simscape at a slow crossing not run (High gating
  and edges near zero: *Untested-changes run*).

- 2026-12-11 DCM speed-up: run 2026-12-14 (*Untested-changes run*). Still not run: `p.dcm_quantum` other than 0 and
  2^-30 T; the orders 0 / 6 and "ccm" timed in the benchmark.

- 2026-12-10 PWL / GSSAM_DCM plants: PI closed loop and the firmware code on PWL run 2026-12-14 (*Untested-changes run*).
  Still not run: FL and the observers on the DCM plants against Simscape.

- `ControllerCode="Firmware"` with `SimulationInputOnly` (the caller must `clear firmware_control_task` before
  each sim); AC sources (generator, variac) and the ZIP load; DMA sampling (refused by the firmware wrapper).

- Firmware: `control_step` split (2026-12-10) is xtensa-gcc clean in 14 variants and runs as the MEX (Boost);
  not run on the ESP32: check on the bench that control_task's timing (t_exec_us) did not grow (the state is a
  static struct, the telemetry copies are the same). Buck / complementary MEX built, not simulated; the FL sign
  fix in complementary is untested (compare with `ControllerCode="Firmware"` on a Bidirectional run).
- 2026-12-10 #42 plant / load identification (observer.c, PLANT_ID_ON / LOAD_ID_ON): syntax-checked in the three
  PWM modes only, never run (both OFF in config.h). Check: Boost open loop with PLANT_ID_ON, G10 (RL, VD) settling
  near the simulation's values; Buck sign of the residual (IL HV -> LV positive, as model.c).
- 2026-12-10 VOLTAGE_CTRL_PI_EQ (control.c): syntax-checked (3 modes x load ID off / on), never run.
- 2026-12-10 #40 / #41 / KF covariance (model.c, control.c): syntax-checked in the three PWM modes only. Untested on
  the ESP32: Buck `x_dot_model` voltage term (from the balance it equals x_dot_hat[V_LV] by construction), the
  corrected capacitor derivative (G9, x_dot_model_Vc, should now track x_dot_V_HV), the `I` command in closed loop.
  Check: closed loop with `F il_ref_steps.csv`, G3 follows the profile.
- 2026-12-10 Bench telemetry (Phase 13: firmware communication.c, uart_task.c, control.c, adc.c, pwm.c, types.h,
  config.h, main.c; python telemetry_frame.py, serial_telemetry.py): no ESP32 build (`idf.py` not here) nor bench run.
  Untested: the SPI slave with transfers shorter than the queued length, `uart_get_tx_buffer_free_size` pacing, the
  B baud switch on a real bridge (the pty ignores the baud; the fallback path from 115200), the loop time values,
  `esp_vfs_dev_uart_use_driver` with ESP_LOG. Check: build and flash both, run the script, `G` with a few groups, look
  at gaps / duplicates / overruns at the end, compare `d_bot_*` (ticks / 50) with `d_bot_ctrl_*`.
- 2026-12-10 `Firmware/python/serial_telemetry.py` profiles (`F <file.csv>`, `Tests/<name>_commands.csv`): tested
  with a fake serial port (send times within ~1 ms, spacing check, the three file formats). Untested: on the ESP32
  (commands applied, the SPI delay up to 100 ms) and the full interactive script. Check: `F duty_step.csv` on the bench
  with a low duty, then compare `_commands.csv` with the telemetry's d_bot / d_top.
- 2026-12-09 `ModelFreeF="Model"`: Buck and complementary branches checked 2026-12-14 (equal to FL; *Untested-changes run*).

- **current_control_test `merge_from`** (2026-12-09): tested only with a rerun of runs that exist in the old folder
  (PI, same cases). Untested: a new label (appended after the old runs), a folder whose settings differ (design,
  observers, noise: merged as is, nothing checks them), or cases that differ (asserts). Check: run with `only_runs` set
  to a new variant and compare labels / rows of the merged metrics.csv.

- 2026-12-09 `p.src_op` (AC source started from the pre-run's Simscape operating point) on the Simscape plant (path
  Plant/Simscape/<side> side, the bus capacitor left at V_src0) and ignored on SPS / CasADi: only GSSAM_expint runs
  made. Check: a short Simscape-plant generator run with p from loaded_start, phase current flat from t = 0.
- Variac R / L placeholders (2026-12-09): not run on the Simscape / SPS switching plants (impedance option 4 with the
  variac's values, same block path as the generator) nor on the CasADi plant (variac kept on the peak model with 2 R
  added). Check: one short Boost + variac run per plant (simulate_converter(p, Plant=...), p.t_end = 5e-3).
- KF load current options (2026-12-08): controller_settings ModelKalmanLoad "RandomWalk" / "Balance" (control_task
  mkf_update, load_balance; z_old persistent). Tested: Boost, load on HV, generator / variac, open loop offline
  (compare_filters), Simulink Controller compile (generator, PI, 10 ms). Not tested: load on LV (Buck, Bidirectional
  source HV: the balance and the state on V_LV), closed loop over a full profile, the discrete inversion (it keeps
  using the load ID's theta_load). Check: current_control_test with ModelKalmanLoad on a Buck case.

- DMA sampling and block algebraic estimator (user, 2026-12-08; simulation only, Firmware: burst):
  converter_params p.adc_mode "Burst" | "DMA", p.f_dma 40 kHz; sensor_noise variant "ADC sampling" (DMA scan: channels
  [IL_1..IL_n, LV, HV] in turn every T_dma/(n+2), noise per reading, blocks of f_dma/f_ctrl readings to the Controller);
  controller_settings ObserverMethod "BlockAlgebraic" (alg_est_coeffs on each block, value and derivative at the control
  instant, per-channel scan offset), ctrl.adc_block / blk_c_val / blk_c_der; control_task takes blocks (mean otherwise);
  simulate_converter adc_mode variable, res.adc.block; alg_est_coeffs accepts half-integer m (even windows). Checked: 5 ms
  closed loop DC (FL, model Kalman and BlockAlgebraic, GSSAM_expint), 20 ms open loop (block algebraic unbiased, IL1 std
  0.063 A, mean 0.030 A), CasADi burst unchanged, no algebraic loops (GSSAM_expint, Simscape, DMA); closed loop with the
  generator and the variac, 1 kHz, every law (2026-12-08, section "Burst vs DMA in closed loop"). Not checked: DC, SPS,
  Buck / Bidirectional, other rates than 1 kHz; the model Kalman with the block mean (0.5 ms lag not modelled). Layout of the new variant and of GSSAM meas not done (crossings; validate first).
- GSSAM sensors on y instead of y_dc (user, 2026-12-08): GSSAM meas has one row (meas_sensor = meas), GSSAM outputs lost
  its y_dc outport (still logged); the exact step's solver at p.T_sensor = T/30 (state update still at h = T/3:
  open-loop PWM-period averages identical to the T/3 base step, 0 A); p.sensor_spp_gssam removed. Runs are slower (y
  and the sensors at every base step) and log 10x more y points. Not rerun: the GSSAM study, the filter study.
- Model-free law always on the raw samples (user, 2026-12-08): controller_settings ignores Observer with
  Mode="ModelFree"; current_control_test skips its observer runs. Rerun with the generator and the variac (2026-12-08).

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
  "Auto" (rectifier with a variac on LV). Checked: offline open loop (filter study), the 5 ms block run above, and closed
  loop with the generator and the variac on LV, Boost, 1 kHz, all four laws (2026-12-08, see "Closed loop with the default
  observer"). Not checked: closed loop with the DC source, the Kalman load identification
  without the model Kalman (LoadID=true with another observer, or Mode="FeedbackLinearizationDiscrete", which switches the
  load ID on), Buck / Bidirectional, the generator with the rectifier ("Auto" leaves it on the random walk). The audit's
  Observer=true configuration (run_model_audit) now builds the model Kalman. Check: current_control_test with
  observers = the model Kalman row, DC source.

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

- 2026-12-15, Triangle mode 3 (#68: reverse-current rows in complementary gating): tested on the nine step cases (only
  bidir_lv_R5_down changes). Not run: the source group (AC sources, ZIP: blocked by #77), closed loop, ESR > 0 (esr_products
  still uses the forward rows), a phase whose mean current changes sign every period (mode 1 <-> 3 at each latch, with a jump).

- 2026-12-05, AC sources (Generator, Variac) on HV (`converter_params(..., HV="Generator")`): only a
  5 ms GSSAM_expint run and the loop checks (Simscape, SPS, GSSAM_expint). Not run: Simscape, SPS,
  CasADi plants; Variac on HV; closed loop. `p.rpm` / `p.variac_ratio` now from the source side's
  voltage (V_HV with the source on HV).
  First Simscape run (2026-12-11, `dcm/run_pwl_sources`, Buck, generator on HV at 43.9 V, 5 Ohm on LV,
  d0 = 0.3, open loop): stops at t = 4.92 us with 1000 consecutive zero crossings of
  Plant/Simscape/Half bridge 3ph/High U (IGBT), also with V_src_start 10 and 20 mV higher. Cause not
  checked; the case is left out of the PWL comparison.
- 2026-12-11, PWL plant with a source circuit (Plant / PWL / Source bus / Circuits): tested on Boost
  (generator, variac) and Bidirectional (generator) with the source on LV, open loop, SideSolver
  "Variable". Not run: AC source on HV (no Simscape reference, above), SideSolver "Fixed", closed loop,
  `p.src_op` / `SourceOperatingPoint` with PWL (paths added in `source_op_roots`), SideCircuits=true
  with the DC source.
  Result (#49, open): against Simscape the PWL is exact with the DC source (< 0.25 mA), 3-5 mA with the generator,
  105-426 mA with the variac (growing with the duty, 1 % of the 44.6 A peak at d = 0.7). Suspect: V_src held over
  T/3 (the variac's bus moves the most within a step). Confirmed 2026-12-15: on the saved run the error of PWL, Triangle and
  GSSAM_DCM fits a 19 us lag of Simscape's period mean (T/3 + T_sensor; 0.23 -> 0.14 A RMS after removing it). Fix: the
  sampled plants average over T_sensor (simulate_converter, gssam_p.h); 40 ms at d = 0.7 (rectifier Vf 0.85 V in every run,
  #77): PWL 0.396 -> 0.051 A RMS, lag 18.8 -> 1.6 us; Triangle 0.398 -> 0.078 A; V_LV 82 -> 12 mV; generator 27 -> 24 mA.

- 2026-12-13, GSSAM_DCM with the side circuits / LoadCurrent and PWL with a current load (ZIP, LoadCurrent):
  tested open loop on the dcm_sources cases (Boost DC / generator / variac / ZIP, Buck DC, Bidirectional LV
  generator); LoadCurrent only in a 10 ms PWL check (2 A constant: I_load follows), the GSSAM benchmark with
  LoadCurrent not run yet (#52). Not run: AC source or ZIP on LV (buck), closed
  loop, SideSolver "Fixed", GSSAM_DCM order 0 / "average" with circuits. GSSAM_DCM with LoadCurrent starts
  at the resistor's steady state (not at the measured current's).
- 2026-12-13, run cache (simulink/run_cache.m): the key does not see the top model, simulate_converter or,
  in open loop, the controller code (Refresh=true after changing them). Closed-loop runs and SPS runs not
  saved or reloaded yet (only open-loop Simscape tested).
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


## #77 Rectifier chatter: solver settings (2026-12-15)

Simscape boost_variac / boost_gen (open loop, 10 ms, scratch zc77b..e), rectifier at the datasheet Vf 0.79 V (stops at
0.6 / 1.5 ns with the plain settings) and at 0.85 V (runs; the comparison). Total IL = sum of the phases, 7-10 ms.
- Rectifier block options: charge dynamics (C 50 nF) gets past t = 0 but reaches only ~33 us in 120 s; G_off 1e-5 S still
  stops (19 / 77 ns) and moves the variac +32 mA at 0.85 V; G_off 1e-3 S runs the generator but not the variac (stops at
  1.9 us), variac +70 mA (the diodes block most of each cycle with peak charging, so the leak matters there).
- MaxConsecutiveZCs 1e5 (warning): stuck at t ~ 0 for the whole 120 s; no change at 0.85 V.
- ZeroCrossControl DisableAll: runs, but wrong (variac 3.20 A for 12.33 A, generator 2.35 A for 10.45 A: the switching
  events are missed).
- **ZeroCrossAlgorithm Adaptive** (default ZCThreshold): both cases run at 0.79 V (34 s per 10 ms; 20 ms in 53 s, so the cost
  is not only the start); at 0.85 V identical to the plain settings (variac 12.3263 A / 41.4478 V, generator 10.4481 A /
  40.0281 V) in 27-31 s (plain 27 s). ZCThreshold 1e-3 / 1e-2: no faster, -3 / -24 mA.
- The first adaptive run (553 s per 40 ms) was on the charger (CPU locked at 400 MHz).
- A false lead: a 10 ms and a 20 ms run gave different plain means over the same 7-10 ms window (82 mA). The dense log
  (sw_log_spp) covers that window only when it is a comparison window of the run; the time-weighted mean is 13.8200 A in
  every case. Window means of a Simscape log must be time-weighted.

### #77 follow-up: SPS and the averaged plants (2026-12-15 evening)
- SPS with AC sources at Vf 0.79 V runs without any solver change (its own diode models): 10 ms in 8-19 s (Simscape 39-61 s;
  scratch sps_ac / sps_ac2). Against Simscape only the start differs (SPS starts at T_ctrl): boost_variac total IL 11.29 /
  11.22 A at 2-5 ms, 12.64 / 13.38 at 5-10 ms, 14.75 / 15.06 at 10-15 ms, 16.21 / 16.30 at 15-20 ms; V_LV 7 mV apart at the
  end; no lag of the 360 Hz ripple. boost_gen 10.43 / 10.56 A, bidir_lv_gen 10.03 / 10.18 A at 7-10 ms.
- The averaged plants' source circuits (Simscape side circuits inside PWL / Triangle / GSSAM*) chatter the same way: PWL
  boost_gen stopped at 7.48 ms on the Generator's Diode rectifier. Adaptive location is now set for every plant but SPS
  when a source is AC (also in the SimulationInputOnly input). At 0.85 V (both run): PWL and GSSAM_expint variac / generator
  total IL over 7-10 ms equal to 0 / 0.5 uA (scratch zc_avg).

## control_task vs firmware (2026-12-05)

`control_task.m` now mirrors `Firmware/main` function by function; where they compute different things
(kept as they were, user's choice; marked "Firmware:" in the code):
- `duty_pi`: gains constants in C (`Kp_I`, `Ti_I`), `ctrl.Kp_i` / `Ki_i` here; complementary mode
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


## Closed loop with the default observer, generator and variac (2026-12-08)

Boost, 12 V, 2.5 Ohm, 8.2 -> 16 A per phase at 20 ms, GSSAM_expint, f_ctrl 1 kHz, every law of test "Laws" on the ADC
samples and with the default observer (model Kalman + Kalman load ID; variac: rectifier source model). Runs:
converter_control/results/boost_LV-generator_HV-resistor_20261208_005048, boost_LV-variac_HV-resistor_20261208_010723
(scratch copies of current_control_test with sides.LV, observers([1 3], :), docs = true). Control page: Tests, generator
and variac panes (figures docs/img/{generator,variac}_*).
- Generator (PWM-period average): feedback linearization overshoot 65 -> 27 % (discrete 46 -> 22 %), final error -0.79 /
  +1.34 -> -0.02 A, controller current variance 8.4 / 7.2 -> 0.20 / 0.22 A^2, duty variance / 750-1300. PI unchanged
  (rise 10-12 ms, 6 %). Model-free unchanged and slow (rise ~62 ms, 92 % overshoot, not settled at 300 ms).
- Variac (360 Hz average): the model Kalman takes the 360 Hz oscillation out of what the laws use (6.7-16 -> 0.006 A^2;
  model-free 7.9 -> 0.8). Feedback linearization 49 -> 14 % overshoot, settled 55 ms (ADC: never), final -0.63 -> +0.04 A;
  discrete inversion best: rise 12.4 ms, 6 %, settled 32 ms. PI step the same (rise ~25 ms, 1-2 %). The 360 Hz
  oscillation stays in the plant current (the loop does not act on it).
- Model-free at 1 kHz: its 50-period window is 50 ms (twice the 2 kHz DC study's 25 ms): rise 56-71 ms, 67-114 %
  overshoot with either observer. Shorter window (6-10 periods, the DC study) not rerun at 1 kHz.
- Start not at rest with AC sources: simulate_converter's initial state is the GSSAM steady state of p.d0 with the ideal
  source voltage (source_voltage(p)), without the generator / rectifier impedance, so the current drifts before the step
  (start deviation: generator 2.9-9.3 A, variac 0.5-7.8 A; already seen 2026-12-05, 3.7 A). Fixed 2026-12-09 (below).

## Burst vs DMA in closed loop, generator and variac (2026-12-08)

Same test as above (Boost, 2.5 Ohm, 8.2 -> 16 A, GSSAM_expint, 1 kHz), after the 2026-12-08 changes (sensors on y,
model-free on the raw samples). Burst: ADC samples and model Kalman (observers([1 3], :)); DMA (p.adc_mode = "DMA",
40 kHz per channel, 40 readings per block): block mean, model Kalman on the block mean, block algebraic
(observers([1 3 5], :)). Runs: results/boost_LV-generator_HV-resistor_20261208_085354 (burst), _104831 (DMA);
boost_LV-variac_HV-resistor_20261208_111445 (burst), _113240 (DMA). current_control_test names the DMA figures
{src}_dma_* (docs/img). Control page: generator and variac panes rebuilt (both samplings, one table per source).
- Burst reproduces the morning runs (sensors on y_dc) to within a few tenths of a percent: the sensors' 1 kHz RC already
  averages the switching ripple, so feeding them y changes nothing at this rate.
- DMA block mean, no observer: what the laws use drops with the generator (FL 8.4 -> 0.2 A^2, the rectifier ripple averaged)
  and halves with the variac (16 -> 5.9 A^2: 1 ms is a third of the 360 Hz period). Step: generator FL no better (72 %,
  discrete 48 %; the mean is 0.5 ms late), variac better (FL 49 -> 34 %, discrete 53 -> 20 %, PI settled in 52 ms).
- DMA + model Kalman (block mean as the measurement): smoothest current used (0.01-0.03 A^2). Generator: FL 36 % (27 %
  with the burst: the unmodelled lag), discrete 21 % (as the burst). Variac: best step of every run (discrete FL rise
  11.7 ms, 3.6 %; FL 15 %) but every law ends 0.25-0.31 A low (~2 %, never in the 2 % band) while the estimate sits on
  the reference: estimate bias of ~0.3 A. Burst +0.02-0.04 A, generator DMA -0.01 A, so it comes from the rectifier
  source model with the block mean as its measurement. Cause not checked (candidates: the mean of a 1 ms window of the
  360 Hz ripple is not the rectifier model's mean; the unmodelled 0.5 ms lag).
- Block algebraic: unbiased and lagless, but it follows the source ripple at the control instant (generator rectifier
  ripple, variac 360 Hz): current used 2.0-2.9 A^2 (generator), 10.9-13.6 A^2 (variac, as the burst samples). Step
  no better than the block mean (generator FL 68 %, discrete 52 %; variac FL 53 %, discrete 38 % and -1.05 A final).
  With AC sources the ripple, not the ADC noise, dominates, so a lagless estimate of the instantaneous current does
  not help: the laws need the ripple averaged out.
- Model-free: same with burst and DMA (generator rise ~62 ms, 93 %; variac ~70 ms, 68 %).

## Observer study remake: cases (2026-12-08, user; plan in task_plan.md Phase 11)

| Axis | Cases | Why |
|------|-------|-----|
| Source (LV, Boost, R_load 5 Ohm, 43.9 V no-load) | Generator (3464 rpm), Variac | DC dropped: what works with the generator works with DC. Variac = bench only, its observer may differ |
| ADC sampling | Burst (firmware), DMA 40 kHz per channel, block mean | block algebraic left out |
| Control rate | 1 kHz (firmware), 2 kHz | 4 / 5 kHz gained nothing over 2 kHz in the old study |
| Algorithm | ADC (raw; derivative by backward difference), KF (model-based, no load ID), KF + load ID (Kalman), KF + source model (rectifier) + load ID | per-signal (model-free) Kalman dropped; "model Kalman" is now "KF" |
| Signals | IL1, V_LV, V_HV and their derivatives | derivatives were never compared; the load ID and the FBLIN laws use them |

Facts behind it (checked 2026-12-08):
- Generator at 3464 rpm, 5 pole pairs: f = 289 Hz, rectifier ripple 6f = 1.73 kHz. The first-order 1 kHz sensor RC
  only halves it (|H| = 0.5), it does not remove it. Variac ripple 360 Hz: passes the RC.
- The model KF always runs the load ID (control_task:155, "always on with the model-based filter"): "KF without load
  ID" needs a code change (task_plan 11.1).
- The KF's derivative output is a backward difference of its estimates (control_task:688; the model's own derivative
  would make the load ID regress on its own prediction). The derivative comparison judges that choice.
- Derivative of the PWM-period average: d/dt (1/T) int_{t-T/2}^{t+T/2} x = (x(t + T/2) - x(t - T/2))/T, exact from the
  instantaneous waveform (no numerical differentiation of the averaged states).
- KF load current (2026-12-08): option 2 = one more state, a random walk; option 1 = the capacitor balance
  sum(a IL) - C dV_HV/dt as a known input. Option 1 on the KF's own estimates DIVERGED (synthetic constant samples:
  IL 193 A, V_HV -378 V after 0.2 s): the KF's derivative (difference of its estimates) feeds its next prediction, a
  positive feedback with no uncertainty on it. Option 1 is therefore on the measurements of the last period (V' = the
  difference of the last two samples): stable.
- Option 2 process noise (ModelKalmanLoadQ, generator, offline on filters_20261208_174842/data.mat, user 2026-12-08):
  ramp RMS of I_load [A] for q = 1 / 3 / 5 / 10 / 30 A/sqrt(s): 1 kHz burst 0.90 / 0.83 / 0.93 / 1.26 / 1.93; 1 kHz DMA
  0.55 / 0.39 / 0.40 / 0.49 / 0.73; 2 kHz burst 0.74 / 0.54 / 0.53 / 0.69 / 1.26; 2 kHz DMA 0.63 / 0.41 / 0.38 / 0.44 / 0.76.
  Noise grows ~ sqrt(q) (1 kHz burst 0.03 / 0.07 / 0.10 / 0.17 / 0.32 A). q = 3 (default) is the minimum: a larger q cuts
  the 63 % delay (4.5 -> 2.0 ms at q = 10) but not the ramp error. The ramp error is not lag: averaged over the ramps it
  jumps at the ramp start (~ -0.7 A within 3 ms), stays during the ramp and flips sign at its end, and a larger q follows
  it more (q = 30: -3 A / +2.6 A): an error proportional to the duty's rate, a model mismatch the load-current state
  absorbs. Cause not found: not the duty alignment (checked: the Controller reads the profile at tk; one period later
  made it worse), not the dead time (the GSSAM boost has none, only the gate delay). Sweep scripts in the scratchpad.
- Derivative reference (2026-12-08): (x(t+T/2)-x(t-T/2))/T of the waveform (exact derivative of the period average) cancels
  catastrophically on the ripple (-1500 A/s on a +700 A/s ramp); period_derivative (average first, centred difference over
  T_ctrl) matches the gradient of y_dc (802 / 565 / 721 / 743 vs 798 / 621 / 689 / 721 A/s). Derivative noise, generator
  1 kHz burst (filters_20261208_185028): dIL1/dt ADC 143 / KF 87 / KF + source model + load ID 51 A/s; dV_HV/dt 364 / 51 /
  9.5 V/s (KF + load ID 11). Variac: only the source model removes the 360 Hz ripple (IL1 step 0.60 vs 6.66 A for the ADC).
- DMA lag hypothesis (user, 2026-12-08; DROPPED the same day, user: at 40 kHz the DMA reads each channel twice per
  PWM period, always at the same phases, not representative enough to fit the block; only the DMA mean is kept;
  AdcBlockFit and compare_dma_fits removed; results/dma_fits_20261208_224950, generator, KF + load ID, IL1 step RMS [A]):
  1 kHz burst 0.112 / DMA mean 0.153 / SG linear 0.271 / SG quadratic 0.136 (algebraic within 0.01 of SG); 2 kHz 0.080 /
  0.125 / 0.090 / 0.111. The fits remove the mean's delay (+0.25 -> -0.5 ms at 1 kHz; the delay metric is quantized to
  T_ctrl/8) and the quadratic fit brings the raw ADC sample to the burst's step error at 1 kHz (0.164 vs 0.167; mean 0.221):
  the mean's extra error is mostly its lag. But extrapolating raises the noise (variance per reading: mean 0.025, linear
  0.096, quadratic 0.204, burst 0.25) and the linear fit over a 1 ms block errs at the ramp corners (error spikes in the
  figure; cause not checked further). No DMA reduction beats the burst on the KF's IL1 step; the 2 kHz linear fit comes close
  (0.090 vs 0.080) with V_HV 0.037 V and I_load 0.020 A.
  Whole-run RMS error (sqrt of ISE/T, start-up included; dma_fits_20261208_225555), KF + load ID, IL1 / V_HV: 1 kHz burst
  0.094 A / 0.197 V, DMA mean 0.154 / 0.090, SG quadratic 0.104 / 0.166; 2 kHz burst 0.079 / 0.071, mean 0.103 / 0.052, SG
  linear 0.082 / 0.050. Same ranking for the current as the step error.
  Noise level and seeds (dma_noise_20261208_231241, burst vs DMA mean; same numbers as dma_noise_20261208_230608; generator, KF + load ID, 1 kHz; 5 seeds; IL1 step RMS [A], mean):
  3 / 12 / 24 counts: burst 0.072 / 0.110 / 0.204, DMA mean 0.154 / 0.154 / 0.156, SG quadratic 0.099 / 0.133 / 0.221,
  SG linear 0.267 / 0.270 / 0.306. Seed std <= 0.006 A: the rankings are not seed luck. The DMA mean's current error does
  not depend on the noise (lag-dominated); the burst's grows with it: the burst wins the current up to 12 counts, the DMA
  mean at 24 (crossover between, ~18 counts by linear interpolation, not run). V_HV whole-run RMS: the DMA mean wins from
  12 counts (0.089 vs 0.205 V), SG linear at 3. So the DMA choice depends on the bench's real ADC noise.
- The offline DMA scan (compare_filters adc_sample) starts at the PWM period start; the model's (adc_block_coeffs,
  sensor_noise) puts the control instant on a tick of channel 1: align before the run (11.6).

- Observer choice (user, 2026-12-08): KF + source model + load ID for every AC source; the sampling (burst / DMA mean)
  waits on the bench's ADC noise (dma_noise_20261208_231241: burst better up to 12 counts, DMA mean at 24). Untested:
  the default change ("Auto" now gives the rectifier model with a generator) in closed loop (current_control_test
  generator runs; 11.15) and in the Simulink Controller block. Done 2026-12-09, see below.
- Closed loop with the chosen observer (11.15, 2026-12-09; current_control_test, GSSAM_expint through the model's
  Controller block, 1 kHz, same settings as the 2026-12-08 runs). Generator, rectifier source model against the
  random walk: feedback linearization overshoot burst 27 -> 23 %, DMA mean 36 -> 31 %; discrete inversion burst
  22 -> 19 %, DMA 21 -> 22 %; current variance the law uses (burst) 0.2 -> 0.05 A^2, (DMA) 0.029 -> 0.026 A^2;
  all model-Kalman runs now settle (279 ms: inside the run, the slow start drift still dominates); PI unchanged
  (6 / 5 %). Start deviation with DMA 3.9 -> 1.8 - 2.4 A. Variac: identical numbers (it already used the rectifier
  model), incl. the DMA + model Kalman final error 0.25 - 0.31 A low. Runs: results/boost_LV-generator_HV-resistor_
  20261208_233821 (burst), _20261209_000625 (DMA); boost_LV-variac_HV-resistor_20261209_003827 (burst), _005339 (DMA).

## Control page tests remake (2026-12-09, results/boost_LV-dc_HV-resistor+boost_LV-generator_HV-resistor+boost_LV-variac_HV-resistor_20261209_124328)

User: per source (DC, generator, variac) one figure per method (PI, FL, MF: all its variants) and a comparison
of the best variant of each method; best by any metric (sortable table on the page); t_end 100 ms; model-free
DMA only (burst MF dropped again). 24 runs, 7.2 min (tunable ctrl: compile 4 s first, then 0.5 - 6 s).
Metrics on the plant's phase-mean current, PWM-period average (variac: 360 Hz average); rms_design_A new.

- FL discrete is closest to the design everywhere: RMS 0.24 / 0.36 A DC, 0.51 / 0.50 A generator, 0.22 / 0.32 A
  variac (burst / DMA); continuous FL overshoots 14 - 31 %.
- PI: overshoot <= 5 %, DC jumps to ~14 A at once then creeps (settles 52 - 54 ms).
- MF (DMA): overshoot 26 - 71 %, phase spread 0.3 - 2.0 A (others < 0.01 A), duty variance 2 - 80x FL's;
  variac: phase current swings ~ +-6 A at 360 Hz (PWM-period average).
- FL with burst sampling: pre-step error 2.3 - 5.9 A (the plant current, not only the estimate: ~10 A at
  10 ms on DC instead of 8.2 A); DMA 0.02 A on DC, 1.4 - 2.4 A with AC sources; PI 0.02 A on DC either way.
  Cause not checked (#25). With the generator no run settles into 2 % within 100 ms.
- Comparison figures now plot the plant's averaged signals (plot_control_results PlantAverage): the
  controller's raw DMA readings alias the variac ripple and made MF unreadable.

### #26 Model-free law inverted over the hold (2026-12-16)

With F and alpha constant the discrete and the continuous inversions give the same duty; the gain can only come from the
change of F, here the load-side voltage's (README, control page step 5). DMA, prefilter, OpenLoopStart, PWL, V_op 32.8 V,
one noise seed (variac: 360 Hz average):
| source | law | overshoot | final error | RMS vs design | duty variance |
|---|---|---|---|---|---|
| DC | MF / MF discrete / FL discrete | 37.7 / 29.1 / 20.5 % | 2.11 / -0.21 / 0.00 A | 2.39 / 0.98 / 0.60 A | 1.1e-3 / 3.2e-5 / 2.3e-5 |
| Generator | same | 49.1 / 49.1 / 33.3 % | 2.93 / -0.41 / 0.19 A | 2.88 / 2.24 / 0.83 A | 1.5e-3 / 3.2e-4 / 1.7e-5 |
| Variac | same | 44.8 / 52.4 / 21.6 % | 2.09 / -1.45 / 0.14 A | 2.29 / 1.93 / 0.57 A | 5.9e-4 / 3.2e-4 / 4.6e-6 |
- MF discrete settles (2 %) with DC only, 78 ms. Phase spread unchanged (0.2-0.3 A): it comes from the F estimate.
- Not checked: why the AC sources gain less. Candidate: the law predicts the load-side voltage only, not V_LV's sag / ripple.
- `loaded_start` was broken by the PWL default (#79; it read `res.t_dc`, GSSAM only): now period_average of the raw signals;
  generator and variac runs OK. Its mean is not compared with the GSSAM_expint one.

### #25 FL start not bumpless: cause (2026-12-16)

Boost, DC 12 V, d0 0.58, 8.1 A per phase, FL (continuous) + model Kalman, PWL plant, loop closed at t = 0 (OpenLoopStart
false), one noise seed. Largest deviation of the plant's phase-mean current:
| case | burst | DMA |
|---|---|---|
| as it is (5-20 ms) | 3.0 A | 4.9 A |
| no ADC noise (5-20 ms) | 2.8 A | 2.3 A |
| no IGBT delays (10-20 ms) | 2.4 A | 0.11 A |
| neither (10-20 ms) | 0.23 A | 0.23 A |
| loop closed at 10 ms (OpenLoopStart; 10-20 ms) | 0.02 A | 0.01 A |
| the same, no noise | 0.18 A | 0.15 A |
- Not the burst: today the DMA is worse. GSSAM_expint shows the same (3.3 / 5.3 A); PI 0.03 A on the PWL.
- IGBT delays (since 2026-12-15): pulses 0.58 us longer = ~0.3 V on L = ~3800 A/s that the FL and the Kalman filter do not model.
  The preload absorbs it at the first update, but the filter starts on the raw sample and then moves to its own biased
  steady state, and the FL follows that move (its duty depends on the voltages and currents, not only on the error).
- First-sample noise: the preload takes it as permanent (an integrator offset of dV/L, 12 500 A/s per V). In the 2026-12-09
  runs there were no delays, so this is the likely cause of the burst-only error then (inferred, not rerun).
- The PI is immune: its duty depends only on the error, with a small gain.
- OpenLoopStart cures it: the integrator is preloaded at every update until the filter has settled. On the bench: let the
  observer run before closing an FL loop; the firmware starts its integrator at 0 (no such transfer).

### No prefilter variants (2026-12-09, results/..._20261209_131222, 42 runs, 14.7 min)

User: FL, FL discrete and MF also without the reference prefilter (same gains Kp 267, Ki 3.56e4; the zero
-Ki/Kp stays; designed overshoot 20.7 % vs 4.3 %). Runs with the prefilter identical to ..._124328.
- Rise 1.4 - 3x faster (FL discrete 3.8 - 5.6 ms vs 9.4 - 13.3 ms); DC FL discrete settles 24 ms vs 30 ms.
- Overshoot: FL 22 - 31 % (DC, variac 360 Hz avg), 36 - 46 % (generator); MF 30 - 88 %.
- FL discrete no prefilter tracks its own design (gray dotted) like FL discrete with it tracks the black one.
- rms_design_A is against the prefilter design for every run: no-prefilter runs rank lower by construction.

## Simulation time: compile vs run (2026-12-09, from runs.mat timing)
- GSSAM_expint, DC, 0.1 s runs, model Kalman (results ..._112511, ..._103006): init (compile) 137-191 s per run,
  solver 8-60 s: compile is ~75-95 % of each run, and it is paid on every run.
- Raw ADC runs (..._094543): init 18 s on the first run, then 0.8-1.5 s. Why the KF runs rebuild so much longer: cause not checked.
- The Controller's `ctrl` parameter (Control logic, MATLAB Function) is non-tunable (Tunable = false), as is `gssam_p`:
  a change in any value regenerates and recompiles that block's code. Model reference judged not worth it.
- Done (user, 2026-12-09): `ctrl` tunable (Control logic), text fields (name, observer_name) left out of the model's copy in
  simulate_converter (a tunable struct cannot hold text). 5 ms FL + model Kalman checks: fixed 128 s compile; tunable
  first build 64 s, then gains x1.1, PI and FL again 0.6-1.5 s; results equal to the fixed build within 6e-14 A.
  Burst <-> DMA alternated (DMA, Burst, DMA, Burst): 46, 1.4, 1.1, 0.8 s: no rebuild at the size change (why the
  cache covers both: cause not checked).
- Fast Restart (5 ms, ctrl tunable): needs the run's solver settings on the model first (simIn cannot change SolverType
  under Fast Restart). Then FL 4.0 s, FL gains x1.1 1.5 s, PI 0.2 s vs 0.6-0.8 s without it; results identical; a
  Burst -> DMA switch errors (ctrl data type changed); every run warns that `p` (non-tunable in several blocks) changed
  and its new value is ignored: a changed operating point would be silently dropped. Not adopted (gain < 1 s/run).
- MATLAB restart: the build does not survive. Fresh session: openProject 27 s, first run compile 108 s, then PI 0.7 s,
  FL DMA 0.9 s. (Why the cold build takes 108 s vs 46-64 s in a warm session: cause not checked.)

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


- Model-free window (2026-12-09, user): the window is now a time. controller_settings ModelFreeWindow default
  max(1, round(25 ms/T_ctrl)) (as ObserverWindow); current_control_test mf_window / mf_windows in seconds (half
  windows, m = round(t*f_ctrl)). Sweep DC, 1 kHz, FL gains (Kp 266.7, Ki 35556), raw ADC, results/boost_LV-dc_HV-
  resistor_20261209_054914 (plots only, docs not updated): window 2 / 4 / 6 / 10 / 50 periods -> rise 21 / 26 / 31 /
  37 / 80 ms, overshoot 29 / 37 / 42 / 49 / 62 %, settled 126 / 158 / 238 ms / not / not; current variance used
  0.011 A^2 (2 periods) -> 0.66 A^2 (50). Shortest window best on every metric; algebraic = SG. Even 2 periods is
  far from the FL design (ts 30 ms, zeta 0.707: about 4 % overshoot): the gains / F_hat lag in the loop to review
  (cause not checked). current_control_test bug fixed: keep mask 5x5 with one observer row (reshape).
- Model-free, prefilter off (2026-12-09, user: gains without zero cancellation, only pole placement; same Kp/Ki):
  results/boost_LV-dc_HV-resistor_20261209_055711 (+ prefilter_vs_none_current.png). SG, windows 2 / 4 / 10 / 50:
  rise 17 / 23 / 37 / 86 ms (with prefilter 21 / 26 / 37 / 80), overshoot 33 / 40 / 50 / 63 % (29 / 37 / 49 / 62),
  settling 118 / 151 / - / - ms (126 / 158 / - / -). The prefilter is not the cause: both keep the slow, window-
  dependent mode. Without it the P kick lifts IL at once, then IL sags back for a few ms (10 and 50 periods) as
  if F_hat absorbed the kick (cause not checked).
- Model-free F_hat vs true F (2026-12-09, user): F_hat replayed offline from res.est with the run's kernels
  (scratch f_check.m), true F = slope of the PWM-averaged plant current over each control period - alpha*u (and
  the averaged-model F, which agrees within 0.1 kA/s). Figure results/boost_LV-dc_HV-resistor_20261209_054914/
  F_hat_vs_true.png. F ~ -(V_HV - V_LV)/L = -190 -> -330 kA/s over the step (it follows V_HV, i.e. the
  controlled current). Window 2: F_hat tracks F (rms 2.5 kA/s vs the past period), but against F over the NEXT
  hold (what the law needs) the miss is 3.6 kA/s rms (max 10), 5x the proportional action |Kp*err| (0.7 kA/s
  rms; 2.1 kA/s right after an 8 A step). Window 50: F_hat ~10 kA/s behind (mean), 12 kA/s rms miss, 10x the
  control action. So the F error, not the gains or the prefilter, sets the loop: Kp*err is ~1 % of |F|.
- Model-free window 10 ms and F linear (2026-12-09, user): ModelFreeWindow default round(5 ms/T_ctrl) (11 samples
  at 1 kHz); current_control_test mf_window = 5e-3 s. New option ModelFreeF "Linear" (modelFreeEstimatorCoeffs
  F="Linear", SG only): F = a + b*t over the window, LS quadratic of y - alpha*integral(u), derivative at the middle
  of the next hold (Ts/2 ahead); exact on a synthetic linear F; noise gain 387 vs 95 1/s (constant, m = 5).
  DC 1 kHz (results/boost_LV-dc_HV-resistor_20261209_061033, plots only): constant F (10 ms) rise 37 ms, 49 %
  overshoot, not settled (= sweep); F linear rise 14 ms (as the FL design), but 90 % overshoot and a lightly
  damped ~65 ms oscillation, not settled at 300 ms, current variance 0.72 A^2 (constant 0.034). Cause not checked.
- Model-free F linear window sweep (2026-12-09, user): current_control_test mf_sweep_f = true (ModelFreeWindow test:
  SG with F constant vs F linear, windows 2-50 periods), DC 1 kHz, FL gains, results/boost_LV-dc_HV-resistor_
  20261209_061943 (plots only). Plant metrics, linear (constant): 2 periods rise 8.6 ms (21), overshoot 18 % (29),
  settled 231 ms (126; controller-side 45 vs 129 ms); 4 periods 9.9 ms (26), 39 % (37), 86 ms (158); 6 periods
  10.8 ms, 58 %, 170 ms; 10 periods 14 ms, 90 %, not settled; 16+ periods unstable (growing oscillation, overshoot
  180-620 %, final error up to 42 A). F linear wants the shortest window (2-4 periods); it is faster than constant F
  at every window, unstable above ~10 periods. The 2-period plant settling (231 ms) vs controller-side (45 ms):
  a slow tail, not checked.

### Model-free F linear: evaluation time (2026-12-09, user)
The fit's time origin is the newest sample (instant k); the model applies the duty computed at k from k to k+1
(ADC ZOH, Controller and duty ZOH all at T_ctrl, no delay block; per-phase latch only shifts phases 2 / 3 by
T_sw/3, 2T_sw/3), so F is evaluated at k + T/2. The user's a*(T + T/2) + b (origin one period earlier) is that
default. 1 T and 1.5 T tried and dropped (oscillating / unstable); option removed. With a firmware computation
delay of one period the match would move to k + 1.5 T (not modelled).

### Model-free with the DMA block (2026-12-09, user)
DC, 1 kHz, DMA (40 readings per channel per control period, raw ADC: block mean for the error), FL gains,
results/boost_LV-dc_HV-resistor_20261209_091645, deleted; the FL and block rows rerun identical in results/boost_LV-dc_HV-resistor_20261209_094543 (plant metrics). Block coefficients checked: degree 2 exact
at k + T/2 on a linear F; degree 1 gives F at the block middle.
| law | rise ms | overshoot % | settling ms |
| FL (raw ADC block mean) | 16.1 | 41 | not settled (+/-1 A wander) |
| MF SG 2 periods, F constant | 20.4 | 30 | 121 |
| MF SG 2 periods, F linear | 8.9 | 18 | 43 |
| MF block, F constant | 17.9 | 26 | 99 |
| MF block, F linear | 12.5 | 29 | not settled (+/-1 A wander) |
FL duty variance 1.0e-5 vs 4e-9 (MF SG constant): measurement noise reaching the duty, source not checked
(probably the raw V_HV / V_LV in the FL inversion). MF block linear noisy: degree-2 derivative over one block,
cause not checked. Figure labels: the block = the DMA block of 40 readings per phase, the SG window 2 periods (3 samples).
Correction (user, 2026-12-09): with the DMA the model-free window is the DMA block of the last period (now automatic);
the "SG window 2 periods" DMA rows above (2 periods of block means) are not a valid setup and the conclusion drawn
from them ("DMA + 2-period window best") is withdrawn. Derivative noise gain of the block kernels (norm of c_der,
phase 1, 40 readings): 558 /s (degree 1, F constant) vs 4340 /s (degree 2, F linear), 7.8x: consistent with the
noisy F-linear block run (the loop effect itself not checked). 2m+1 samples: only the SG kernel convention of
modelFreeEstimatorCoeffs; alg_est_coeffs takes even counts (the block uses 40).
Expected FL response vs the DMA runs (results/..._094543): all three laws (FL included) lag the designed curve by a few ms
and overshoot to ~18 A against 16.3 A designed; a common cause, not the F estimate. Candidates (not checked): the 1 ms
hold and the DMA block mean (about T/2 old) left out of the continuous design, the sensor RC.

### Model-free with alpha from the KF (2026-12-09, user)
DMA, DC, 1 kHz, Model Kalman, results/boost_LV-dc_HV-resistor_20261209_103006 (plant metrics; raw-alpha values of
results/..._094543 in brackets): FL with the KF 15.0 ms rise, 20.7 % overshoot, 59 ms settling (FL raw: 16.1, 41 %,
not settled); MF block F constant 17.9 ms, 26.3 %, 99 ms (17.9, 26.2 %, 99); MF block F linear 12.6 ms, 28.9 %, not
settled (12.5, 29.1 %). Smoothing alpha changes the MF runs by < 0.2 points: the noise of alpha is not what limits
them; the F-linear wander comes from the F estimate. In these runs res.est.IL is the KF's current (the figures'
"current used by the controller"), while the MF law used the raw block mean.
ModelFree test after the DMA-only refactor (results/..._112511, DMA, DC, 1 kHz, Model Kalman): FL 15.0 ms / 20.7 % / 59 ms;
MF F constant alpha measured 17.9 / 26.3 / 99 (identical to ..._103006); alpha fixed 19.1 / 32.8 / 105; F linear 12.6 / 28.9 / not settled.
Control page figures and tables (Laws runs of 2026-12-08/09) still have ADC rows and the old burst-window model-free: rerun needed.

## AC-source loaded start and shared operating point (2026-12-09)

- Open-loop probe (generator 3000 rpm, d0 0.255, 2.5 ohm): from the no-load start (37.75 V, 8.7 A) the bus sags to
  32.90 V and the current to 7.62 A in ~20 ms; the variac's PWM-period current swings ~4-11 A (360 Hz ripple, ideal source).
- Fix: `p.V_src_start` (opt-in) = the loaded mean source-bus voltage, from open-loop pre-runs (`tools/loaded_start`, 10 ms
  settle + 2 AC periods averaged, repeated until it moves < 20 mV); `simulate_converter` starts the bus capacitor
  (`V_src0`), the GSSAM `x0`, `side_avg_ic` and `V0` there. The AC inductor currents still start at zero: generator
  dip to 4.4 A in the first 4 ms, back to 8.71 A by 16 ms (drift < 0.05 A in the last 4 ms before the switch).
- Diode-bridge chatter: start value 32.994 V stopped ode23t with 1000 consecutive zero crossings at 1.67 ms (Diode
  rectifier, Generator); 32.91-33.2 V run fine. loaded_start retries 10 mV higher; the returned start has run.
- Shared point: generator and d0 solved together (V 32.89 -> 32.53 -> 32.49 V, d0 0.255 -> 0.309), variac position
  0.1106 (no-load formula) -> 31.18 V loaded, 0.1150 -> 32.49 V. After the step to 16 A: V_LV 32.49 (DC), 31.98
  (variac), 30.04 V (generator); duty 0.496 / 0.502 / 0.515.
- FL discrete (burst) only (results/boost_LV-dc..._20261209_173950), vs the 16:15 run (12 V / generator 37.8 V no-load):
  pre-step error generator 2.98 -> 0.78 A (largest deviation 5-20 ms: mostly the start dip and the 1.5 kHz ripple), variac
  (360 Hz average) 0.88 -> 0.45 A; overshoot DC 6.0 -> 11.6 %, generator 31 -> 31 %, variac 6.5 -> 12.4 %; RMS vs design
  DC 0.30 -> 0.44, generator 0.91 -> 0.77, variac 0.33 -> 0.45 A. The higher DC / variac overshoot comes with the new
  32.5 V point (same pole-placement design), not with the start.

## PI design sweep: crossover x PI phase (2026-12-09)

- Linear (discrete small-signal loop, DC test point 32.5 V / 16 A design, ZOH + sensor RC; scratchpad pi_sweep_linear.m):
  fc 40-200 Hz x pi_phase -88..-10 deg. The plant's phase near the crossover is ~0 deg (-2.9 deg at 100 Hz), so
  PM = 180 + angle(G) + pi_phase rises as pi_phase -> 0 while Ki (prop. to -sin(pi_phase)) falls: a less negative
  pi_phase is slower, not faster (my earlier suggestion of a PI zero near 10-30 Hz was wrong). Faster only with a higher fc;
  GM < 6 dB at fc >= 180 Hz with pi_phase -88/-80. Unstable: 40 Hz with pi_phase >= -30.
- Cause of the slow tail: plant zero at 10.5 Hz (tau 15 ms = R_load C_HV / 2; others at 199 Hz); every PI leaves one
  closed-loop pole between the integrator and that zero, |z| 0.955-0.963 (tau 22-27 ms, 100 -> 200 Hz), the next at <= 3.3 ms.
- GSSAM, DC, burst, test settings (scratchpad pi_sweep_sim.m): rise / settling 2 % / ss error / error at 70 ms / duty var:
  100/-88 (now) 48 ms / not in 100 ms / -0.25 A / 0.74 A / 2.3e-4; 140/-88 38 / 72 / -0.12 / 0.45; 140/-70 41 / 78 / -0.15 /
  0.52; 160/-80 33 / 67 / -0.07 / 0.33; 160/-70 34 / 67 / -0.08 / 0.37; 180/-60 (PM 54, GM: no -180 crossing below Nyquist)
  31 / 63 / -0.06 / 0.30 / 1.3e-4; 200/-50 (PM 52) 30 / 62 / -0.04 / 0.26 / 1.2e-4, 0.17 % overshoot; 200/-40 35 / 70.
  No overshoot except 200/-50. Not run: generator / variac, other operating points, a one-period computation delay
  (would cost 65-72 deg at 180-200 Hz; the GSSAM runs have the controller's real timing).

## Full control rerun at the shared point (2026-12-09)

- results/boost_LV-dc_HV-resistor+boost_LV-generator_HV-resistor+boost_LV-variac_HV-resistor_20261209_185307 (42 runs,
  16 min, docs = true): V_op 32.508 V, d0 0.3087, V_HV 62.5 V design (60.5 V at the start); variac 0.120 with R/L
  placeholders; AC sources from their pre-run op. After the step: V_LV 32.51 DC, 31.17 variac, 30.04 V generator.
- Pre-step error: DC 0, generator 0.054 A (every law), variac 0.37-0.98 A (its 360 Hz average window reaches past the
  switch; the plant is flat before it).
- FL discrete (burst / DMA): RMS vs design DC 0.44 / 0.47, generator 0.76 / 0.75, variac 0.47 / 0.52 A; overshoot 11.6 /
  14.3, 30.1 / 29.7, 18.8 / 20.1 %; settling 36.6 / 31.7, 78.6, 52.4 / 51.4 ms. vs the 16:15 run (12 V DC): DC overshoot
  6-8 -> 12-14 %, variac 4-6.5 -> 19-20 % (new point and the variac's R/L), generator unchanged.
- FL continuous: overshoot 32-38 % (DC, variac), 42-47 % (generator); with the prefilter 0.65-1.0 A above the reference
  (was 16-21 % at 12 V). PI: rise 48-51 ms, -0.25 to -0.32 A at 100 ms with every source (DC at 12 V settled in 52-54 ms).
- MF F linear with the variac (burst and no prefilter): duty 0.31 -> 0.39 at 20.5 ms, 0.50 at 22 ms, 0.77 at 30 ms; plant
  IL peaks ~72 A at 30 ms, back to ~12 A by 60 ms, ends -2.4 A (overshoot 727 / 818 %, V_LV down to 23 V). The same
  law with DC / generator: 31-39 % overshoot. Cause not investigated (F-linear estimate vs the variac's 360 Hz ripple
  and the loaded start are candidates); was 42-106 % in the 16:15 run (ideal variac, no-load start).
- No diode-bridge chatter in the 42 runs.

## Variac impedance placeholders (2026-12-09)

- No published typical value found (manufacturers give load ratings / "negligible regulation"). Estimate (user agreed,
  until measured, BENCH_MEASUREMENTS.md #1): output side R 20 mOhm, L 30 uH per phase (3-8 % short-circuit impedance at
  14.6 V phase, ~39 A RMS line; grid impedance x ratio^2 = 0.013 is negligible). Input: 127 V phase / 220 V line-line,
  60 Hz, 3-phase 50 A breaker (user).
- Bridge short-circuit current at 30 uH ~1.6 kA >> ~50 A load: conduction stays in pulses, so the controller keeps the
  peak-charging curve (var_R = 2 R_on + 2 R, L left out; assert for an ideal source removed) and the CasADi plant keeps
  the peak model for the variac (continuous-conduction model only for the generator; CasADi variac with R not run:
  untested).
- Control test, FL discrete (burst), variac only (results/boost_LV-variac_HV-resistor_20261209_181328), vs ideal (_173950):
  position for 32.49 V loaded 0.1204 (ideal 0.1150); pre-step PWM-average current swing 1.7-15.4 A (ideal -1.3-17.3);
  after the step V_LV 31.31 V (pp 2.8 V; ideal 32.08, pp 4.0); 360 Hz metrics: pre-step 0.48 A, overshoot 12.2 %,
  ss error -0.42 A (ideal +0.14), RMS vs design 0.43 A, not settled in 2 %. The controller's estimate sits at 16.00 A
  while the plant's mean is 15.56 A: the variac model's bias without L (-0.44 A).
- Pages still describing the ideal variac (their results were made with it): observers page, generation page,
  generation_system README.

## AC source started from the pre-run's operating point (2026-12-09)

- The dip came from the source block's series L (Programmable Voltage Source (abc), impedance option 4): its winding
  currents start at 0 whatever V_src0 is. Fix (user: option 2): `loaded_start` runs whole AC periods (ceil(10 ms) + 2
  periods), `simulate_converter(..., SourceOperatingPoint=true)` returns `res.src_op` (simscape.op.create of the log at
  t_end: the source's side circuit and, GSSAM plant, C_src; the integrators of the coupling are left out), and
  `p.src_op` is applied as the model's Simscape operating point at the plant's path (GSSAM: Inputs u/Circuits/Source
  side + C_src; Simscape plant: LV/HV side; SPS: ignored). simscape.op.create stores the winding currents with
  priority None (a guess): raised to High for i_a, i_b (i_c from the star point).
- Probe (generator, open loop, 8 ms): bus mean 32.498 / 32.499 V over the first two AC periods (min 32.47), vs 32.05 V
  (min 31.61) from zero currents.
- Control test FL discrete (burst), generator only (results/boost_LV-generator_HV-resistor_20261209_183359): V_op
  32.508 V (32.486 before: the pre-runs now average whole periods), d0 0.3084; open-loop phase current 8.67-8.69 A
  from 0 to 20 ms (was 4.4 A min in the first 2 ms, 8.7 A by 16 ms); pre-step error 0.78 -> 0.05 A; rise 11.1 ms,
  settling 78.6 ms, overshoot 30.1 % (30.6), ss error 0.08 A, RMS vs design 0.76 A (0.77): the closed loop unchanged.
- Variac (pre-run only, 0.1204, d0 0.3084): loaded mean 32.47 V; started from its op, the 360 Hz-period means are flat
  from the third period (IL 8.85 A, V_LV 32.47 V); the first ~5 ms keep a small transient (IL -0.4 A, V_HV 45.24 ->
  44.97 V): the GSSAM state x0 (steady state at constant V_src), not the source. A 2-period variac run with the op
  stopped at 23.7 ms on the diode-bridge chatter (1000 consecutive zero crossings, Diode rectifier, ode23t): the same
  fragility as the 32.994 V start; a full rerun may hit it in a closed-loop run (loaded_start only retries its own).

## PI design 180 Hz / -60 deg adopted (2026-12-09)

User chose 180 Hz / -60 deg from the sweep (over 200 / -50: PM 54 vs 52 deg, Ms 1.80 vs 1.84, delay margin 0.84 vs
0.73 ms, |T(360 Hz)| 0.52 vs 0.77, for ~1 ms of settling). Gains of every source designed at the DC point:
Kp 9.0e-4, Ki 1.98 (PI zero ~350 Hz), PM 54 deg, slow pole |z| 0.956 (tau 22 ms). Full rerun
(results/..._20261209_195901, docs = true): PI no overshoot (<= 0.07 %), settling 63 / 70 ms DC, 69 / 73 ms generator,
64 / 59 ms variac (burst / DMA), rise 31 - 33 ms, final error -0.05 to -0.11 A, RMS vs design 0.97 - 1.18 A
(was: no settling in 100 ms, rise 48 - 51 ms, RMS 1.4 - 1.5 A). Other laws unchanged. Neither design survives a
one-period computation delay: recheck once the firmware's timing is known.

## Model-free law worse at the shared 32.5 V point: checks (2026-12-09)

- Gains: MF uses the FL's pole placement (Kp_i 266.7, Ki_i 35 556 from ts 30 ms, zeta 0.707; no plant or
  operating-point term), identical in every run since 2026-12-09 10:30; FL discrete uses the same gains too
  (it differs only in the discrete inversion).
- Check 1 (scratchpad copy of current_control_test, DC only, V_LV 12 V / d0 0.58, today's code): MF and FL
  metrics identical to the 16:15 run (MF F constant rise 17.9 ms, settling 72 ms, overshoot 26.2 %). The change
  is the operating point alone (V_HV 26 -> 45 V at the start, 35 -> 62 V after; ripple p-p 3.9 -> 5.8 A).
- Check 2 (linear sampled loop: IL_dot = u, ZOH 1 kHz, sensor RC 1 kHz, DMA block mean, Tustin integral,
  prefilter): these gains give 4.5 % overshoot, settling 26-29 ms (no prefilter 30-32 %). FL discrete in the
  GSSAM: 6-8 % (old point), 12-14 % (new). So the gains are fine; the excess of FL (continuous, 20-32 %) and MF
  (26-38 %) comes from their inversion / F estimate. MF at both points: duty moves ~0.002/ms right after the
  step (FL discrete ~3x faster): its velocity form u_k = u_{k-1} + (v - IL_dot_meas)/alpha is held back early,
  then the integral overshoots. Not verified: whether the DMA-block derivative is biased by the switching ripple
  (larger at the new point). Next test: MF with the F estimate replaced by the model's F (isolates the estimate).
- Check 3 (2026-12-09, user): new `ModelFreeF="Model"` (diagnostic, simulation only): the model-free law with F
  from the averaged model and the observer's state instead of the DMA-block estimate (alpha, raw error,
  velocity form unchanged). DC, GSSAM, DMA, with prefilter (scratchpad copies of current_control_test):
  | point | FL | MF F model | MF F constant | MF F linear | FL discrete |
  | 32.5 V: rise / OS / phase spread / RMS vs design | 20.7 ms / 31.9 % / 0.02 A / 1.76 A | 20.9 / 29.6 / 0.005 / 1.71 | 27.0 / 37.7 / 0.37 / 2.44 | 18.2 / 31.3 / 2.0 / 1.80 | 8.5 / 14.3 / 0.006 / 0.47 |
  | 12 V | 15.0 / 20.7 / 0.005 / 0.86 | 15.0 / 20.1 / 0.005 / 0.84 | 17.9 / 26.2 / 0.34 / 1.40 | 13.3 / 24.6 / 1.86 / 1.29 | 9.4 / 8.0 / 0.003 / 0.37 |
  With the model's F the model-free law is the continuous FL (same numbers). So the estimate adds: F constant
  +6 ms rise, +6-8 points overshoot, 0.35 A phase spread; F linear 1.9-2 A phase spread. The rest of the
  overshoot (20 -> 30 % from 12 to 32.5 V) is the continuous-time inversion, shared with FL; the discrete
  inversion (FL discrete) removes most of it. The hard-coded 32.5 V point (V_op 32.508, d0 0.3087) reproduced
  the 18:53 run exactly.

### IGBT switching delays (#8, 2026-12-15)

- Datasheet (SKiM450GD126D, 600 V, 450 A, R_G 3 Ohm, 125 degC): td(on) 250 ns, tr 55 ns, td(off) 800 ns, tf 120 ns.
  Our currents are 5-30 A, far below the 450 A test point (Fig. 7 starts at ~100 A: td_off ~950 ns, tr ~110 ns, tf
  ~30 ns there); the gate resistor of the board is not known. The table values are used.
- Each IGBT conducts from gate rising edge + t_on to falling edge + t_off. Single switch: the pulse is ext = t_off - t_on
  (0.58 us, 1.17 % duty) longer. Complementary: shifting the period by t_off, every gate interval [a, b) becomes
  [a - ext, b): the dead time is effectively t_dead - ext = 1.42 us. GSSAM (no dead time): u's pulse starts t_on
  (+ t_dead_shift, source LV) and is ext longer; source on HV (current negative at both edges, u's state ends when the
  high IGBT turns on and starts when it turns off) it starts t_off and is ext shorter.
- The Controller's dead-time compensation used 2 us (#72), 0.58 us too much; now the effective 1.42 us
  (`t_dead_comp`). Derivation (complementary, gates from MCPWM with the dead time on the rising edges, IGBT on
  delay `on`, off delay `off`, ext = off - on): source on LV (IL > 0) the low IGBT conducts from its gate's rise + on
  to its fall + off, i.e. its gate width D_bot*T - t_dead plus ext; with D_bot = d + t_comp/T that is
  d*T + t_comp - (t_dead - ext). Source on HV (IL < 0) the low state lasts from the high gate's fall + off to its
  rise + on, D_bot*T + t_dead - ext with D_bot = d - t_comp/T. Both are d*T exactly when t_comp = t_dead - ext.
  So the GSSAM (no dead time) needs no duty correction in the complementary gating (gssam_ext 0; before +-ext/T).
- Linear conduction models (V_CE0 + r i, V_TO + r i) are the datasheet's high-current fits; at 5-15 A the curves
  (Fig. 1, 11) are below them (bench check, BENCH_MEASUREMENTS #5).

### Dead-time compensation outside the Controller; dead time in the GSSAM (2026-12-15)

- The compensation is a block between the Controller and the Plant (`dead_time_compensation`), so the Controller is
  the firmware's code path (no compensation); `p.dead_time_comp = false` runs every plant as the bench would.
- The GSSAM models the dead time as a duty: in CCM the low IGBT's state lasts D_bot*T - i_dir*t_dead_eff (derivation in
  #72 above), so u gets d_ext = -i_dir*t_dead_eff/T; the pulse start (t_dead_shift, gssam_delay = off) was already there.
  The sign is the power flow's, not the phase current's: at zero crossings (light load) it is wrong, as the old
  compensation was (#19); PWL / GSSAM_DCM / Triangle do it per edge.
- Open loop, 15 ms, mean of the last ms, IL total / load-side V against Simscape:

  | Case | Compensation | Simscape | SPS | PWL | Triangle | GSSAM_expint | GSSAM_DCM |
  |---|---|---|---|---|---|---|---|
  | Bidir, source LV | on | 26.3539 A | +6.8 mA | +10.1 | -3.6 | +10.4 | +10.4 |
  | Bidir, source LV | off | 24.2575 A | +9.8 | +7.8 | -4.8 | +7.4 | +7.4 |
  | Bidir, source HV | on | 3.4104 A | +19.0 | +3.8 | +3.8 | +3.9 | +3.9 |
  | Bidir, source HV | off | 3.0781 A | +12.0 | +4.7 | +6.0 | +4.4 | +4.4 |

  Voltages within 0.8 mV everywhere. "On" equals the in-Controller version and the run before the GSSAM change.
- Untested: the GSSAM's dead time at light load / DCM, with the AC sources, and with ControllerCode="Firmware" (whose
  runs now get the outside compensation too; before, none).

### Device drops in the model-based Controller; compensation sign (2026-12-15, #73, #29)

- Leg equation of the Controller (control direction, a = fraction of the period on HV), `control_task` device_drops /
  firmware `model.h` leg_drops: L IL' = s (V_LV - a V_HV) - R_L IL - ((1 - a)(v0 + r0 IL) + a (v1 + r1 IL)); load on HV:
  v1 = k VD, r1 = R_diode, v0 = k VI, r0 = R_igbt; load on LV: the IGBT and the diode swapped; k = s (+1 load on HV,
  -1 on LV). Used by FL (solved for a), the model Kalman (mkf_model), the plant ID (known part taken out of y; R_L, VD
  still identified) and the firmware's model_derivatives (telemetry). Model-free: unchanged (alpha only).
- Check, GSSAM_expint open loop at its steady state (25-30 ms), the model's L*IL' at the effective duty (d0 +
  igbt_timing gssam_ext), which should be 0: new model -0.0000 / -0.0000 / -0.0001 / -0.0001 V in Boost / Buck /
  Bidirectional LV / HV; old model +0.43 / +0.40 / +0.38 / -0.36 V; old complementary FL (VD neglected) +1.09 / -1.07 V
  (7-9 % of V_HV in duty). The model knows neither the dead time nor the IGBT delays: the integrator absorbs them.
- Closed loop FL (Kp 400, Ki 8.2e4, 50 ms): both codes compile and run (Simulink and CasADi); FL still wanders about the
  reference (#47), so the means of the two codes differ by up to 1.8 A (as before the change: table above). The
  firmware compiles clean with xtensa-gcc (3 PWM modes x plant ID off / on).
- CasADi plant: the same drops averaged (drops in casadi_plant); dead time and IGBT delays as the GSSAM's duty correction since 2026-12-15 (#75).
- #29 / #19: compensation sign from the total current. Bidirectional source HV, 5 Ohm, d0 0.617, open loop, compensation
  on, 35-40 ms: PWL 0.305 / 0.305 / 0.305 A, Simscape 0.323 / 0.328 / 0.330 A (per-phase sign: +0.83 / -0.71 / +0.83 A).
  PWL and Simscape differ by 67 mA in total there (light load, zero crossings): not checked.

### Rectifier rerun with the datasheet diode model; the variac's placeholder impedance (2026-12-15, #24)

- `rectifier_average_model` (results/rectifier_20261215_075328): generator voltages +0.35 V in the simulation and the model
  alike (errors unchanged: <= 0.23 / 0.31 / 0.45 / 0.64 V from 9 to 54 A). The variac's first run with its placeholder
  R = 20 mOhm, L = 30 uH (the 2026-12-07 run was ideal): continuous conduction from ~36 A; peak charging (ideal source,
  (2R + 2R_on)I) 0.6-1.0 V high from 9 to 180 A, its ripple 1.7-3.1x high; resistive +0.2 to -0.9 V; the generator's
  continuous-conduction model 0.15-0.25 V low from 27 to 90 A, 0.9 V at 180 A. The Controller's variac source model (model
  Kalman, ctrl.var_*) is the peak-charging curve: possible bias with the variac (cf. Phase 9 "variac + DMA + model Kalman
  0.25-0.31 A low"), not checked. The script titles the variac figure "Generator, NaN rpm" when the variac has L > 0
  (its branch on L), cosmetic, not fixed.
- Variac inductance scale (user, 2026-12-15: "probably H, not uH"): the series (leakage) inductance limits the load
  current: at 60 Hz X = 377 Ohm per henry, so 1 H on the 18.7 V phase (32.4 V line-line) would pass ~50 mA. A henry-scale
  value is the magnetizing inductance, a shunt branch (127 V / 377 Ohm ~ 0.34 A of magnetizing current per henry) that does
  not limit the DC side. The pulse current through 30 uH is set by the few volts between the line and the bus
  (di/dt ~ 2 V / 30 uH ~ 67 A/ms over ~1 ms); the bus ripple is set by C = 12 mF (2 V pp simulated). Value kept until the
  bench measures it (BENCH_MEASUREMENTS.md).

## Observers in the firmware (#104, 2026-12-18)

`observer_type_t` (control_types.h) selected by `O none|kf|mkf`; dispatch in `observer.c` (`observer_start` / `observer_update` /
`observer_predict`); state word bits 6-9 (now u16: frames 1 byte longer). Boots in `kf`. The model-based one is the simulation's with the
load current as a state (`ModelKalmanLoad` "RandomWalk") and no sensor states:

- The +0.6..0.9 A offset of the simulation's default came from the load identification ("LoadId"), not the filter: 8.72 A for 8 A in
  the Buck, 8.03 with "RandomWalk" (8.07 / 8.02 Boost). Sensor states: no difference in closed loop (6 states instead of 11).
- `ControllerCode="Firmware"` now honours `Observer` / `ObserverMethod` (it always ran the KF before): default `Observer=false` = none.
- Same inputs to both codes: x equal to 1e-4 or better (float against double); theta_sys 4e-4. First periods differ (initial duty).
- The discretization needs 12 series terms (|eig(A Ts)| up to 1.8: 80 uH, 12 mF, 1 kHz).

Closed loop, IL1 range at 8 / 12 A (PWL, 1 kHz, both codes within 0.1 A with the PI):

| | none | kf (Q x100) | mkf |
|---|---|---|---|
| PI, Buck | 7.7-8.5 / 11.7-12.4 | 7.6-8.3 / 11.6-12.4 | 7.9-8.3 / 11.9-12.3 |
| PI, Boost (Bidirectional the same) | 7.7-8.2 / 11.7-12.3 | 7.7-8.3 / 11.7-12.3 | 7.8-8.2 / 11.8-12.3 |
| FL, Buck | 4.3-9.9 / 7.1-16.4 | 1.7-9.2 / 5.8-16.1 | 6.5-8.7 / 11.2-12.5 |
| FL, Boost | 5.2-10.8 / 3.3-18.7 | 4.7-11.6 / 5.2-16.1 | 7.7-8.4 / 11.9-12.3 |

Model L wrong (mkf, plant 80 uH): +-20 %: PI unchanged, FL Buck 8 A -> 6.9 / 7.9 A mean, Boost within 0.1 A; x1000 (`L_nom`, #105): FL
peaks 99 A (Buck), 63 A (Boost). Emulated bench (`check_emulator.py`, observers switched with the PI running): Buck, Boost, Bidirectional
ALL PASS, the current stays within 0.55 A at each switch.

`L_nom` fixed to 80 uH (user, 2026-12-18, #105). FL with the board's own constants (Kp 40, Ti 1000, RL 0.001, VD 0.8), mean at 8 / 12 A,
peak of the run: 80 uH, mkf: Buck 6.0 / 10.3 (10.8), Boost 6.9 / 11.2 (11.6); kf: Buck 0.8 / 1.1 (2.4), Boost 3.5 / 3.5 (3.8). With the old
0.08 H: peaks 64-73 A in all four. No spikes left; the steady error is the gains' (no integral) and RL / VD.

MATLAB crashes: `earlyoom` (--prefer MATLAB, 5 % RAM and 10 % swap left) stopped it 4 times on 2026-12-18 (`journalctl -u earlyoom`),
the 05:32 long run among them.

## Gains in the firmware (#105, 2026-12-18)

`Firmware/main/gains.c`, called by `control_step` when the control mode changes; design values in `calibration.h` (the simulation's
`current_control_test` design: PI 180 Hz / -60 deg, FL ts 30 ms, zeta 0.707, 10 A per phase, load `R_LOAD_nom`). Computed, not a table:
the FL's gains are the same for every converter, but the PI's change with the source voltage (Boost Ki 6.44 at 12 V, 1.55 at
100 V; Buck 16.4 -> 2.13), so a table per converter and mode would hold for one voltage only.

- PI: `currentPlantSmallSignal` with equal phases (3 states with the sensor filter), matrix exponential, response at the crossover,
  closed loop checked (A^1024 vanishes). Equal to `current_control_gains` within 2e-5 relative, 3 converters x 12 / 24 / 48 / 100 V.
- Design current kept within reach of the load at that voltage: Boost / Bidirectional at least 1.2 V / (3 R), Buck at most 0.6 V / (3 R).
- Source below `V_SOURCE_MIN` (5 V) or no valid design: duty 0 and a new try every period (the mode can be sent before the source is on).
- The voltage is read once, at the `M` command: after a large change of the source, send `M` again.
- A mode change now restarts the integrals at 0 (they mean another thing in each law): the current dips and comes back.
- `R_LOAD_nom` (1 Ohm) must be the bench's: it is not measurable at 0 A. Linear loop (12 V Boost): gains for 1 Ohm are stable from 0.4 to
  5 Ohm, 10 and 20 A; one unstable case found: Bidirectional, 24 V, 5 Ohm, 20 A (pole 1.22). The Buck barely depends on R.
- The studies still give their own gains (`Kp_i`, `Ti_i` of `control_params_t`; 0 = the firmware's own). Telemetry group 15: the gains.

## Buck PI and the firmware's filter (#102, 2026-12-18)

Buck, HV 30 V, 0.4 Ohm, PI gains designed for this point (Kp 0.00334, Ki 7.34). Emulated bench, all groups, last 0.3 s of each hold:

- Open loop: x_IL1 = z_IL1 on average, noise 0.097 -> 0.03 A. After a duty step z peaks at 16.0 A, x at ~7.9 A and late.
- PI 8 A: oscillation at 80 Hz, z +-6.1 A (std), x +-2.0 A: |x/z| 0.34, phase -63 deg. Boost: same filter, about the same
  (0.40, -62 deg at 67 Hz), but stable (z +-0.13 A).

Only the filter changed (same gains and plant, 0.3 s, IL1 range at 5 and 8 A):

| Code | Filter of the PI's current | 5 A | 8 A |
|---|---|---|---|
| control_task | none (the default, Observer=false) | 4.7-5.5 | 7.7-8.4 |
| control_task | per-signal KF, as the firmware | 1.5-8.5 | 1.8-17.9 |
| control_task | model-based KF | 5.4-5.8 | 8.5-9.0 (offset +0.6..0.7 A) |
| firmware | per-signal KF, Q x1 (now) | 1.9-8.1 | 1.8-17.8 |
| firmware | Q x10 / x100 / x1e4 | 4.1-5.7 / 4.6-5.3 / 4.7-5.5 | 6.6-9.3 / 7.6-8.4 / 7.7-8.4 |

Cause: the filter's lag; the two codes agree with the same filter. The PI design (180 Hz crossover) does not include the filter.
Not checked: the FL with a faster filter (#47), Q x100 on the other converters, where the model-based KF's offset comes from.

## Emulated bench: every mode and its speed (2026-12-18)

`check_emulator.py` (steps 5 -> 8 A, variac 8 -> 12 A), one simulation per row, firmware controller, default gains, T/6. Protocol, duty clamp,
profiles, `F stop`, all 15 groups: pass in every row, 0 gaps, 0 CRC errors. IL1 range over the last 100 ms:

| Case | PI | Feedback linearization |
|---|---|---|
| Boost, DC 12 V, 1 Ohm | 4.8-5.3, 7.6-8.5 A | 2.5-9.5 A for 5, 3-10.9 A for 8 (peak 19 A); same at T/30 (peak 18 A) |
| Bidirectional, DC on LV | 4.7-5.3, 7.7-8.3 A | 3.4-6.9, 6.7-9.6 A |
| Buck, HV 30 V, 0.4 Ohm | oscillates: 1.3-10.8, 1.8-18.7 A (#102) | 0-9.6, 0-17.6 A |
| Boost, generator | 8 A held; 5 A out of reach (duty 0 gives V_LV/(3R) = 6 A) | falls to duty 0 and stays (6 A for 8) |
| Boost, variac | mean 8.0, 12.0 A, +-2.5 A at the source's ripple (also in open loop) | 2-19 A for 8, 2-34 A for 12 |

- **pwl_step hang (fixed)**: Bidirectional, open loop 0.2 -> PI at 5 A: endless loop at zero current with the high IGBT on and
  0 < V_HV - V_LV < VI. The current was sent backwards although the IGBT's threshold VI (in the model since 2026-12-15) was not
  overcome, came back at once, and so on. Now it stays at 0 (`conduction`, g == 2). Not changed: the low IGBT with V_LV < VI (same
  pattern, not reachable in our cases); `dcm_intervals` (GSSAM_DCM) takes HIGH_NEG without looking at VI, not checked.
- **Speed** (PWL, DC source, x slower than real time without the link): 7.0 before. `expmv` (Taylor series on the vector instead of the
  5 x 5 exponential; results equal to 1e-11 A in DCM, duty 0.8, Buck, Bidirectional): 4.0-4.5, for every PWL user. Emulator at
  T/6: 1.1-1.2, at T/3: 0.7-1.0. Plant exact at any step; the sensors see fewer ripple points (mean IL error against T/30, worst: T/6
  0.033 A, T/3 0.19 A at 50 A). With the link: 0.67x real time at T/6, 1.00x at T/3 (page, all groups). Accelerator mode: no gain.
- Generator / variac: `side_circuit_spp` = the plant's step and RelTol 1e-4 (emulator only): 90x -> 27x slower (T/3: 18x), V_LV and IL
  equal to 1 mV, 1 mA (T/3: 2 mV, 20 mA). `SideSolver="Fixed"`: 400x, no. Left to try: the averaged rectifier in place of Simscape's circuit.
- Once, the generator failed to compile right after Buck runs in the same session (`AC source ... parameter L ... type string`); the
  same call passed later. Cause not found; rerun, or restart MATLAB.

## Order studies, plant study and source study (2026-12-16)

Order studies (`run_order_study`, DC step cases, `results/order_<case>[_dcm]_20261216_*`; variac sweep dropped, user):
- GSSAM_expint, IL ripple error at orders 12 / 21 / 36 / 45: boost 0.30 / 0.17 / 0.13 / 0.12 %, buck 0.27 / 0.12 / 0.06 /
  0.04 %, Bidirectional HV 0.26 / 0.13 / 0.06 / 0.04 %, LV 0.28 / 0.17 / 0.12 / 0.11 %. Load-side V: boost / LV flat at
  1.1-1.2 % from order 9; buck 3.5 % at 12, 1.2 % at 21, 0.84 % at 39. Suggested (gain rule): boost 21, buck 39, HV 33, LV 21.
- GSSAM_DCM with `MaxTimeRatio=0.5` (stop at the first order slower than half the Simscape run, user): boost and buck stopped
  at 30, suggested 21; HV 33 (13.8 s against a 13.5 s limit, kept); LV 27. V ripple 30 % (boost) / 26 % (LV) at every order: #78.
- Chosen (user): one order per converter, Bidirectional the higher of HV and LV: `gssam_order` (GSSAM_expint 21 / 39 / 33,
  GSSAM_DCM 21 / 21 / 33).

Plant study (`results/plants_20261215_185922`, spectral rows rerun at those orders, one run each): GSSAM ode45 is now 45-144 s
per 0.1 s, slower than Simscape (18-91 s); GSSAM_expint 0.8-1.4 s; GSSAM_DCM 5.5-62 s (62 s in the Bidirectional HV 5 Ω DCM case).
The order does not change the CCM-only error of GSSAM_expint (0.43 A median, 4.0 A in the boost 5 Ω down step).

Source study (`results/sources_20261216_094432`, PWL and Triangle only, user): boost with DC, generator, variac, ZIP load.
IL DC error PWL 5.2 / 4.7 / 25 / 5.2 mA, Triangle 98 / 44 / 90 / 116 mA; run 4.9-87 s against Simscape 146-1432 s (0.71 s
profile). Variac check of the chosen orders (boost_variac, order 21, `results/variac_check_20261216_*`, accuracy only):
GSSAM_expint IL DC error 1.64 A (the same 1.644 A at order 36 on 2026-12-15: the CCM-only limit at light load, not the order),
ripple 0.15 % IL; GSSAM_DCM 69 mA (247 mA at order 12 on 2026-12-14, before #76), ripple 0.11 % IL, V 5.7 % (#78), 299 s per run.

GSSAM (ode45) order study (2026-12-16, user: `MaxTimeRatio=0.5` as GSSAM_DCM; `results/order_<case>_ode45_20261216_*`):
the gain rule never converged before the time limit, so each suggestion is the first order past half the Simscape run:
boost 6 (9.6 s / 9 s limit; IL 0.82 %, V 0.11 %), buck 12 (9.6 / 9; 0.27 %, 3.5 %), Bidirectional HV 15 (16.9 / 13.5; 0.21 %, 1.4 %),
LV 9 (16.5 / 14; 0.42 %, 0.06 %). Default (gssam_order): 6 / 12 / 15. Strictly inside the limit it would be 3 / 9 / 12.
ode45 times are noisy (LV order 6 took 11.5 s, HV 3.1 s). Plant study GSSAM rows rerun at 6 / 12 / 15: 4.5-23 s per 0.1 s
(median 9.5 s, 2.5x faster than Simscape; was 96 s at 21-39), IL ripple error median 0.82 % (0.12 % at 21-39), V 1.2 %; DC errors
unchanged (the order does not touch the averages).

## Control page rerun (#80, 2026-12-18)

`current_control_test` (plant PWL, docs = true), 48 runs, 9.4 min: results/boost_LV-dc_..._20261218_111231. Shared point: V_op 32.807 V, d0 0.3056,
8.8 A and V_HV 45 V before the step, 57-60 V after; variac 0.1203. V_LV after the step 32.8 DC / 31.6 variac / 30.4 V generator.

- FL discrete (prefilter; burst / DMA): RMS vs design DC 0.51 / 0.60, generator 0.83 / 0.83, variac 0.66 / 0.57 A; overshoot 15.5 / 20.5,
  33.4 / 33.3, 23.3 / 21.6 %; settling 33.6 / 45.1 ms, none, none / 52.9 ms. Against 2026-12-09 (GSSAM): 2-6 points more overshoot. Not
  isolated: plant, IGBT delays, device drops and the point (32.5 -> 32.8 V) changed together.
- PI: 58-70 ms, overshoot <= 0.2 %; variac with burst 2.3 %, not settled. One noise seed.
- MF discrete: DC RMS 0.98 A (equal to #26), settles 70-78 ms; AC sources 49-89 % overshoot. MF F linear + variac still runs away (#81): closed, not to be
  fixed (user, 2026-12-18): a 2026-12-09 trial, never the default nor in the firmware; MF discrete (F constant) is the model-free law kept.
- PI sweep (`pi_design_sweep`, PWL, results/pi_sweep_20261218_113529): same choice, 180 Hz / -60 deg, PM 55 deg, Kp 8.94e-4, Ki 1.964.

Both codes (80 ms, closed from t = 0, reference 85 % of the open-loop current; PWL, GSSAM_expint, CasADi, SPS, Simscape; table on the control
page): open loop within 4e-7 A, also the Bidirectional on the switching plants (the 1 A gap of 2026-12-10 was the dead-time compensation);
PI mean within 0.05 A. FL with `mkf`, PWL, 0.3 s, mean 60-80 ms / 200-298 ms [A]:

| Converter (ref) | control_task | control_task, OpenLoopStart | firmware |
|---|---|---|---|
| Boost (7.73) | 7.79 / 7.73 | 7.52 / 7.74 | 7.50 / 7.74 |
| Buck (1.01) | 0.00 / 0.90 | 0.95 / 1.00 | 0.91 / 0.99 |
| Bidirectional (6.87) | 5.48 / 6.88 | 6.61 / 6.87 | 6.59 / 6.87 |

The difference is the start (#106), not the law. Without ADC noise the jump is still there (Bidirectional 16 A at 15-20 ms).

`runChecks`: 10/11 on 2026-12-18 after these runs; "All derived files in the project are up-to-date" failed and named no file: MATLAB's dependency
graph of the project was empty (`p.Dependencies`, 0 nodes), no file was out of date. `updateDependencies(p)` (30 s; 241 nodes) -> 11/11. The graph is not kept: a
new session has 0 nodes and fails again (`p.DependencyCacheFile` is empty), so run `updateDependencies(p)` before `runChecks` in the same session.
Why it passed without it until 2026-12-17 is not known.

Not rerun: the observer study, the load-ID page and the control page's step 4 table are from before 2026-12-15 (GSSAM plant, no IGBT delays).

## Model-free laws out of the control tests (user, 2026-12-18)

- `model_free_study.m` (new): runs `current_control_test` with its "ModelFree" list (MF F constant / linear / model, MF discrete, FL discrete as the
  reference; DMA, with and without the prefilter), results in `results/mf_*`. `current_control_test` keeps PI, FL, FL discrete (30 runs); the laws stay in the code.
- Study run: results/mf_..._20261218_145552. The runs shared with the morning's test have identical metrics.
- `ModelFreeF="Model"` had kept the model from before #73 (2026-12-15): no IGBT drop, no device resistances. First study run: 7 / 11 / 9 % overshoot (DC /
  generator / variac), not the FL's. Now it uses `duty_fb_lin`'s equations (`device_drops`): 30 / 41 / 32 % against the FL's 33 / 44 / 36 % (2026-12-09: 30 against 32 %, DC).
  Not explained: why the incomplete model overshoots less. The mode was then removed (user, 2026-12-18): with its own model it is the FL again.

## Algebraic estimator on the DMA block instead of the model Kalman (user, 2026-12-18)

y = a + b*t on each signal's 40 readings, value at the control instant (`ObserverMethod="BlockAlgebraic"`, the MKF not run), in `pi_study` and `fblin_study`
(results/pi_*_165521, fl_*_170527). First closed-loop look: 2026-12-08, *Burst vs DMA in closed loop*, same conclusion.
- PI: works, slower: RMS 1.15 / 1.04 / 1.11 A (DC / generator / variac; DMA + MKF 1.11 / 0.95 / 1.02), settling 78 / 78 / 75 ms (65 / 70 / 58).
- FL: 117 / 108 / 204 % overshoot (DMA + MKF 33 / 44 / 36). FL discrete: 90 / 81 / 267 % (20 / 33 / 22). Never settles, except the discrete with the variac (76 ms).
- Without ADC noise (DC): FL 55 %, FL discrete 52 %: noise is about half of it. Variac FL discrete without noise 307 %: the 360 Hz ripple, not the noise.
- The fit's value has 0.315 of one reading's noise (block mean 0.16, burst of 4 0.5), and no memory. 1 % of duty = V_HV*Ts/L ~ 6 A per hold (L 80 uH).
- Bias: line on a curved signal, +0.13 to +0.17 A without noise (a degree-2 fit removes it but has 0.46 of the noise; not run).
- The MKF's advantage here: its model is the plant's (nominal parameters, same noise level); with wrong parameters not compared.

## One study per control method (user, 2026-12-18)

- `pi_study.m`, `fblin_study.m`, `model_free_study.m`: `current_control_test` with the run list of one method (results/pi_*, fl_*, modelfree_*).
  `current_control_test` alone: the best variation of each method, PI (burst) and FL discrete (burst, prefilter), 6 runs: the control page's data.
- Best by the RMS vs design, mean of the sources (FL discrete: burst 0.669, DMA 0.666 A: a tie). PI: burst with the three sources (1.06 / 0.92 / 0.96 A). FL discrete: burst with DC (0.51 against 0.60 A) and the generator
  (0.833 / 0.835), DMA with the variac (0.57 against 0.66); burst kept, the firmware's sampling. FL discrete is not in the firmware (continuous, no prefilter).
- The page's method / sampling / "best of" switches removed; the variations' tables are in its steps 2 and 4.

## Figures on the standard plot functions (#69, user, 2026-12-18)
- `plot_signals` additions: "stairs" styles, keys "black" / "gray" / a number (fixed default colour), "mark" style, error bars (6th column).
  Old calls draw the same pixels (compared on one test figure).
- User's choices from samples: filters a row each, estimate and error over the whole run; rectifier ripple as a gray line; noise study
  error bars; control runs one image per ADC sampling; PI sweep as curves.
- Redrawn without changing a number: compare_filters (results/filters_20261218_183240), compare_dma_noise (dma_noise_20261218_183434),
  pi_design_sweep (pi_sweep_20261218_183801): csv files identical to the published ones; rectifier_average_model too (rectifier_20261218_184452).
- compare_filters / compare_dma_noise read the 2026-12-08 `data.mat`, whose `p` has no IGBT / diode drops (`p.VI`, added 2026-12-15): set to 0 for such
  files, as published. A new simulation uses the current values, so its numbers will differ.
- The variac's rectifier figure was titled "Generator" (title chosen by L_s > 0, true for the variac since its 30 uH): now by the source.
- The older `filters_{dc,generator,variac}_*` images (72, study of 2026-12-07) redrawn too: the estimates recomputed offline from the saved
  `data.mat` (filters_20261206_121040 1 kHz dc / variac, filters_20261207_{152234,154620,155158} 2 / 4 / 5 kHz, filters_gen_20261207_*) with the code of
  commit 2a528ea; every metric equals the published `metrics.csv` (1e-14). One-off script, not kept. Their error RMS includes the start-up.
- Left as they were: `filters_boost.png` / `filters_buck.png` (2026-12-01, filters_20261201_162218). From filters_20261201_155146/data.mat five of the
  six filters match the published metrics, the model-based Kalman does not (its code of that afternoon was never committed; commit b2ff667 with
  144 tunings: at best 13 % off on average), so a redraw would disagree with the page's table. Also left: the older test scripts that only
  open windows (`observers/`, `bench_tests/`, `generation_system/ice/`).
