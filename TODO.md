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
