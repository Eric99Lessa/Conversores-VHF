# To do

Pending work, updated 2026-12-01. Details of the GSSAM results: `Matlab/gssam/README.md`
and `Matlab/gssam/docs/index.html`. Test case since 2026-12-01: duty step 0.383 → 0.617 (was 0.4 → 0.6);
results marked "at 0.4 / 0.6" were not redone.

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
     instead of at each duty update: measure the execution time against the order choice.
   - Validation: the step window 21–40 ms (DC error now 109 mV / 0.59 A RMS), an R_load sweep from the
     continuous-conduction case (0.5 Ω) to deep DCM, and a light-load boost, which reaches DCM the same way.
   - Until then, the validity flag of item 1.
3. **Order choice: agree the threshold** of `gssam_order_gain` (default 1 %-point of ripple error per second
   of execution of a 0.1 s run). With it (orders 1–45) buck / bidirectional suggest 15, the boost 33. Order 12
   stays the working choice until then. To decide too: whether the threshold should scale with the simulated
   time (execution does, compile does not).
4. **Buck / bidirectional V_LV ripple floor**: 1.04 % / 0.46 % (≈ 0.6 / 0.3 µV of 57 µV) from order 12 / 15,
   unchanged up to 45: not truncation; cause not verified.
5. **Ripple error right after the step rose with the new duties** (order 12): buck V_LV 1.76 → 2.73 %,
   bidirectional 1.68 → 2.99 %, flat with the order (so not truncation). Probably the same zero-current
   transient (items 1, 2); not verified.
6. **Bidirectional residual at R_load = 0.5 Ω** (0.046 A against 0.012 A in the buck, at 0.4 / 0.6). Probably
   dead time and its compensation; not verified.
7. **Noisy timings in the order studies**: bidirectional orders 21 (0.39 ± 0.07 s) and 30 (0.62 ± 0.17 s),
   buck 36 (0.62 ± 0.13 s). No suggested order depends on them; retime them (`simulate_gssam(..., TimingRuns=10)`, saved
   to `results/runs`, then the study with `reuse_runs = true`) once the CPU runs at full speed (item 16).

## Placeholder parameters (bench or datasheet data needed)

8. `gate_driver.t_delay` = 50 ns is the Simscape block default: use the real driver's datasheet value.
9. `p.adc_noise_counts` = 3 is a guess: estimate it from bench data.
10. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

## Simulation

11. **Start-up bump** (accepted for now): phases V and W miss the end of the period that began before t = 0
    (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
    15–80 % slower; the metric windows start after the bump.
12. **Plant benchmark out of date** (`results/benchmarks/20261130_194623`: before the gate-driver delay and
    the new duties). Rerun in a fresh MATLAB session, best of 3 per plant, after item 16.
13. **ode45 GSSAM** V_LV ripple error rose after the sensor change (order 12: 0.64 → 0.72 %, at 0.4 / 0.6),
    probably its tolerance against the µV ripple; not verified.
14. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.
15. **Code cleanup** (Code Analyzer, pre-existing): `run_gssam_study` L154 / L162 "cannot be reached" (the
    `save_raw = false` branch), `plot_gssam_comparison` L79 preallocation.

## Machine

16. **CPU held at 400 MHz on the charger** (since 2026-12-01 ≈ 09:10; 0 thermal-throttle events; on battery
    1.6–2.2 GHz): the Dell adapter is not recognised (ID pin / cable / adapter). Every timing taken like this
    is ≈ 3× slow: check the core frequencies under load before any timing study (items 7, 12).

## Done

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
