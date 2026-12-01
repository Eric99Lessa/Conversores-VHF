# To do

Pending work, updated 2026-12-01. Details of the GSSAM results: `Matlab/gssam/README.md`
and `Matlab/gssam/docs/index.html`.

## GSSAM: open problems

1. **Zero current is not modelled.** This is the main source of the averaged error after the duty step
   (IL ≈ 0.26 A RMS over the run at 0.383 → 0.617; 0.20 A at 0.4 → 0.6). Confirmed with R_load = 0.5 Ω: the valley stays above zero and the error
   falls ×17 in the buck and ×4.5 in the bidirectional mode. On hold while other solutions are considered.
   - Bidirectional: the dead time acts with the sign of the current at each edge and holds the valley near
     zero for ≈ 1.2 ms. Proposed fix: the effective duty and pulse start, A(d_eff, δ), plus the Controller's
     dead-time compensation for the GSSAM plants too (a convention change).
   - Buck: true DCM. Proposed fix: a third interval per period (second duty d₂ in the matrices).
   - Validity flag: warn when the reconstructed valley current reaches zero.
2. **Order choice.** Agree the threshold of `gssam_order_gain` (default 1 %-point of ripple error per second
   of execution): with it (duties 0.383 / 0.617, orders 1–45) buck / bidirectional suggest 15, the boost 33.
   Order 12 stays the working choice until then. Also: the buck / bidirectional V_LV floor (1.04 % / 0.46 %,
   ≈ 0.6 / 0.3 µV of 57 µV, from order 12 / 15) is not truncation; cause not verified. Timings to redo on a
   machine at full speed: bidirectional orders 21 and 30, buck 36 (noisy, see item 11).
3. **Bidirectional residual at R_load = 0.5 Ω** (0.046 A against 0.012 A in the buck). Probably dead time
   and its compensation; not verified.

## Placeholder parameters (bench or datasheet data needed)

4. `gate_driver.t_delay` = 50 ns is the Simscape block default: use the real driver's datasheet value.
5. `p.adc_noise_counts` = 3 is a guess: estimate it from bench data.
6. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

## Simulation

7. **Start-up bump** (accepted for now): phases V and W miss the end of the period that began before t = 0
   (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
   15–80 % slower; the metric windows start after the bump.
8. **Plant benchmark out of date** (`results/benchmarks/20261130_194623`, before the gate-driver delay).
   Rerun in a fresh MATLAB session, best of 3 per plant (timing is noisy on this machine), after item 11.
9. **ode45 GSSAM** V_LV ripple error rose after the sensor change (order 12: 0.64 → 0.72 %), probably its
   tolerance against the 74 µV ripple; not verified.
10. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.

11. **CPU held at 400 MHz on the charger** (since 2026-12-01 ≈ 09:10; 0 thermal-throttle events, normal on
    battery): the Dell adapter is not recognised (ID pin / cable / adapter). Every timing taken like this is ≈ 3×
    slow: check `grep MHz /proc/cpuinfo` under load before any timing study.

## Done

- 2026-12-01: diagrams of the accepted changes tidied (`PWM_Shifter` mask icon and description, the
  `gssam_ss` calls documented in the MATLAB Function blocks); the 20 open audit findings (all in
  `generation_system/models/simulacao_gerador.slx`: block names, a line crossing, the description) fixed;
  obsolete Simscape runs deleted from `Matlab/gssam/reference/`.
