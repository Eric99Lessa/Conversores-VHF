# To do

Pending work, updated 2026-12-01 (after `be4126a`). Details of the GSSAM results: `Matlab/gssam/README.md`
and `Matlab/gssam/docs/index.html`.

## GSSAM: open problems

1. **Zero current is not modelled.** This is the main source of the averaged error after the duty step
   (IL ≈ 0.20 A RMS over the run). Confirmed with R_load = 0.5 Ω: the valley stays above zero and the error
   falls ×17 in the buck and ×4.5 in the bidirectional mode. On hold while other solutions are considered.
   - Bidirectional: the dead time acts with the sign of the current at each edge and holds the valley near
     zero for ≈ 1.2 ms. Proposed fix: the effective duty and pulse start, A(d_eff, δ), plus the Controller's
     dead-time compensation for the GSSAM plants too (a convention change).
   - Buck: true DCM. Proposed fix: a third interval per period (second duty d₂ in the matrices).
   - Validity flag: warn when the reconstructed valley current reaches zero.
2. **Boost V_HV ripple converges slowly with the order.** Order 12: 1.50 %. Orders 15 / 18 / 21 gave
   1.65 / 1.47 / 1.18 %, measured before the gate-driver delay was in the GSSAM. The 18th–24th harmonics
   still carry ≈ 50 µV each. Open: is a higher order worth it for the boost, and why do these harmonics
   decay so slowly?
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
   Rerun in a fresh MATLAB session, best of 3 per plant (timing is noisy on this machine).
9. **ode45 GSSAM** V_LV ripple error rose after the sensor change (order 12: 0.64 → 0.72 %), probably its
   tolerance against the 74 µV ripple; not verified.
10. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.

## Model hygiene

11. **Tidy the diagrams** of the accepted changes (validate first, prettify after): `PWM_Shifter` (the
    `t_gate_delay` mask: icon, description) and the two MATLAB Function blocks that call `gssam_ss`;
    render a print of each and check it.
12. **20 open audit findings** from before (literals in `half_bridge_3ph`: C_HV v = 12, enable R_closed,
    L_tol). Fix each, or record it in `simulink_audit/accepted_findings.csv` with the user's agreement.

## Housekeeping

13. Delete the Simscape test runs from `Matlab/gssam/reference/` (24 V, R_load = 0.5 Ω, and the runs from
    before the delay, which no longer match any current `p`). The folder is git-ignored; this only frees disk.
