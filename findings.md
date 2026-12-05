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
10. `diode.Vf` and the IGBT `R_on` have no datasheet data yet; all component tolerances are 0 except the
   inductor's.

### Simulation

11. **Start-up bump** (accepted for now): phases V and W miss the end of the period that began before t = 0
    (PWM blocks with `InitialDelay` output 0 before it). The fixes tried were exact but made Simscape
    15–80 % slower; the metric windows start after the bump.
13. **ode45 GSSAM** at order 3: V_LV ripple error 10.1 % against 7.7 % for the exact step (benchmark
    2026-12-02); at order 12 they agree (0.60 / 0.64 %). Probably its tolerance against the µV ripple;
    not verified. (At 0.4 / 0.6 it had risen to 0.72 % at order 12 after the sensor change.)
14. **Dead-time compensation** exists only in the simulation (sign of the averaged current). The firmware
    would need a ramp instead of the sign, a calibrated magnitude and the observer fed with the
    uncompensated duty. On hold until bench tests.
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

## Untested changes

Changes made for cases nobody runs yet: check them the first time the case is used.

- 2026-12-05, AC sources (Generator, Variac) on HV (`converter_params(..., HV="Generator")`): only a
  5 ms GSSAM_expint run and the loop checks (Simscape, SPS, GSSAM_expint). Not run: Simscape, SPS,
  CasADi plants; Variac on HV; closed loop. `p.rpm` / `p.variac_ratio` now from the source side's
  voltage (V_HV with the source on HV).
- 2026-12-05, `current_control_test.m`: only CasADi short runs tested. Not run: the control-page
  tests with `docs = true` (GSSAM_expint, figure names), Simscape / SPS (compact_result), "ModelFree".
- 2026-12-05, observer experiments read their data from `observers/observer_dataset.m` (Simscape Boost run,
  0.1 s, 101 samples at 1 kHz) and the component values from the dictionaries, the duty per sample. Tested: all
  12 scripts run to the end on one such run. Not checked: whether the estimates are sensible (the
  windows / gains were tuned for the old 3 s dataset and the old values); `Plant=` other than Simscape.

## control_task vs firmware (2026-12-05)

`control_task.m` now mirrors `Firmware/main` function by function; where they compute different things
(kept as they were, user's choice; marked "Firmware:" in the code):
- `duty_cascade`: gains constants in C (`Kp_I`, `Ti_I`), `ctrl.Kp_i` / `Ki_i` here; complementary mode
  `duty_top = u_I` in C, PI on the low IGBT here (`duty_top = 1 - u`).
- `duty_fb_lin`: same law, C gains as `Kp_I*(err + int/Ti_I)` constants.
- `plant_id_update`: C boost only (`1 - duty_bot`) and regresses on `x_dot_model` (residual zero); here
  any mode and load side, observer derivative.
- `load_id_update`: C load on HV only.
- Simulation only: modes chosen at run time, bumpless start (duties and integrator preloaded from `d_cmd`),
  dead-time compensation in `pwm_update_duty`, observers 1-4, model-free law.
- Not in the simulation: voltage loop / `model_IL_eq`, `model_derivatives`, `model_power`, telemetry.

## Technical Decisions

Decided conventions live in `CLAUDE.md`; decisions of each work item in `task_plan.md`.
