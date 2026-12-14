# GSSAM – Generalized State-Space Averaged Model

> Derivation of the GSSAM for each converter and comparison figures: [`docs/index.html`](docs/index.html) (open in a browser).

Derives the GSSAM of the interleaved converter for several harmonic
(approximation) orders and compares it with a switching Simscape simulation,
to find the order at which adding harmonics no longer improves the model.

**Run:** `run_gssam_study` (with `Conversores.prj` open). Edit `../common/converter_params.m` to change
the circuit or the test; edit at the top of the script `converter` (`"Boost"`, `"Buck"` or
`"Bidirectional"`: complementary gates, the current can reverse, no DCM), `lv_circuit` / `hv_circuit`
(the circuit on each side: the source side sets the power flow, see `../common/converter_mode.m`), `load_model`
(`"resistor"`: R_load inside A(d); `"current"`: R_load removed and the load current
measured in the switching model fed to the GSSAM as input), `orders` and `method`
(`"expint"` or `"ode45"`), `inductor_dict`. Each study is saved to
`results/studies/<config>/<yyyyMMdd_HHmmss>/` (`study.mat`, `metrics.csv` and the
figures), with `<config>` = `<run_name(p)>[_iload]_<inductor>_R<R_load>[_ode45]` (`run_name`: converter and side circuits),
e.g. `bidirectional_LV-resistor_HV-dc_iload_80uH_R1`; reruns of the same configuration sit side by side.
`replot_gssam_study("<config>/<date_time>")` redoes the figures of a saved study.
The test (`converter_params`): duty step at 20 ms, end at 0.1 s (80 µH / 0.1 Ω inductor:
resonance ~280 Hz, settled ~10 ms after the step).

## Latest results

80 µH / 0.1 Ω inductor, C = 12 mF, R_load = 1 Ω, measured load current as GSSAM input,
duty step 0.383 → 0.617, 0.1 s, `method = "expint"` (exact step T/3), device on-resistance included.
Studies of 2026-12-02 with `interleaved_3ph_converter`, orders 0–45 (0, 1 and every multiple of 3;
`results/studies/boost_LV-dc_HV-resistor_iload_80uH_R1/20261202_194415`, `buck_LV-resistor_HV-dc_iload_80uH_R1/20261202_194507`,
`bidirectional_LV-resistor_HV-dc_iload_80uH_R1/20261202_194816`; figures in `docs/img` from them), with ripple errors
identical to the deleted studies of 2026-12-01. Gate-driver
delay in every plant (`p.t_gate_delay` = 50 ns, see below), `p.ic_order = 12`.
Bidirectional: IGBT + diode legs, GSSAM by the low IGBT (`switch_mode = 1`), dead time (2 µs)
compensated in the simulated controller (see *Simulink models used*). The study case is the
**Bidirectional with the source on HV**. The Bidirectional with the source on LV (the firmware's
`PWM_MODE_COMPLEMENTARY`; GSSAM = the boost's, `switch_mode = 0`, u = low IGBT) was added on 2026-12-02. In CCM its current is positive at both dead intervals, so
the compensated low pulse comes `t_dead` late (the compensation fixes the width, not the position):
the GSSAM pulses start `p.t_dead_shift` (= `t_dead`) later, CCM only (`docs/index.html`, step 1).
Study `results/studies/bidirectional_LV-dc_HV-resistor_iload_80uH_R1/20261202_221939`: the boost's ripple errors at every
order (order 12: 2.09 % / 0.26 %; without the shift ≈ 28 % / 8 % from order 3), suggested order 36.

Duties (since 2026-12-01): the amplitude of harmonic n of the switching function goes with
sin(nπd). With the previous 0.4 / 0.6 it is zero at every multiple of 5, so the load-side voltage
(multiples of 3 only) had no 15th, 30th or 45th harmonic and the boost gained nothing at 12 → 15,
27 → 30, 42 → 45. 0.383 / 0.617 (≈ 1 − 1/φ, 1/φ) keep |sin(nπd)| ≥ 0.066 up to n = 45 (≥ 0.135 on
the multiples of 3); the weakest are n = 13 and 34. The studies at 0.4 / 0.6 (`20261201_01*`,
orders 1–24) gave at order 12 0.53 / 0.96 / 1.50 % (V) and 0.27 % (IL).

Final steady-state ripple error (RMS, % of the switching ripple):

| Order | States | Bidirectional (source on HV) V_LV | Buck V_LV | Boost V_HV | IL (all three) |
|---:|---:|---:|---:|---:|---:|
| 0 | 4 | 33.2 % | 33.6 % | 29.1 % | 28.9 % |
| 1 | 12 | 33.2 % | 33.6 % | 29.1 % | 5.73 % |
| 3 | 28 | 7.66 % | 7.46 % | 13.6 % | 2.17 % |
| 6 | 52 | 2.76 % | 2.67 % | 7.35 % | 0.76 % |
| 9 | 76 | 1.16 % | 1.37 % | 3.95 % | 0.40 % |
| **12** | 100 | **0.64 %** | **1.09 %** | **2.08 %** | **0.26 %** |
| 15 | 124 | 0.50 % | 1.08 % | 1.32 % | 0.20 % |
| 18 | 148 | 0.48 % | 1.09 % | 1.22 % | 0.16 % |
| 24 | 196 | 0.48 % | 1.07 % | 1.09 % | 0.10 % |
| 30 | 244 | 0.47 % | 1.05 % | 0.67 % | 0.072 % |
| 36 | 292 | 0.46 % | 1.04 % | 0.47 % | 0.056 % |
| 45 | 364 | 0.46 % | 1.04 % | 0.42 % | 0.041 % |

Switching ripple: IL 3.8 A p-p (boost), 1.9 A (buck, Bidirectional (source on HV)); V_HV 3.8 mV (boost), V_LV
57–59 µV (buck, Bidirectional (source on HV)). No limit of machine precision up to order 45 (the errors still fall
or stay flat; nothing grows).

Truncation is not a boost-only problem: IL converges the same slowly in all three (0.26 % at 12,
0.10 % at 24, 0.041 % at 45; its triangle has every harmonic). The load-side voltage ripple has only
multiples of 3·f_sw (the three phases cancel the rest), so it gains only at orders 3k:
- boost V_HV (diode current pulses, a sawtooth) falls until about order 36 and then stays at
  0.42–0.47 %;
- buck and Bidirectional (source on HV) V_LV stop at a floor from order 12 / 15 (1.04 % and 0.46 %, ≈ 0.6 / 0.3 µV
  of the 57 µV ripple): not truncation (no order changes it); cause not verified.

Execution of one GSSAM run (0.1 s; 2026-12-02 reruns): 0.03–0.06 s at order 1, 0.06–0.11 s at order 12
(boost 0.055 s, buck 0.102 s, Bidirectional (source on HV) 0.111 s); 0.94–0.96 s at order 45 in the 2026-12-01
studies, which ran ≈ 1.6–2× slower at the same orders. These times are the mean of 10 extra runs
per order made only to time it (`simulate_converter` `TimingRuns`); since the order choice uses the
operation count, `run_gssam_study` runs each order once (`timing_runs = 0`) and its time figures
show that single run (with its first-call costs: up to 3 s instead of 0.2 s at the first run of a
session). Compile: ≈ 100–130 s at the first run of a session, then 2–36 s; Fast Restart
does not shorten it further, accelerator mode gains less than the noise. The DC (averaged) values
are the same at every order.

Timing caveat (2026-12-01): from about 09:10 the laptop's firmware held the CPU at 400 MHz on the
charger (Dell adapter not recognised; on battery it runs normally), so runs became ≈ 3× slower. The
2026-12-01 studies ran before that; a few timings in them are noisy and were not redone
(Bidirectional (source on HV) 21: 0.39 ± 0.07 s, 30: 0.62 ± 0.17 s; buck 36: 0.62 ± 0.13 s). The 2026-12-02
reruns ran on battery, with the cores at 1.6–2.2 GHz. Since 2026-12-02 the order choice uses the
operation count, not the time, so timing noise no longer affects it.

Choice of the order (`gssam_ops`, `gssam_order_gain`, figure `order_choice.png`, table
`order_gain.csv` in each study; since 2026-12-02): the gain of each step is −Δ(final ripple error) /
Δ(operations) [percentage points per Gflop]. The cost is the number of floating-point operations of
the run, the same on any machine, instead of the measured execution time (which changed ≈ 2× between
two sessions on the same PC). `gssam_ops` counts the block Exact step:
- every step (h = T/3; 6000 in the 0.1 s study): x = Φx + G0·u + G1·Δu, 2n² + 12n flop;
- every matrix update (a phase latching a new duty: 3 per duty value, 6 in the study): one `expm`
  of the (n + 6)×(n + 6) Van Loan matrix, counted as MATLAB's (scaling and squaring, Padé degree
  by the 1-norm): 3 squarings at order 12, 5 at 45. At high orders these few updates cost more
  than all the steps (order 45: 11.2 against 1.6 Gflop); in closed loop, where the duty changes at
  every control update, they dominate.

Not counted: `gssam_matrices` and the per-step Simulink overhead, the same at every order. On this
PC the measured execution follows the count: 135 ms + 0.052 ms/Mflop (≈ 19 Gflop/s, R² 0.99,
boost orders 15–45 in one session). Two figures, all lines with one marker per order: `order_cost.png`,
the cost of one run per order (total, steps, matrix updates; the updates dominate from order 12),
and `order_choice.png`, the error against the cost and the gain of each step against the
threshold. Order 0 (the averaged model, no ripple: its error is the switching ripple itself,
≈ 29 % of its peak-to-peak for a triangle) is included as the starting point. Suggested order: the
highest whose step still gains at least `order_gain_min` (`run_gssam_study`, default 0.05 %-point
per Gflop, about the earlier 1 %-point per second at this PC's speed), per signal, and the larger of
V and IL:

| | V | IL | Suggested |
|---|---:|---:|---:|
| Boost | 36 | 24 | 36 |
| Buck | 15 | 24 | 24 |
| Bidirectional (source on HV) | 15 | 24 | 24 |

Studies of 2026-12-02, orders 0–45 (`results/studies/boost_LV-dc_HV-resistor_iload_80uH_R1/20261202_194415`, `buck_LV-resistor_HV-dc_iload_80uH_R1/20261202_194507`,
`bidirectional_LV-resistor_HV-dc_iload_80uH_R1/20261202_194816`; errors identical to the 2026-12-01 studies). The
buck and Bidirectional (source on HV) V_LV reach their floor (1.04 % / 0.46 %) at 15, so IL decides; the boost V_HV
keeps gaining to 36. With the earlier time-based criterion (2026-12-01) the suggestions were boost
33, buck 15, Bidirectional (source on HV) 15. The gains are per Gflop of the study's
run (0.1 s, one duty step): a longer run, or more duty updates, costs more per order, so the same
threshold means less. Order 12 stays the working choice until the threshold is agreed.

DC error (RMS over the whole run): IL 0.26 A, V_LV 48 mV (buck and Bidirectional (source on HV)), against 0.20 A /
37 mV at 0.4 / 0.6; boost IL 9 mA, V_HV 1.5 mV. The 30× gap between buck and boost is not a parameter
error in the buck equations (which the Bidirectional (source on HV) shares). DC error of the averaged values, order
12, RMS per window:

| Window | Boost V / IL | Buck V / IL | Bidirectional (source on HV) V / IL |
|---|---:|---:|---:|
| Before the step (5–20 ms) | 0.28 mV / 1.6 mA | 0.12 mV / 1.1 mA | 0.76 mV / 6.6 mA |
| After the step (21–40 ms) | 0.38 mV / 1.4 mA | **109 mV / 0.59 A** | **109 mV / 0.59 A** |
| Final (60–100 ms) | 0.36 mV / 1.4 mA | 0.3 µV / 5 µA | 0.3 µV / 4 µA |

A wrong parameter (R_L, R_closed / R_open, `p.VD`, dead time or its compensation, gate-driver delay,
source voltage) would leave a constant offset in steady state; the buck's final offset is 1000× smaller
than the boost's, so its static model is right. All of the buck / Bidirectional (source on HV) error is in the 20 ms
after the step, where the current reaches zero: average IL per phase 2.3 A against a 1.9 A p-p ripple
(boost: 21.7 A against 3.8 A), and the averaged current oscillates after the step. Lowest instantaneous
IL after the step: 0 A in the buck (the diode blocks: DCM, the switching average stays near 0.8 A),
−0.16 A in the Bidirectional (source on HV) (the dead time acts with the current sign), +7.95 A in the boost. The
GSSAM, a continuous-conduction model, keeps swinging (to −1.2 A); the curves match until the valley
reaches zero and rejoin once the oscillation decays (≈ 30 ms). The gap comes from the operating point
(phase current small against the ripple), not from the model of each converter: a boost at light load
would show the same. Confirmed at 0.4 / 0.6 with R_load = 0.5 Ω (valley above zero): the buck error
fell ×17. See *zero current* and the DCM study in `task_plan.md` (#1, #2).

The boost's own small steady offset (0.36 mV, 1.4 mA, before and after the step) is the one that could
come from a parameter, e.g. the diode in its conduction path (`p.VD`, `R_open`) or the gate-driver delay
on the diode interval; 0.001 % of V_HV, not investigated.

Ripple error right after the step (order 12): V_LV 2.99 % (Bidirectional (source on HV)), 2.73 % (buck), V_HV
1.44 % (boost); IL 0.26 / 0.26 / 0.18 %. Until 2026-12-01 the buck step window read ≈ 195 %: the GSSAM's
ripple was y − y_dc while the switching one is y − (period average centred on t). While y curves
(V_LV right after the step) the two differ by ≈ 0.14 mV, booked as ripple error and divided by
the 74 µV final ripple. `compare_gssam` now uses the centred period average on both sides.

Gate-driver delay (2026-12-01): the Simscape waveforms lagged the GSSAM (and SPS) by 50 ns at
every harmonic and every order, the propagation delay of the Simscape Gate Driver (`tHigh = tLow
= 50 ns`, the block default; a pure delay, duty unchanged). It is now a component value,
`gate_driver.t_delay` (`components/gate_driver.sldd`, 50 ns until the real driver's value is
known), used by every plant: the Simscape Gate Driver blocks, the SPS MCPWM (`PWM_Shifter` mask
`t_gate_delay`: exact PWM edges; a Transport Delay on the gates lands on the next solver step,
≈ 1 µs late) and the GSSAM (each pulse starts at t_i + `p.t_gate_delay` in `gssam_matrices`).
Remaining offset GSSAM – Simscape: < 0.4 ns. Order 12 errors fell from 0.70 / 1.01 / 1.65 % (V) and
0.34 % (IL) to 0.53 / 0.96 / 1.50 % and 0.27 % (duties 0.4 / 0.6). The Simscape runs changed by < 1 mA (their initial
state comes from the GSSAM, now with the delay).

Device on-resistance in the GSSAM (`p.R_closed`, `p.R_open`, order 12, DC error of the load-side bus voltage; studies of
2026-11-25):

| | Sync buck (previous MOSFET model) | Buck | Boost |
|---|---:|---:|---:|
| Before the step, without → with | 0.155 → 0.000 mV | 0.140 → 0.0004 mV | 1.63 → 0.0002 mV |
| Around the step, without → with | 0.32 → 0.17 mV | 0.32 → 0.18 mV | 1.79 → 0.17 mV |
| Whole run, without → with | 1.19 → 1.15 mV | 36.6 → 36.6 mV | 4.95 → 1.52 mV |

The ripple errors are unchanged by it. The remaining whole-run error comes from the
transient: after the step the switching model's valley current reaches zero (buck: DCM, current
clamped by the diode; Bidirectional (source on HV): the dead time then acts with the sign of the current at each
edge, holding the valley near zero for ≈ 1.2 ms), which the CCM GSSAM without dead time does not
model. Confirmed on 2026-11-30: at 24 V nothing changes relatively (current and ripple both
double); with R_load = 0.5 Ω (valley above zero) the whole-run IL error falls from 0.203 to
0.012 A (buck) and from 0.208 to 0.046 A (Bidirectional (source on HV)).

Open points: the GSSAM does not model zero current (DCM in the buck, dead time in the
Bidirectional), see above; `gate_driver.t_delay` = 50 ns is the Simscape block default,
not the real driver's value; the boost V_HV ripple converges slowly with the order.

### Plant benchmark (2026-12-13, `benchmark_plants.m`)

Run time (compile / execution) and accuracy against Simscape of every Plant variant of
`interleaved_3ph_converter` on the study case (Bidirectional with the source on HV, 80 µH, measured load current,
duty step 0.383 → 0.617), 0.1 s simulated, in one MATLAB session on battery
(`results/benchmarks/20261213_231643`). The DCM plants (PWL, GSSAM_DCM; `dcm/`) get the measured load
current too. Simscape and SPS are their saved runs (`run_cache`; Simscape from 2026-12-09), so their
times are those runs'; the other compiles are a warm session: compare the execution. The CasADi plant
of `simulate_converter` is left out on purpose: it is the averaged model (order 0), with no switching
ripple, and the benchmark compares the plants' ripple. Errors against Simscape, as in `compare_gssam`:
DC error RMS over the whole run, ripple error RMS in the final window (% of the ripple peak-to-peak).

| Plant | States | Compile [s] | Execution [s] | Total [s] | DC err IL [A] | DC err V_LV [mV] | Ripple err IL [%] | Ripple err V_LV [%] |
|---|---|---|---|---|---|---|---|---|
| Simscape (reference, saved run) | – | 12.8 | 35.4 | 48.4 | – | – | – | – |
| SPS (saved run) | – | 101.3 | 11.3 | 113.9 | 0.039 | 6.3 | 0.00003 | 0.040 |
| PWL (exact switched, DCM) | – | 1.0 | 0.63 | 2.4 | 0.046 | 6.8 | 0.37 | 1.58 |
| GSSAM ode45, order 3 | 28 | 1.7 | 2.14 | 4.4 | 0.261 | 47.9 | 2.17 | 7.71 |
| GSSAM ode45, order 12 | 100 | 1.3 | 9.66 | 11.4 | 0.261 | 47.9 | 0.27 | 0.58 |
| GSSAM exact step, order 3 | 28 | 1.0 | 0.42 | 1.8 | 0.261 | 47.6 | 2.17 | 7.66 |
| GSSAM exact step, order 12 | 100 | 1.0 | 0.47 | 1.8 | 0.261 | 47.6 | 0.26 | 0.64 |
| GSSAM_DCM, order 12, "edge" | 100 | 1.2 | 0.73 | 2.4 | 0.054 | 7.8 | 0.39 | 1.59 |

The DCM plants' DC error is 5x smaller (they model the dead time and the zero-current intervals);
their ripple error is larger than the GSSAM's order 12, cause not checked. 2026-12-13 fix:
`tools/gssam_windows` logs one period (was T/2) before each window: the exact step's logger can
start one step late, which left the final window's first T/3 without its centred average
(ripple error 1e5 % in the first run of the day).

- Execution: SPS 3.1× faster than Simscape, GSSAM exact step order 12 75×, PWL 56×, GSSAM_DCM 48×,
  ode45 order 12 3.7× (2026-12-02, CPU at full speed: SPS 2.3×, exact step order 12 ≈ 210×; the
  exact step took 0.10 s then, 0.47 s now on battery with the current Controller).
- SPS now matches Simscape's ripple almost exactly (0.04 % on V_LV): since 2026-12-01 both have the
  gate-driver delay. Its DC error (39 mA, 6.3 mV) comes from the device details (snubbers, gate model).
- The GSSAM's DC error (0.26 A, 48 mV) is the same at every order and with both solvers: the
  averaged model itself (the valley current reaching zero after the step, see *Latest results*).
- ode45 against the exact step: the same at order 12 (V_LV 0.60 % / 0.64 %), worse at order 3
  (10.1 % / 7.7 %), and 100× slower.

## Files

| File | What it does |
|---|---|
| `run_gssam_study.m` | Entry point: build → simulate → compare → plot → save to `results/` |
| `../common/converter_params.m` | Converter and test parameters of the whole project (every plant of `simulate_converter`, control, components); `converter_params("Buck")` for the buck. Component values are read from the component data dictionaries (`Inductor="inductor_80uH"`, ...). Bus quantities by side: source voltage `p.V_LV` (boost) or `p.V_HV` (buck / Bidirectional (source on HV)), capacitances `p.C_LV`, `p.C_HV` |
| `../common/source_voltage.m`, `../common/load_capacitance.m` | Source-side bus voltage (GSSAM input) and load-side bus capacitance (GSSAM state) of `p`, from `../common/bus_sides.m` |
| `symbolic/interleavedConverterModel.m` | Symbolic GSSAM: Fourier coefficients of each inductor current and of the load-side bus voltage as states. Bus voltages and capacitances named by side (`V_LV`, `V_HV`, `C_LV`, `C_HV`; `../common/bus_sides.m`: boost source LV / load HV, buck the reverse). Also used by `../control_design` (order 0) |
| `symbolic/approxPWM.m` | Truncated Fourier series of the phase-shifted PWM signals |
| `symbolic/approxSystemFourier.m` | Harmonic balance: projects the equations on the truncated basis |
| `symbolic/plot_comp_approx.m` | Plots PWM vs its Fourier approximation (`approxPWM(..., true)`) |
| `symbolic/build_symbolic_gssam.m` | Derives one order symbolically and writes `[A, B] = gssam_ss(d, L, C, R_L, R_load, T, t_delay)` to `symbolic/generated/<circuit>/order_<n>/` (not tracked by git; minutes at order 10). No gate delay or device resistances. Only the reference `tools/test_gssam_matrices.m` checks `gssam_matrices` against: the simulations never use it |
| `gssam_leg.m` | The leg's connection and drive from `p` (`src_lv`, `i_dir`, `u_low`), used by `gssam_matrices` and the GSSAM blocks |
| `gssam_matrices.m` | `A(d), B(d)` built numerically (Toeplitz harmonic balance), any order/leg connection/phases, no symbolic derivation. Matches the symbolic model to rounding error (`tools/test_gssam_matrices.m`). Called directly by the GSSAM plant's MATLAB Function blocks (extrinsic, with `gssam_p`: numeric fields, `order`, `boost`, `C`) and `simulate_converter` |
| `tools/test_gssam_matrices.m` | Validates `gssam_matrices` against the symbolic `gssam_ss` files (`build_symbolic_gssam`, order 1 built if missing) and `interleavedConverterModel` |
| `../simulink/simulate_converter.m` | The one run function of `../simulink/interleaved_3ph_converter.slx`, every plant: `Plant="Simscape"`, `"SPS"`, `"GSSAM"` (ode45) or `"GSSAM_expint"` (the default; exact step; rebuilds the exact waveforms between steps inside the comparison windows), `Order=` for the GSSAM (default 12), in the mode of `p` (workspace `converter`), starting in periodic steady state (switching plants: the GSSAM waveforms at t = 0). It sets the workspace `plant`, `converter`, `ctrl`, `t_dead` (0 for a GSSAM plant: no dead-time compensation), `T_pwm`, `duty_profile` (the duty command, block *Duty*, From Workspace held between points: `p.duty_profile = struct('t', t, 'd', d)` if `p` has it (`../common/duty_profiles.m`; the study's `duty_profiles(p, "step")`), else `p.d0` held; block *IL_ref*: the closed-loop reference `ctrl.IL_ref_profile`), the initial values `IL0`, `V_LV0`, `V_HV0`, nominal components, and for the GSSAM `gssam_p`, `x0`, `I_load_ts`, `log_windows`. `Controller=`, `LoadCurrent=` (GSSAM), `SimulationInputOnly=true` (the set-up `Simulink.SimulationInput`, for the audit's algebraic-loop check), `TimingRuns=N` (reruns it N times only to time the execution) |
| `benchmark_plants.m` | Run time (compile / execution) and accuracy against Simscape of every Plant variant of the Simulink model (Simscape, SPS, PWL, GSSAM ode45 and exact step, GSSAM_DCM; not the CasADi plant: averaged, no ripple to compare; orders 3 and 12) on the study case; saves `results/benchmarks/<date_time>/` |
| `tools/switching_reference.m` | Switching result for the study: `simulate_converter(p, Plant="Simscape")`, which loads a saved run with the same key from `Matlab/reference_runs/` (`simulink/run_cache.m`; `Force=true` reruns); `sw.reference` names it |
| `tools/gssam_windows.m` | Comparison windows (initial, step, final), figure windows and the dense-logging windows of the GSSAM plant |
| `tools/compare_gssam.m` | Error metrics per order (table; execution time = mean of the timing runs, with its std); the voltage metrics (`*_V`) are of the load-side bus, named in `UserData.V_side` |
| `tools/gssam_ops.m` | Floating-point operations of each exact-step run (steps and matrix updates): the machine-independent cost of an order |
| `tools/gssam_order_gain.m` | Choice of the order: gain of each step, −Δ(ripple error)/Δ(operations, `gssam_ops`), and the suggested order for a threshold |
| `tools/plot_gssam_comparison.m` | Comparison figures: averages, the load-side bus voltage (`V_LV` / `V_HV`) and IL1 over one PWM period (steady state and duty step), ripple/DC error versus order, time per run (total and by part: execution / compile / others) |
| `results/studies/` | One folder per study (see above) – not tracked by git |
| `results/runs/` | Each GSSAM run, saved as soon as it finishes (`tools/saved_runs.m`); `run_gssam_study` reuses a saved order with the same parameters (`reuse_runs`) |

Results are named by bus side: `res.V_LV`, `res.V_HV` (switching and GSSAM; in the GSSAM the
source side is constant), `res.win.V_LV/V_HV`, `res.V_LV_avg/V_HV_avg`. Runs saved in `results/runs/`
before 2026-11-29 have `p.Vin`, `p.C` and `res.Vout`: they no longer match `p` and
are simulated again.

## Simulink models used

All in `../simulink/`: the test model `interleaved_3ph_converter.slx` and the subsystems its
Simscape plant uses: `half_bridge_3ph.slx` (power stage), `PWM_Shifter.slx` (phase-shifted PWM);
`sensor_noise.slx` (RC filter + ADC noise) for every plant.

- `interleaved_3ph_converter.slx` – one model for every plant and mode: duty / current reference →
  *Controller* → *Plant* → bus `meas` → *Logging*, and *Plant* → bus `meas_sensor` → *Sensors*
  feeding the bus `adc` back to the Controller (`meas_sensor` = `meas` in every plant since
  2026-12-08; see *GSSAM meas* below). *Plant* is a variant subsystem chosen by the workspace string `plant` (at update
  diagram); its input is the `duty` bus (`D_bot`, `D_top`), its output the `meas` bus (`LV`, `HV`,
  `IL`, `I_LV`, `I_HV`, conventions of `half_bridge_3ph`):
  - `"Simscape"` (`simulate_converter(p, Plant="Simscape")`): MCPWM + LV / HV side + `half_bridge_3ph` (below).
  - `"SPS"` (`simulate_converter(p, Plant="SPS")`): the same switching model with Specialized Power
    Systems blocks (powerlib): the same MCPWM, and per converter (variant) the DC source and the load
    resistor around `half_bridge_3ph_sps.slx` (same interface, parameters and conventions as
    `half_bridge_3ph`; powergui Continuous, same solver). Differences needed by SPS: resistive
    snubbers of 100 kΩ on every IGBT and diode, `p.sps_R_source` = 1 µΩ in series with the ideal
    source (SPS rejects a source directly across the bus capacitor), no per-phase enable switch, and
    the run starts at `t = p.T_ctrl` (the start is periodic; at t = 0 the SPS switch logic places an
    event ~1e-30 s later, which the PWM blocks' phase delays reject). 6 ms against Simscape: boost IL
    within 0.6 A (ripple 30 A p-p), V_HV within 14 mV; Bidirectional (source on HV) IL within 1.9 A, V_LV 57 mV.
    Timing and accuracy of every plant: `benchmark_plants.m`.
  - `"GSSAM"` / `"GSSAM_expint"` (`simulate_converter(p, Plant=..., Order=N)`): the GSSAM of the
    given order (`gssam_p.order`). Same Controller, Sensors and Logging as the switching
    runs; the Controller's dead-time compensation is off (`t_dead = 0`: the GSSAM has no dead time).
    The solver is set per run: ode45 (`"GSSAM"`) or fixed-step discrete with step `h` (`"GSSAM_expint"`:
    the Controller and the Sensors are discrete, so the whole model is).
- GSSAM plant, left to right: *Duty of u* takes the duty of the GSSAM switching function u from
  the gate duties (`D_bot` in Boost and Bidirectional, u = low IGBT; `D_top` in Buck).
  *Per-phase PWM latch*: phase i takes a new duty `(i-1)*T/3` after the update (discrete delays at
  `gssam_p.T_phase = T/3`), i.e. at the start of its own PWM period, as the switching model and
  the MCPWM do; a duty change never alters a pulse already on. The latched duty `d` and the inputs
  `u = [V_src; VD; I_load]` (`gssam_p.u_src` constant, `I_load` from the timeseries `I_load_ts`:
  zero with a resistor load, the measured load current with `LoadCurrent`) travel on the bus
  `inputs`. *State update* (variant on `plant`) integrates `x_dot = A(d) x + B(d) u` from `x0`:
  - *ode45*: *GSSAM matrices* calls `gssam_matrices` (as MATLAB code, any order) when the
    latched duty changes; *GSSAM dynamics* + Integrator.
  - *Exact step*: exact discrete step (exponential integrator), fixed step `h = T/p.expint_spp`
    = T/3 (a multiple of 3, so each phase's duty latch falls on a step; 3 is the least). The
    solver's base step is the sensors' `p.T_sensor` = T/30 (a multiple of h: `p.sensor_spp` a
    multiple of `p.expint_spp`); the state update keeps its own step h: `x[k+1] = Phi x[k] + G0 u[k] + G1 (u[k] - u[k-1])`, with `Phi = expm(A h)` and
    `G0`, `G1` (input held / ramping over the step) from one `expm` of an augmented matrix (Van
    Loan), recomputed only when the latched duty changes. With `u` constant it is exact (1e-11
    against the closed-form solution), whatever `h`; `h` only sets how often outputs are produced
    (and how often the measured load current, ramped linearly over a step, is updated). T/3 against
    T/30 (study case, orders 3 and 12, 2026-11-30): same errors against Simscape, waveforms within
    0.14 mA / 14 µV in the windows, execution 7× shorter (order 12, 0.1 s: 0.12 s against 0.79 s).
    Inside the comparison windows it saves `[x; d; u; du]` at every step (`expint_win`), from which
    `simulate_converter` rebuilds the waveforms between steps exactly (`expint_dense_output`).
    Order 10, 1.5 s: about 5 s of execution at `T/30` (the step until 2026-11-30), against 135 s
    with ode45.

  *GSSAM outputs* gives `y = [IL_1..IL_n; V_load]` (load-side bus voltage) at every step
  (`y = C(t) x`, the sum of the harmonics) and `y_dc` (the DC states: averaged model), and saves
  only these, never the states: `y` every `p.log_decimation` = 1 steps over the whole run, `y_win`
  (same signal) at every step only inside the comparison windows (`gssam_windows.m`: initial
  steady state, after the duty update, final steady state), and `y_dc` every
  `p.log_decimation_dc` = 1 steps (with the exact step at T/3 that is 3 points per period; a
  decimation of 10 there shifted the DC error by ~1 %). Saving all the states: at order 10 the 84 states over ~10^6 steps
  took ~1 GB and crashed MATLAB. *GSSAM meas* turns `y` into the `meas` bus: source side its
  constant voltage, load side `V_load`; `IL` with the sign of `half_bridge_3ph` (buck states
  flipped); load-side current `I_load + V_load/R_load`; source-side current `-sum(IL)` in the boost
  (exact) and `-sum(d_top·IL)` in the buck / Bidirectional (source on HV) (its PWM-period average).
  `meas_sensor` is the same bus (since 2026-12-08; before, a second row built it from `y_dc`, the
  averaged outputs, filtered at T/3): the Sensors' RC filter sees the ripple of `y` at `p.T_sensor`
  = T/30, as with the switching plants (`y = C(t)x` is evaluated at every base step, with x held
  between the state updates). At T/3 the instantaneous ripple would alias into a constant offset
  (~0.1 A of IL, from the 3rd, 6th, 9th harmonics of the triangle); at T/30 the filter averages it
  as the analog RC does. The residual ripple that leaks through the real filter is left
  out of the GSSAM plants (it is much smaller). With a GSSAM plant the sensor filters start from the
  DC states (`simulate_converter`).
  Each run has a wall-time limit `p.max_run_time` (execution time: 120 s at order 1 to 1500 s at
  order 10, linear; Simulink `TimeOut`); the study skips a run that hits it.
  Checked against the former separate models `GSSAM_sim.slx` / `GSSAM_expint.slx` (6 ms, order 3,
  Boost, Buck, Bidirectional with the source on HV): exact step identical; ode45 within 2e-4 (relative, every-step log).
- `half_bridge_3ph.slx` (subsystem reference, masked) – the power stage of the hardware:
  three half-bridge legs of IGBTs with antiparallel diodes, phase inductors (`L`, `R_L`
  per phase), bus capacitors on both sides (`C = [C_LV C_HV]`, `ESR`), a per-phase
  enable switch (1 µΩ closed, from `n_phases`) and ideal measurements (`LV`, `HV`, `IL`
  from LV to the switch node, `I_LV`, `I_HV` out of each port). Gate inputs `PWM_bot`,
  `PWM_top`; the LV and HV buses are physical ports, so the same block is a boost
  (source on LV), a buck (source on HV) or Bidirectional (complementary gates).
  Devices come in one struct (`Devices`: IGBT `R_on`, `Vf`, `G_off`, `Vth`; diode
  `Vf_diode`, `R_diode`, `G_diode`). Measurement noise and
  the sensor RC filter are a separate block, `sensor_noise.slx`.
- Simscape plant and the parts every plant shares. The workspace strings `lv_side`, `hv_side`
  (`"Source"` | `"Load"`) and `gating` (`"Low"` | `"High"` | `"Complementary"`), set from `p`
  by `simulate_converter`, select at update diagram:
  - *LV side* / *HV side* (variant subsystems): DC source or load resistor (`p.R_load`).
    From `p.lv_circuit` / `p.hv_circuit` (the source side: LV for the Boost, HV for the Buck, either for the Bidirectional). The sources and the bus initial
    voltages use `V_LV0` / `V_HV0`, set by `simulate_converter` (source side: `p.V_LV` or `p.V_HV`;
    load side: the GSSAM steady state at t = 0).
  - *Controller* (atomic, `p.T_ctrl` = 1 kHz like the firmware): the MATLAB Function *Control logic*,
    written as the firmware control task, with the settings `ctrl` (`controller_settings`, set by
    `simulate_converter`; default open loop, used here; closed-loop current control:
    `../converter_control/current_control_test.m`, reference step block *IL_ref*). In open loop it
    decides which IGBT is driven, as the firmware `duty_open` (Boost: `D_bot = d`; Buck: `D_top = d`;
    Bidirectional: `D_top = d - sign(IL)*t_dead/T`, `D_bot = 1 - D_top`, dead-time compensation;
    duty clamped to [0, 0.9]). Output: bus `duty`.
  - *MCPWM* (variant subsystem on `gating`, one choice per firmware `PWM_MODE`): Low IGBTs
    (`PWM_MODE_BOOST`): PWM(`D_bot`) on the low gates, high gates off; High IGBTs (`PWM_MODE_BUCK`):
    PWM(`D_top`) on the high gates; Complementary: as the ESP32 MCPWM in
    `MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE` with the firmware writing `duty_bot = 1 - d` to output A:
    low IGBT = A with its rising edge delayed by `p.t_dead` (high on [t_dead, d_bot·T)), high IGBT =
    complement of A with its falling edge delayed by `p.t_dead` (high on [d_bot·T + t_dead, T)), 2 µs
    = firmware `PWM_DEADTIME_RED/FED = 20`. So the low pulse starts each period (the GSSAM puts the
    high pulse first: same averages, waveforms shifted by d_bot·T within the period). Every edge is a PWM-block event (an
    earlier Transport Delay version made the solver crawl). Without dead time the gate drivers
    overlap for ~4 ns at each commutation (shoot-through).
  - *Logging*: both bus voltages `V_LV`, `V_HV`; I_load and IL on the load side (Boost: HV, IL as
    measured; source on HV (Buck, Bidirectional): LV, IL toward the load; source on LV: HV).
  The bridge outputs go to the bus `meas`: ideal and continuous for *Logging* (ripple), and
  through *Sensors* (`sensor_noise`: RC at `p.f_sensor` = 1 kHz, discrete, exact for its input held over
  `p.T_sensor = T/p.sensor_spp` = T/30 (much shorter than the PWM period, so it averages the ripple as the
  analog filter; sampled at `p.T_ctrl` it would alias it; the GSSAM plants feed it the averaged
  signals at T/3, see *GSSAM meas*), then the ADC noise
  sampled at `p.T_ctrl`, variance `p.var_*/p.adc_samples` (the firmware averages
  `ADC_SAMPLES_PER_CH` = 4 readings; one reading: `p.adc_noise_counts` = 12 counts (2026-12-03, was 3), a
  placeholder, times the `calibration.h` slope), then a ZOH at `p.T_ctrl` as the ADC) to the
  *Controller*. The RC has no direct feedthrough (initial
  output from parameters, not from its input), which is what breaks the algebraic loop
  measurement → Controller → MCPWM → bridge; with a direct-feedthrough path the solver
  iterated the Simscape network at every step (~40× slower).
  Checked against the previous separate boost / buck models (5 ms): IL within 3e-5 A (boost) and
  1e-5 A (buck), same means. Execution for 5 ms: boost 0.56–0.70 s, buck 0.72–0.84 s (previous
  models 0.7 s), Bidirectional (source on HV) 1.1–1.3 s (the dead time adds two diode commutations per phase
  and period; the previous Bidirectional (source on HV)l had no dead time and shorted each leg briefly at
  every commutation).
- Bidirectional with IGBTs: an IGBT conducts only collector → emitter, so the current that
  flows "against" a switch always goes through its antiparallel diode, even with the gate
  on. While a phase current keeps its sign the circuit is the same as with one switch driven (same `VD`,
  `R_closed`, `R_open` in the GSSAM); complementary gates only let the current reverse
  (no DCM). When the ripple makes a phase current cross zero, the drop flips sign within the
  period, which the GSSAM (constant `VD` input) does not model. The diode drop is a fixed
  value (`diode.Vf = 0.8 V`) until IGBT datasheet data is available.
- One leg model (since 2026-12-02, `gssam_leg.m`): `gssam_matrices` no longer has per-converter rows;
  the leg is described by `src_lv` (source, a measured voltage, on LV: state V_HV; else state V_LV),
  `i_dir` (+1: current from LV to the switch node, -1: the reverse; picks the diode that conducts in
  CCM; current states i_dir*IL) and `u_low` (u, the MCPWM output A, drives the low IGBT, else the high
  one). Boost 1/+1/1, buck 0/-1/0, Bidirectional with the source on LV 1/+1/1, Bidirectional with the source on HV 0/-1/1. Matrices
  bit-identical to the former Boost/Buck x NO/NC rows; the order-12 runs of the four saved studies rerun
  identical. The firmware's three PWM modes are the three gatings of this leg.
- Bidirectional with the source on HV GSSAM: `converter_params("Bidirectional", LV="Resistor", HV="DC")` sets
  `p.switch_mode = 1` (NC), so the GSSAM switching function u is the low IGBT, whose pulse starts the
  period like the MCPWM output A; u has duty d (`p.d0` and the duty profile are the low IGBT's duty since 2026-12-03;
  d_top before). With the high IGBT as u the comparison
  was a pure time shift (IL ripple error 54.9 %).
- Dead time: in `interleaved_3ph_converter` (Simscape plant) the *Control logic* compensates it (simulation only, not in
  the firmware): `D_top = d - sign(IL)*t_dead/T`. In the dead time the diode set by the current
  sign conducts, so without it the high state is `t_dead` shorter (current toward LV) or longer
  (current into the leg): 0.04 of duty, ~0.5 V on V_LV. With it the effective duty is d and the
  GSSAM needs no dead-time model; it is not exact when a phase current crosses zero within a
  period (the undershoot after the step). Study 2026-11-29 at 0.4 / 0.6 (deleted on
  2026-12-02), order 12: IL ripple error 0.34 %, V_LV ripple 0.75 % (0.70 % on 2026-11-30, exact
  step T/3), DC error before the step 0.4 µV, whole run 37 mV (as the buck: same transient).
- Run cache: a GSSAM run fed with the measured load current depends on the switching run, not
  only on `p`, so it is saved and looked up with `p` plus `switching_reference` (the name of the
  switching run, `sw.reference`). After the switching model changes (`p` unchanged), run once with
  `rerun_switching = true`: the new switching run gets a new name and the GSSAM orders are
  simulated again for it.
- Device on-resistance in the GSSAM: `converter_params` sets `p.R_closed` / `p.R_open`, the
  on-resistance of the device that carries the phase current while the switch is closed
  (IGBT) / open (diode), from the component dictionaries.
  `simulate_converter` passes `[p.R_L, p.R_closed, p.R_open]` as the `R_L`
  argument of `gssam_matrices`, which uses R_L + R_closed / R_L + R_open in each state.
- The switching model logs the load current (`I_load`, `res.I_load` of
  `simulate_converter`), used by `load_model = "current"`.
- Switching-model solver: ode23t with `p.sw_rel_tol = 1e-8`, `p.sw_abs_tol = 1e-10`
  (set by `simulate_converter`). The load-side voltage ripple is ~1e-5 of the voltage, so the models' own
  RelTol 1e-4 gave a 60 kHz ripple 13 % low and 17° shifted from what their own
  inductor currents imply (I_C/(jωC)); with 1e-8 the difference is 0.6 % and 0°. Saved
  references made before (no `sw_rel_tol` in their `p`) are not reused.
- Devices are near-ideal (diode drop `VD`, on-resistance `R_on`, IGBT drop ≈ 0) so that any
  difference to the GSSAM comes from the approximation, not from device models.

## Component data dictionaries (`../components/`)

The component blocks of the switching models have no free numbers: each reads a
struct from a Simulink data dictionary, one dictionary per component
(`build_component_dictionaries.m` creates them):

| Dictionary | Entry | Used by |
|---|---|---|
| `inductor_80uH.sldd` | `inductor.L = 80 µH`, `inductor.R = 0.1 Ω` | Inductor blocks (`l`, `r`): GSSAM test inductor |
| `inductor_IT80_75.sldd` | Magmattec IT 80-75: `inductor.L = 80 µH ±10 %`, `inductor.R = 3.82 mΩ` (estimated, `components/estimation/`) | real inductor, not used by the GSSAM study |
| `capacitor.sldd` | `capacitor.C = 12 mF` | LV and HV bus capacitors (`p.C_LV`, `p.C_HV`) |
| `diode.sldd` | `diode.Vf`, `diode.R_on` | antiparallel diodes of `half_bridge_3ph` |
| `igbt.sldd` | `igbt.R_on` | IGBTs of `half_bridge_3ph` |
| `gate_driver.sldd` | `gate_driver.t_delay` = 50 ns (the Simscape block default, until the real driver's value is known) | Gate-driver propagation delay: Simscape Gate Driver blocks, SPS (`PWM_Shifter` mask `t_gate_delay`), GSSAM pulse start (`p.t_gate_delay`) |
| `mosfet.sldd` | `mosfet.R_ds`, `.Vth`, `.G_off`, `.body_Vf`, `.body_R_on` | not used by the GSSAM study since the switching models use IGBTs |

Every switching model is linked to `components.sldd`, which only references one
dictionary per component type. `converter_params(..., Inductor=..., Capacitor=..., Diode=...,
IGBT=...)` picks them by name, reads their values (`p.components`, and the
copies `p.L`, `p.R_L`, `p.C_LV`, `p.C_HV`, `p.VD`, `p.R_on` used by the GSSAM; the GSSAM uses the load-side capacitance, `load_capacitance(p)`) and
`simulate_converter` calls `use_components(p)` to make `components.sldd` reference
the same ones, so the GSSAM and the switching model always use the same values.
To add a variant, add a line to `build_component_dictionaries.m` and run it.
Every entry also has `tol` (relative tolerance per value, 0 where unknown). The switching
models compute each inductor / the capacitor as `nominal*(1 + tol*deviation)`, with the
per-phase `deviation` stored in `components.sldd` (`component_deviation("random")` for
Monte Carlo runs). The GSSAM always uses the nominal values: `converter_params` drops `tol`
and `simulate_converter` calls `component_deviation("nominal")` before each run.
`run_gssam_study` selects the inductor with `inductor_dict = ...`; the inductor is part of the study folder name.

## Notes

- The duty is updated at `p.f_ctrl` (1 kHz) in every model (zero-order hold).
  The steps of a profile (`../common/profile_steps.m`) are deliberately not on an update instant (T/2 after it).
- Measured (order 3): the ode45 GSSAM ≈ 12 s per simulated second.
  Accelerator / rapid accelerator gave no real gain.
- A discrete model (`GSSAM_sim_discrete.slx`, one exact step per duty update) was dropped
  (in git history before 2026-11-29): it needs constant source voltage and I_load and only gives the
  states at the update instants, so it can't be used inside a bigger model.
- Progress is printed in the Command Window: study stage, run number, and the
  simulated-time percentage of each simulation (every 10 %).
- Order 0 is the classic averaged model. Orders ≥ 1 add the cos/sin
  coefficients of each harmonic of the PWM frequency.
- With interleaving, the output-voltage ripple is at `n_phases × f_sw`, so it only
  appears in the GSSAM from order `n_phases` on.
- The harmonic states have poles at `±j·n·ω_sw` damped only by `R_L/L`; the
  solver therefore has to follow the PWM frequency (`MaxStep = T/10`).
- Also dropped (in git history): a lookup-table variant of `GSSAM_sim` (approximate, slow
  to compile) and the finished solver/mode tests (`test_sim_performance`,
  `gssam_exact_response`).
