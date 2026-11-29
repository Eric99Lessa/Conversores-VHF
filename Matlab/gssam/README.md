# GSSAM – Generalized State-Space Averaged Model

> Derivation of the GSSAM for each converter and comparison figures: [`docs/index.html`](docs/index.html) (open in a browser).

Derives the GSSAM of the interleaved converter for several harmonic
(approximation) orders and compares it with a switching Simscape simulation,
to find the order at which adding harmonics no longer improves the model.

**Run:** `run_gssam_study` (with `Conversores.prj` open). Edit `gssam_params.m` to change
the circuit or the test; edit at the top of the script `converter` (`"Boost"` or
`"Buck"`), `bidirectional` (complementary gates: the current can reverse, no DCM), `load_model`
(`"resistor"`: R_load inside A(d); `"current"`: R_load removed and the load current
measured in the switching model fed to the GSSAM as input), `orders` and `method`
(`"expint"` or `"ode45"`), `inductor_dict`. Each study is saved to
`results/studies/<config>/<yyyyMMdd_HHmmss>/` (`study.mat`, `metrics.csv` and the
figures), with `<config>` = `<converter>[_bidir][_iload]_<inductor>_R<R_load>[_ode45]`,
e.g. `buck_bidir_iload_80uH_R1`; reruns of the same configuration sit side by side.
`replot_gssam_study("<config>/<date_time>")` redoes the figures of a saved study.
The test (`gssam_params`): duty step at 20 ms, end at 0.1 s (80 µH / 0.1 Ω inductor:
resonance ~280 Hz, settled ~10 ms after the step).

## Latest results

80 µH / 0.1 Ω inductor, C = 12 mF, R_load = 1 Ω, measured load current as GSSAM input,
duty step 0.4 → 0.6, 0.1 s, `method = "expint"`, device on-resistance included. Studies of
2026-11-29 with `interleaved_switching` (`results/studies/buck_iload_80uH_R1/20261129_151906`,
`boost_iload_80uH_R1/20261129_151949`, `buck_bidir_iload_80uH_R1/20261129_155431`). Boost and buck
reproduce the studies of 2026-11-25 made with the previous separate switching models.
Bidirectional: IGBT + diode legs, GSSAM by the low IGBT (`switch_mode = 1`), dead time (2 µs)
compensated in the simulated controller (see *Simulink models used*).

Final steady-state ripple error (RMS, % of the switching ripple):

| Order | States | Bidirectional Vout | Buck Vout | Boost Vout | IL (all three) |
|---:|---:|---:|---:|---:|---:|
| 1 | 12 | 34.0 % | 33.8 % | 29.0 % | 5.23 % |
| 3 | 28 | 6.97 % | 6.66 % | 12.0 % | 2.07 % |
| 6 | 52 | 2.14 % | 2.03 % | 5.29 % | 0.72 % |
| 9 | 76 | 0.92 % | 1.14 % | 2.33 % | 0.43 % |
| **12** | 100 | **0.75 %** | **1.10 %** | **1.64 %** | **0.34 %** |

Order 12 is the working choice (order 15 gave no further gain). The DC (averaged) values
are the same at every order.

Device on-resistance in the GSSAM (`p.R_closed`, `p.R_open`, order 12, DC error of Vout; studies of
2026-11-25):

| | Sync buck (previous MOSFET model) | Buck | Boost |
|---|---:|---:|---:|
| Before the step, without → with | 0.155 → 0.000 mV | 0.140 → 0.0004 mV | 1.63 → 0.0002 mV |
| Around the step, without → with | 0.32 → 0.17 mV | 0.32 → 0.18 mV | 1.79 → 0.17 mV |
| Whole run, without → with | 1.19 → 1.15 mV | 36.6 → 36.6 mV | 4.95 → 1.52 mV |

The ripple errors are unchanged by it. The remaining whole-run error comes from the
transient; in the buck it is the brief DCM (current clamped at zero by the diode)
in the first oscillation after the step, which the CCM-only GSSAM does not model.

Open points: the boost Vout ripple error stops at 1.64 % from order 12 (not the solver
tolerance, not the on-resistance); the buck step-window Vout ripple error reads ≈ 195 %
although the curves overlap in the figure (probably how the metric separates ripple from
a fast-moving average – not verified).

## Files

| File | What it does |
|---|---|
| `run_gssam_study.m` | Entry point: build → simulate → compare → plot → save to `results/` |
| `gssam_params.m` | Converter and test parameters (single source for both Simulink models); `gssam_params("Buck")` for the buck. Component values are read from the component data dictionaries (`Inductor="inductor_80uH"`, ...) |
| `symbolic/interleavedConverterModel.m` | Symbolic GSSAM: Fourier coefficients of each inductor current and of Vout as states. Also used by `../control_design` (order 0) |
| `symbolic/approxPWM.m` | Truncated Fourier series of the phase-shifted PWM signals |
| `symbolic/approxSystemFourier.m` | Harmonic balance: projects the equations on the truncated basis |
| `symbolic/plot_comp_approx.m` | Plots PWM vs its Fourier approximation (`approxPWM(..., true)`) |
| `gssam_matrices.m` | `A(d), B(d)` built numerically (Toeplitz harmonic balance), any order/converter/phases, no symbolic derivation. Matches the symbolic model to rounding error (`tools/test_gssam_matrices.m`). Used by default through `build_gssam` |
| `tools/test_gssam_matrices.m` | Validates `gssam_matrices` against the generated `gssam_ss` files and `interleavedConverterModel` |
| `build_gssam.m` | Writes `[A, B] = gssam_ss(d, L, C, R_L, R_load, T)` for one order (`x_dot = A x + B [Vin; VD; I_load]`): by default a short file calling `gssam_matrices` (instant at any order); `Source="symbolic"` derives it symbolically (minutes at order 10) |
| `use_gssam_order.m` | Selects which generated order `GSSAM_sim.slx` uses; also returns the folder of an order (`AddToPath=false`) |
| `simulate_gssam.m` | Runs one order, starting in periodic steady state: `Method="expint"` (`GSSAM_expint.slx`) or `"ode45"` (`GSSAM_sim.slx`); with expint it rebuilds the exact waveforms between steps inside the comparison windows |
| `tools/build_expint_model.m` | Creates `../simulink/GSSAM_expint.slx` from `GSSAM_sim.slx` (run again after changing `GSSAM_sim.slx`) |
| `simulate_switching.m` | Runs `../simulink/interleaved_switching.slx` (Simscape, 3 phases, built on `half_bridge_3ph.slx`) in the mode of `p` (workspace `converter`); initial conditions from the GSSAM steady state at t = 0 |
| `switching_reference.m` | Switching result for the study: loads the saved run in `reference/` whose parameters match `p`, simulates and saves only when none matches (`Force=true` to rerun) |
| `gssam_windows.m` | Comparison windows (initial, step, final), figure windows and the dense-logging windows of `GSSAM_sim` |
| `compare_gssam.m` | Error metrics per order (table) |
| `plot_gssam_comparison.m` | Comparison figures: averages, Vout and IL1 over one PWM period (steady state and duty step), ripple/DC error versus order, time per run (total and by part: execution / compile / others) |
| `generated/` | Output of `build_gssam` – regenerated automatically, not tracked by git |
| `results/studies/` | One folder per study (see above) – not tracked by git |
| `results/runs/` | Each GSSAM run, saved as soon as it finishes (`saved_runs.m`); `run_gssam_study` reuses a saved order with the same parameters (`reuse_runs`) |
| `reference/` | Saved switching-model runs (`switching_<stamp>.mat`: `sw`, `p`) – not tracked by git |

## Simulink models used

All in `../simulink/`: `GSSAM_sim.slx`, `GSSAM_expint.slx`, the switching model
`interleaved_switching.slx`, and the subsystems it uses: `half_bridge_3ph.slx` (power stage),
`PWM_Shifter.slx` (phase-shifted PWM), `sensor_noise.slx` (measurement noise + RC filter).

- `GSSAM_sim.slx` – generic for any order. *GSSAM matrices* calls the generated
  `gssam_ss` (as MATLAB code, works for any order) at each duty update to get
  `A(d), B(d)`. *Per-phase PWM latch*: phase i takes a new duty `(i-1)*T/3` after the
  update (discrete delays at `T/3`), i.e. at the start of its own PWM period, as the
  switching model and the MCPWM do; a duty change never alters a pulse already on. *GSSAM dynamics* integrates `x_dot = A x + B u`; *GSSAM outputs*
  gives `y = [IL_1..IL_n; Vout]` at every solver step (`y = C(t) x`, the sum of the
  harmonics) and `y_dc` (the DC states: averaged model). Only these are saved, never
  the states: `y` every `p.log_decimation` steps over the whole run, `y_win` (same
  signal) at every step only inside the comparison windows (`gssam_windows.m`:
  initial steady state, after the duty update, final steady state), and `y_dc` every
  `p.log_decimation_dc` steps. Saving all the states:
  at order 10 the 84 states over ~10^6 steps took ~1 GB and crashed MATLAB.
  Each run has a wall-time limit `p.max_run_time` (execution time: 120 s at order 1 to 1500 s at order 10, linear; Simulink `TimeOut`); the study
  skips a run that hits it.
- `GSSAM_expint.slx` – same as `GSSAM_sim.slx`, but the Integrator/ode45 is
  replaced by the exact discrete step (exponential integrator), fixed step
  `h = T/p.expint_spp` (multiple of 3, so each phase's duty latch falls on a step):
  `x[k+1] = Phi x[k] + G0 u[k] + G1 (u[k] - u[k-1])`, with `Phi = expm(A h)` and
  `G0`, `G1` (input held / ramping over the step) from one `expm` of an augmented
  matrix (Van Loan), recomputed only when the latched duty changes. With `u`
  constant it is exact (1e-11 against the closed-form solution), whatever `h`; `h`
  only sets how often outputs are produced. Inside the comparison windows it also
  saves `x` and `d` at every step (`x_win`, `d_win`), from which `simulate_gssam`
  rebuilds the waveforms between steps exactly (`expint_dense_output` in `simulate_gssam.m`).
  Order 10, 1.5 s: about 5 s of execution at `T/30`, against 135 s with ode45.
- `half_bridge_3ph.slx` (subsystem reference, masked) – the power stage of the hardware:
  three half-bridge legs of IGBTs with antiparallel diodes, phase inductors (`L`, `R_L`
  per phase), bus capacitors on both sides (`C = [C_LV C_HV]`, `ESR`), a per-phase
  enable switch (1 µΩ closed, from `n_phases`) and ideal measurements (`LV`, `HV`, `IL`
  from LV to the switch node, `I_LV`, `I_HV` out of each port). Gate inputs `PWM_bot`,
  `PWM_top`; the LV and HV buses are physical ports, so the same block is a boost
  (source on LV), a buck (source on HV) or bidirectional (complementary gates).
  Devices come in one struct (`Devices`: IGBT `R_on`, `Vf`, `G_off`, `Vth`; diode
  `Vf_diode`, `R_diode`, `G_diode`). Also used by `boost_control.slx`. Measurement noise and
  the sensor RC filter are a separate block, `sensor_noise.slx`, not used by the GSSAM study.
- `interleaved_switching.slx` – one test model for every mode. The workspace string `converter`
  (`"Boost"`, `"Buck"`, `"Bidirectional"`, set by `simulate_switching` from `p`) selects, at update
  diagram:
  - *LV side* / *HV side* (variant subsystems): DC source (`p.Vin`) or load resistor (`p.R_load`).
    Boost: source on LV; Buck and Bidirectional: source on HV.
  - *Controller* (atomic, `p.T_ctrl` = 1 kHz like the firmware): the MATLAB Function *Duty logic*
    decides which IGBT is driven, as the firmware `duty_open` (Boost: `D_bot = d`; Buck: `D_top = d`;
    Bidirectional: `D_top = d - sign(IL)*t_dead/T`, `D_bot = 1 - D_top`, dead-time compensation;
    duty clamped to [0, 0.7]). Output: bus `duty`.
  - *MCPWM* (variant subsystem, one choice per firmware `PWM_MODE`): Boost: PWM(`D_bot`) on the low
    gates, high gates off; Buck: PWM(`D_top`) on the high gates; Complementary: as the ESP32 MCPWM in
    `MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE` with the firmware writing `duty_bot = 1 - d` to output A:
    low IGBT = A with its rising edge delayed by `p.t_dead` (high on [t_dead, d_bot·T)), high IGBT =
    complement of A with its falling edge delayed by `p.t_dead` (high on [d_bot·T + t_dead, T)), 2 µs
    = firmware `PWM_DEADTIME_RED/FED = 20`. So the low pulse starts each period (the GSSAM puts the
    high pulse first: same averages, waveforms shifted by d_bot·T within the period). Every edge is a PWM-block event (an
    earlier Transport Delay version made the solver crawl). Without dead time the gate drivers
    overlap for ~4 ns at each commutation (shoot-through).
  - *Logging*: Vout, I_load and IL on the output side (Boost: HV, IL as measured; Buck /
    Bidirectional: LV, IL toward the output).
  The bridge outputs go to the bus `meas`: ideal and continuous for *Logging* (ripple), and
  through *Sensors* (`sensor_noise`: noise, variance 0 for now, + continuous RC at 100 Hz, then a
  ZOH at `p.T_ctrl` as the ADC) to the *Controller*. The RC has no direct feedthrough (initial
  output from parameters, not from its input), which is what breaks the algebraic loop
  measurement → Controller → MCPWM → bridge; with a direct-feedthrough path the solver
  iterated the Simscape network at every step (~40× slower).
  Checked against the previous separate boost / buck models (5 ms): IL within 3e-5 A (boost) and
  1e-5 A (buck), same means. Execution for 5 ms: boost 0.56–0.70 s, buck 0.72–0.84 s (previous
  models 0.7 s), bidirectional 1.1–1.3 s (the dead time adds two diode commutations per phase
  and period; the previous bidirectional model had no dead time and shorted each leg briefly at
  every commutation).
- Bidirectional with IGBTs: an IGBT conducts only collector → emitter, so the current that
  flows "against" a switch always goes through its antiparallel diode, even with the gate
  on. While a phase current keeps its sign the circuit is the same as with one switch driven (same `VD`,
  `R_closed`, `R_open` in the GSSAM); complementary gates only let the current reverse
  (no DCM). When the ripple makes a phase current cross zero, the drop flips sign within the
  period, which the GSSAM (constant `VD` input) does not model. The diode drop is a fixed
  value (`diode.Vf = 0.8 V`) until IGBT datasheet data is available.
- Bidirectional GSSAM: `gssam_params(..., Bidirectional=true)` sets `p.switch_mode = 1` (NC), so
  the GSSAM switching function u is the low IGBT, whose pulse starts the period like the MCPWM
  output A; u has duty `1 - d` (`p.d0`/`p.d1` are always the main switch's duty, d_top here; the
  GSSAM models and the initial steady state convert it). With the high IGBT as u the comparison
  was a pure time shift (IL ripple error 54.9 %).
- Dead time: in `interleaved_switching` the *Duty logic* compensates it (simulation only, not in
  the firmware): `D_top = d - sign(IL)*t_dead/T`. In the dead time the diode set by the current
  sign conducts, so without it the high state is `t_dead` shorter (current toward LV) or longer
  (current into the leg): 0.04 of duty, ~0.5 V on Vout. With it the effective duty is d and the
  GSSAM needs no dead-time model; it is not exact when a phase current crosses zero within a
  period (the undershoot after the step). Study 2026-11-29 (`buck_bidir_iload_80uH_R1/
  20261129_155431`), order 12: IL ripple error 0.34 %, Vout ripple 0.75 %, DC error before the step
  0.4 µV, whole run 37 mV (as the buck: same transient).
- Run cache: a GSSAM run fed with the measured load current depends on the switching run, not
  only on `p`, so it is saved and looked up with `p` plus `switching_reference` (the name of the
  switching run, `sw.reference`). After the switching model changes (`p` unchanged), run once with
  `rerun_switching = true`: the new switching run gets a new name and the GSSAM orders are
  simulated again for it.
- Device on-resistance in the GSSAM: `gssam_params` sets `p.R_closed` / `p.R_open`, the
  on-resistance of the device that carries the phase current while the switch is closed
  (IGBT) / open (diode), from the component dictionaries.
  `simulate_gssam` / `simulate_switching` pass `[p.R_L, p.R_closed, p.R_open]` as the `R_L`
  argument of `gssam_ss`; `gssam_matrices` uses R_L + R_closed / R_L + R_open in each state.
- The switching model logs the load current (`I_load`, `res.I_load` of
  `simulate_switching`), used by `load_model = "current"`.
- Switching-model solver: ode23t with `p.sw_rel_tol = 1e-8`, `p.sw_abs_tol = 1e-10`
  (set by `simulate_switching`). The Vout ripple is ~1e-5 of Vout, so the models' own
  RelTol 1e-4 gave a 60 kHz Vout ripple 13 % low and 17° shifted from what their own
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
| `capacitor.sldd` | `capacitor.C = 12 mF` | output capacitor |
| `diode.sldd` | `diode.Vf`, `diode.R_on` | antiparallel diodes of `half_bridge_3ph` |
| `igbt.sldd` | `igbt.R_on` | IGBTs of `half_bridge_3ph` |
| `mosfet.sldd` | `mosfet.R_ds`, `.Vth`, `.G_off`, `.body_Vf`, `.body_R_on` | not used by the GSSAM study since the switching models use IGBTs |

Every switching model is linked to `components.sldd`, which only references one
dictionary per component type. `gssam_params(..., Inductor=..., Capacitor=..., Diode=...,
IGBT=...)` picks them by name, reads their values (`p.components`, and the
copies `p.L`, `p.R_L`, `p.C`, `p.VD`, `p.R_on` used by the GSSAM) and
`simulate_switching` calls `use_components(p)` to make `components.sldd` reference
the same ones, so the GSSAM and the switching model always use the same values.
To add a variant, add a line to `build_component_dictionaries.m` and run it.
Every entry also has `tol` (relative tolerance per value, 0 where unknown). The switching
models compute each inductor / the capacitor as `nominal*(1 + tol*deviation)`, with the
per-phase `deviation` stored in `components.sldd` (`component_deviation("random")` for
Monte Carlo runs). The GSSAM always uses the nominal values: `gssam_params` drops `tol`
and `simulate_switching` calls `component_deviation("nominal")` before each run.
`run_gssam_study` selects the inductor with `inductor_dict = ...` (a script variable must not have the name of a dictionary entry: the models also see the base workspace); the inductor is part of the study folder name.

## Notes

- The duty is updated at `p.f_ctrl` (1 kHz) in every model (zero-order hold).
  `p.t_step` is deliberately not on an update instant.
- Measured (order 3): `GSSAM_sim` ≈ 12 s per simulated second.
  Accelerator / rapid accelerator gave no real gain.
- The discrete model (`GSSAM_sim_discrete.slx`, one exact step per duty update) was
  moved to `../archive/GSSAM_discrete/`: it needs constant Vin and I_load and only
  gives the states at the update instants, so it can't be used inside a bigger model.
- Progress is printed in the Command Window: study stage, run number, and the
  simulated-time percentage of each simulation (every 10 %).
- Order 0 is the classic averaged model. Orders ≥ 1 add the cos/sin
  coefficients of each harmonic of the PWM frequency.
- With interleaving, the output-voltage ripple is at `n_phases × f_sw`, so it only
  appears in the GSSAM from order `n_phases` on.
- The harmonic states have poles at `±j·n·ω_sw` damped only by `R_L/L`; the
  solver therefore has to follow the PWM frequency (`MaxStep = T/10`).
- Archived (in `../archive/`, off the path): the lookup-table variant of
  `GSSAM_sim` (`GSSAM_lut/`: approximate, slow to compile, and not applicable to the
  planned model) and the finished solver/mode test with its exact-solution reference
  (`GSSAM_tests/`: `test_sim_performance`, `gssam_exact_response`).
