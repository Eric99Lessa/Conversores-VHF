# GSSAM – Generalized State-Space Averaged Model

> Derivation of the GSSAM for each converter and comparison figures: [`docs/index.html`](docs/index.html) (open in a browser).

Derives the GSSAM of the interleaved converter for several harmonic
(approximation) orders and compares it with a switching Simscape simulation,
to find the order at which adding harmonics no longer improves the model.

**Run:** `run_gssam_study` (with `Conversores.prj` open). Edit `gssam_params.m` to change
the circuit or the test; edit at the top of the script `converter` (`"Boost"` or
`"Buck"`), `bidirectional` (synchronous converter, buck only), `load_model`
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
duty step 0.4 → 0.6, 0.1 s, `method = "expint"`, device on-resistance included
(`results/studies/*/20261125_0917*` – `0922*`).

Final steady-state ripple error (RMS, % of the switching ripple):

| Order | States | Sync buck Vout | Diode buck Vout | Boost Vout | IL (all three) |
|---:|---:|---:|---:|---:|---:|
| 1 | 12 | 34.1 % | 34.1 % | 29.0 % | 5.23 % |
| 3 | 28 | 6.73 % | 6.72 % | 12.0 % | 2.07 % |
| 6 | 52 | 2.05 % | 2.06 % | 5.29 % | 0.72 % |
| 9 | 76 | 1.15 % | 1.15 % | 2.33 % | 0.43 % |
| **12** | 100 | **1.10 %** | **1.10 %** | **1.66 %** | **0.34 %** |

Order 12 is the working choice (order 15 gave no further gain). The DC (averaged) values
are the same at every order.

Device on-resistance in the GSSAM (`p.R_closed`, `p.R_open`, order 12, DC error of Vout):

| | Sync buck | Diode buck | Boost |
|---|---:|---:|---:|
| Before the step, without → with | 0.155 → 0.000 mV | 0.140 → 0.0004 mV | 1.63 → 0.0002 mV |
| Around the step, without → with | 0.32 → 0.17 mV | 0.32 → 0.18 mV | 1.79 → 0.17 mV |
| Whole run, without → with | 1.19 → 1.15 mV | 36.6 → 36.6 mV | 4.95 → 1.52 mV |

The ripple errors are unchanged by it. The remaining whole-run error comes from the
transient; in the diode buck it is the brief DCM (current clamped at zero by the diode)
in the first oscillation after the step, which the CCM-only GSSAM does not model.

Open points: the boost Vout ripple error stops at 1.66 % from order 12 (not the solver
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
| `gssam_matrices.m` | `A(d), B(d)` built numerically (Toeplitz harmonic balance), any order/converter/phases, no symbolic derivation. Matches the symbolic model to rounding error (`test_gssam_matrices.m`). Used by default through `build_gssam` |
| `test_gssam_matrices.m` | Validates `gssam_matrices` against the generated `gssam_ss` files and `interleavedConverterModel` |
| `build_gssam.m` | Writes `[A, B] = gssam_ss(d, L, C, R_L, R_load, T)` for one order (`x_dot = A x + B [Vin; VD; I_load]`): by default a short file calling `gssam_matrices` (instant at any order); `Source="symbolic"` derives it symbolically (minutes at order 10) |
| `use_gssam_order.m`, `gssam_order_dir.m` | Select which generated order `models/GSSAM_sim.slx` uses |
| `simulate_gssam.m` | Runs one order, starting in periodic steady state: `Method="expint"` (`models/GSSAM_expint.slx`) or `"ode45"` (`models/GSSAM_sim.slx`) |
| `build_expint_model.m` | Creates `models/GSSAM_expint.slx` from `GSSAM_sim.slx` (run again after changing `GSSAM_sim.slx`) |
| `expint_dense_output.m` | Exact waveforms between the steps of `GSSAM_expint` inside the comparison windows |
| `simulate_switching.m` | Runs `../simulink/interleaved_<boost|buck>_switching.slx` (Simscape, 3 phases) |
| `build_buck_switching_model.m` | Creates `../simulink/interleaved_buck_switching.slx` from the boost model (same devices, sensors, PWM; power stage rewired as a buck); `Synchronous=true` creates `interleaved_buck_sync_switching.slx` (bidirectional) |
| `switching_reference.m` | Switching result for the study: loads the saved run in `reference/` whose parameters match `p`, simulates and saves only when none matches (`Force=true` to rerun) |
| `gssam_waveforms.m` | Instantaneous values from a state vector (used for the initial conditions of the switching model) |
| `gssam_windows.m` | Comparison windows (initial, step, final), figure windows and the dense-logging windows of `GSSAM_sim` |
| `compare_gssam.m` | Error metrics per order (table) |
| `plot_gssam_comparison.m` | Comparison figures: averages, Vout and IL1 over one PWM period (steady state and duty step) |
| `plot_gssam_errors.m` | Ripple error versus order |
| `plot_gssam_timing.m` | Total time per run, and time split into execution / compile / lookup table / others |
| `generated/` | Output of `build_gssam` – regenerated automatically, not tracked by git |
| `results/studies/` | One folder per study (see above) – not tracked by git |
| `results/runs/` | Each GSSAM run, saved as soon as it finishes (`saved_runs.m`); `run_gssam_study` reuses a saved order with the same parameters (`reuse_runs`) |
| `reference/` | Saved switching-model runs (`switching_<stamp>.mat`: `sw`, `p`) – not tracked by git |

## Simulink models used

`models/` (GSSAM only): `GSSAM_sim.slx`, `GSSAM_expint.slx`. `../simulink/` (shared): the three
switching models, `load_model.slx`, `controller.slx`.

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
  rebuilds the waveforms between steps exactly (`expint_dense_output`).
  Order 10, 1.5 s: about 5 s of execution at `T/30`, against 135 s with ode45.
- `interleaved_buck_sync_switching.slx` – synchronous (bidirectional) buck: two
  ideal MOSFETs per phase (`mosfet.R_ds` both ways when on), the lower one driven by
  `1 - pwm` without dead time, so the phase currents can go negative (no DCM). The
  body diodes (`mosfet.body_Vf`) only conduct while both gates are low (t = 0 and the
  ~20 ns gate edges); the GSSAM uses `VD = 0` (`gssam_params(..., Bidirectional=true)`).
- `interleaved_buck_switching.slx` – same devices and test as the boost model, power
  stage wired as a 3-phase interleaved buck (built by `build_buck_switching_model.m`).
- Device on-resistance in the GSSAM: `gssam_params` sets `p.R_closed` / `p.R_open`, the
  on-resistance of the device that carries the phase current while the switch is closed
  (IGBT, high MOSFET) / open (diode, low MOSFET), from the component dictionaries.
  `gssam_resistance(p)` passes `[R_L, R_closed, R_open]` as the `R_L` argument of
  `gssam_ss`; `gssam_matrices` uses R_L + R_closed / R_L + R_open in each state.
- Both switching models log the load current (`I_load`, `res.I_load` of
  `simulate_switching`), used by `load_model = "current"`.
- Switching-model solver: ode23t with `p.sw_rel_tol = 1e-8`, `p.sw_abs_tol = 1e-10`
  (set by `simulate_switching`). The Vout ripple is ~1e-5 of Vout, so the models' own
  RelTol 1e-4 gave a 60 kHz Vout ripple 13 % low and 17° shifted from what their own
  inductor currents imply (I_C/(jωC)); with 1e-8 the difference is 0.6 % and 0°. Saved
  references made before (no `sw_rel_tol` in their `p`) are not reused.
- `interleaved_boost_switching.slx` – Simscape switching model with near-ideal
  devices (diode drop `VD`, on-resistance `R_on`, switch drop ≈ 0) so that any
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
| `diode.sldd` | `diode.Vf`, `diode.R_on` | diodes (diode boost/buck) |
| `igbt.sldd` | `igbt.R_on` | IGBTs (diode boost/buck) |
| `mosfet.sldd` | `mosfet.R_ds`, `.Vth`, `.G_off`, `.body_Vf`, `.body_R_on` | MOSFETs (synchronous buck) |

Every switching model is linked to `components.sldd`, which only references one
dictionary per component type. `gssam_params(..., Inductor=..., Capacitor=..., Diode=...,
IGBT=..., MOSFET=...)` picks them by name, reads their values (`p.components`, and the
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
