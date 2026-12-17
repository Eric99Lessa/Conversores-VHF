# Plant models

The models behind the averaged and model-based plants of `simulate_converter` (`Plant=`, the list in
`../simulink/plant_names.m`), and the two studies that compare them with Simscape. The switching plants
(Simscape, SPS) live in `../simulink/`; every plant runs through the one test model
`../simulink/interleaved_3ph_converter.slx`. One folder (user, 2026-12-14): the GSSAM is the CCM case of the
DCM harmonic method, the Triangle its order 0 plus the period's shapes, and both studies take every plant.

Pages (`docs/`): `index.html` the plants page (every plant against Simscape, run time and accuracy, links to
each plant's page), `gssam.html` (GSSAM, the order study), `sossam.html` (SOSSAM vs GSSAM), `dcm.html` (DCM
plants PWL and GSSAM_DCM), `triangle.html` (Triangle). Images in `docs/img/`.

## Studies

| Script | What it does |
|---|---|
| `run_plant_study.m` | Every plant (or chosen runs, `Runs=`: e.g. GSSAM_DCM's predictors as variants of one plant) on every case of `model_cases` (or `Cases=`), open loop, against Simscape: `compare_models` per run, execution time (`Timing=` extra runs), figures `<Name>_summary.png`, `<Name>_<case>_avg.png` (period means), `_wave.png` (waveforms in the step and final windows), `_idle.png` (PWL's zero-current time). `results/<Name>_<stamp>/`; `Docs=true` copies the figures to `docs/img/`; `Folder=`, `Replot=true` redraws a saved run. |
| `run_order_study.m` | The spectral plants' order: one case (`Case=`), one plant (`Plant=` GSSAM_expint, GSSAM, GSSAM_DCM), its orders against Simscape (`compare_models`), the operation count and the order choice (gain per Gflop, `GainMin=`). The load current measured in Simscape as the input by default (`Load="current"`). Each order saved to `results/runs/` and reused (`saved_runs`). Figures `order_<case>[_dcm|_ode45]_<figure>.png` (the plant in the name unless GSSAM_expint). `MaxTimeRatio=` stops at the first order slower than that fraction of the Simscape run (GSSAM_DCM: 0.5). |
| `gssam_order.m` | The spectral plants' default order per converter (`simulate_converter`'s `Order` default), from the order studies of 2026-12-16: GSSAM_expint Boost 21, Buck 39, Bidirectional 33; GSSAM_DCM 21, 21, 33; GSSAM (ode45) 6, 12, 15. |

Both draw every image with the standard plot functions (`../common/plot/`: `new_figure`, `plot_signals`,
`save_figure`): Simscape black, each plant its fixed colour (its position in `plant_names`), other series
(orders, phases) in MATLAB's default colour order. A plant added to `plant_names` is studied with no change
here (its options: `plant_runs` in `run_plant_study`).

The cases (`model_cases.m`): group "step" (80 µH, resistor load, 12 V DC source, 0.1 s, duty change at 20 ms:
CCM, DCM and the Bidirectional's zero crossings) and group "source" (generator, variac, ZIP load, a 0.6 s duty
staircase). Studies before 2026-12-14 (`run_gssam_study`, `run_dcm_study`, `run_dcm_sources`,
`run_triangle_*`, `benchmark_plants`; in git history) left their results in `results/old_<folder>/`.

## Files

| File | Content |
|---|---|
| `compare_models.m` | The one metric: errors of any plant's run against Simscape. DC (period means) of i_L1, the load-side and the source-side bus voltage over the run and in the initial / step / final windows; ripple (% of Simscape's p-p) in the windows; the load-side V ripple right after the step in volts (#5: tens of µV of ripple under a moving mean). Ripple errors at the plant's own logged instants, time-weighted, Simscape linear between its points (its solver steps plus a T/120 grid, `p.sw_log_spp`; #4). GSSAM plants: their DC states and dense windows; sampled plants: centred period means of their samples, Simscape's from the same instants; averaged (CasADi): only at their samples, no ripple |
| `model_cases.m` | The test cases of both studies |
| `gssam_windows.m` | The comparison windows (5 periods each: initial just before the duty update, step right after it, final at the end) and the GSSAM plants' dense-logging windows (also used by `simulate_converter`) |
| `gssam_leg.m`, `gssam_matrices.m` | GSSAM: the leg's connection and drive from `p`; `A(d), B(d)` built numerically (Toeplitz harmonic balance), any order, called by the GSSAM blocks and `simulate_converter` |
| `gssam_esr.m`, `esr_products.m`, `gssam_bus.m`, `dcm_bus.m` | The bus capacitors' ESR (`p.ESR`; 0 in use, nominal 21 mΩ in `capacitor.ESR_nominal`): the last state stays v_C and the bus voltage is V = g (v_C + ESR (Σ ic_i z_i − I_load)), g = 1/(1 + ESR/R_load). `gssam_esr` folds it into any harmonic A, B (GSSAM, GSSAM_DCM, Triangle at order 0); `esr_products` the exact blocks of the two-pulse products u_i u_j it brings into the inductors (the overlap pulse: the product of two truncated series loses its mean); `gssam_bus` the bus voltage in time from the harmonic state (GSSAM outputs, coupling, dense output); `dcm_bus` its row in PWL's interval equations |
| `dcm_leg.m` | The leg's conduction states as linear equations (a numeric Simulink parameter): PWL, GSSAM_DCM and (through `tri_params`) the Triangle |
| `dcm_gates.m`, `dcm_intervals.m` | Gate intervals of one period from the written duty (Low, High, Complementary with dead time); the three interval predictors of one phase |
| `dcm_harmonic_matrices.m`, `dcm_phase_matrices.m`, `dcm_steady_state.m` | GSSAM_DCM: the harmonic-balance matrices of the intervals, the blocks of one phase (order-0 Sun correction), its initial state |
| `gssam_dcm_step.m` | GSSAM_DCM: one sample (intervals, per-phase matrices, propagator cache, Taylor step) and its persistent state |
| `pwl_state.m`, `pwl_step.m` | PWL: initial state; one step h (matrix exponentials between gate edges and zero crossings, samples every `T_sensor`) |
| `tri_params.m`, `tri_steady_state.m`, `tri_state.m`, `tri_step.m` | Triangle: the block parameter `tri_p` (with the leg coefficients from `dcm_leg`), the initial state, the block's state, one sample (exact step, latch, mode, jump map, `meas`) |
| `tri_matrices.m`, `tri_mode.m`, `tri_dcm_pulse.m` | Triangle: averaged A, B per phase mode (CCM / DCM); the mode at a latch; κ and the on-interval charge of the exact DCM pulse |
| `tri_ripple.m`, `tri_dead_time.m` | Triangle: current and voltage ripple at t (with the closed-form CCM and DCM shapes); dead time per edge (complementary gates) |
| `symbolic/` | The symbolic GSSAM (`interleavedConverterModel`, also used by `../control_design` at order 0; `approxPWM`, `approxSystemFourier`, `plot_comp_approx`); `build_symbolic_gssam` writes one order to `symbolic/generated/` (git-ignored) |
| `test_gssam_matrices.m` | Validates `gssam_matrices` (at the nominal ESR) against the symbolic model (`build_symbolic_gssam`, order 1 built if missing; `interleavedConverterModel(..., ESR_on=true)` derives the ESR from the time-domain circuit, the two-pulse products as exact overlap pulses) |
| `sossam_check.m` | The numbers of `docs/sossam.html` |
| `results/` | Git-ignored: `<Name>_<stamp>/`, `order_<case>_<stamp>/`, `runs/` (saved orders), `old_*/` (studies before 2026-12-14) |

Runtime code (everything but the studies, `compare_models`, `model_cases`, the symbolic folder and the two
checks) runs compiled in the plants' MATLAB Function blocks: code-generation compatible, fixed sizes, no
strings in parameter structs.

The CasADi plant has no Simulink model: `simulate_converter`'s `casadi_run` integrates the averaged model
(order 0 of `symbolic/interleavedConverterModel`) once per control period with the firmware controller.

## A new plant

1. Add its name to `../simulink/plant_names.m` and its branch to `simulate_converter` (usually a `Plant` variant
   of the test model, with the Simulink skills).
2. Its functions here; a section in this README and its page in `docs/` (`../../docs/README.md`), linked from `docs/index.html`.
3. `run_plant_study` runs it on every case with no change (options: `plant_runs`).

## GSSAM (`GSSAM`, `GSSAM_expint`; the default plant is PWL since 2026-12-16)

Derives the GSSAM of the interleaved converter for several harmonic
(approximation) orders and compares it with a switching Simscape simulation,
to find the order at which adding harmonics no longer improves the model.

### Notes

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

## DCM plants (`PWL`, `GSSAM_DCM`)

Two plants with the phase currents reaching zero (buck/boost diode blocking, Bidirectional dead-time
intervals) and the dead time. Both take every source and load circuit (generator, variac, ZIP) and
`LoadCurrent`, through the GSSAM's inputs.

- `Plant="PWL"`: exact event-driven switched model (Plant / PWL, MATLAB Function `PWL converter`):
  every `T_sensor` `pwl_step` moves the state (`pwl_state`) exactly from the last sample, with that
  sample's duty and source voltage (`u of the last sample`), and returns the `meas` sample. An AC source:
  Plant / PWL / Source bus (the file `source_bus.slx`, shared with the Triangle) / Source / Circuits, the GSSAM's side circuit driven by the PWL samples, whose average
  over each T/3 is the PWL's V_src for the next one. A ZIP load or `LoadCurrent`: the resistor leaves the
  model and the Source bus's I_load (the load-side circuit's average over each T/3, or `I_load_ts`) is a
  current drawn from the load-side bus. Starts where Simscape does (the GSSAM's CCM waveforms at t = 0).
- `Plant="GSSAM_DCM"`: the GSSAM variant with State update / DCM step: `gssam_dcm_step`, every
  `T_sensor`, steps the harmonic state; every h it predicts the
  intervals (`DCMPredictor` = "edge" | "ccm"; "average" and `DCMSubsteps` removed 2026-12-16) and rebuilds the blocks of the phase that
  changed. A set of intervals seen for the first time is stepped by the Taylor series of e^{A Ts}
  on the state vector; one seen again gets its propagator (one `expm`) cached, so a periodic
  steady state costs one matrix-vector product per sample. `Order=0` is the averaged model. Starts
  at its "ccm" steady state (`dcm_steady_state`, at the source's start voltage, with the resistor). Side
  circuits and `LoadCurrent`: the GSSAM's Inputs u, the resistor removed (`leg.R_load = Inf`), I_load from u.
- Both run compiled inside their MATLAB Function blocks (code-generation compatible, no MATLAB
  calls during the run) and get the Controller's gate duties with its dead-time compensation
  (`t_dead` on, as Simscape).

## Triangle (`Triangle`)

The GSSAM split in two: its DC part (order 0: 3 phase currents + the load-side voltage, 4 states) and the
switching ripple as the known shape of a PWM period (a triangle per phase current, with an idle tail in DCM,
and its closed-form integrals for the bus voltage), put into a time-varying output map
y(t) = C(t, d) x + D(t, d) u. Block Plant / Triangle / Triangle converter (`tri_step` compiled;
its Source bus is the PWL's, `source_bus.slx`).

### Model

Notation of `gssam_matrices`: z_k = i_dir IL_k (the power-flow direction), u_k the GSSAM switching
function of phase k (pulse [t_k, t_k + d T), t_k = (k-1) T/3 + t_delay), leg
L dz/dt = (pL + u qL)·[z, V_load, V_src, VD], C dV_load/dt = Σ (pC + u qC) z - I_load (`tri_params` reads
p and q from `dcm_leg`'s two CCM conduction states, the leg of PWL and GSSAM_DCM; the same numbers as the order-0 GSSAM's).

- **States:** the order-0 GSSAM (`tri_matrices`), exact step every T_sensor, each phase latching its duty
  every h = T/3 (the GSSAM_expint instants). It is exact for the triangle: the shapes satisfy <φ> = <u φ> = 0,
  so the products u·z average without a ripple term.
- **Ripple of z_k:** Δ_k φ_k(t). φ is the zero-mean unit triangle: -1/2 at the pulse start, rising
  while u = 1, φ' = (u - d)/(d (1 - d) T). Δ_k = d (1 - d) T (qL·w)/L, w = [z0_k, V_load, V_src, VD]
  (`tri_ripple`). **Δ is not a state:** a Galerkin equation for it is degenerate (<φ φ'> = <(u - d) φ> = 0).
  Projecting on (u - d) gives the algebraic value above. The ripple settles within one period.
- **Ripple of V_load:** the zero-mean antiderivative of the capacitor current's ripple:
  v_r = (1/C) Σ_k [qC z0_k d(1-d) T φ_k + Δ_k (pC P_k + qC G_k)], P = ZMA(φ), G = ZMA(u φ),
  piecewise quadratic in closed form (`tri_ripple`). Boost: diode pulses (triangle +
  parabola); buck: parabolas.
- **Jump map:** when phase k latches a new duty, z0_k and V0 jump so that the rebuilt waveforms stay
  continuous. The ripple is evaluated before and after with the same states (only the duty change). Holding Δ over
  a period instead counted the voltage drift twice (worse after the step).
- **DCM** (Low / High gating only: Boost, Buck; the Complementary current crosses zero instead). At
  its latch a phase's mode is chosen (`tri_mode`): DCM when the current at the pulse start (the rebuilt
  waveform) reaches zero inside the period (voltages held) and Sun et al.'s full-order constraint gives
  d2 = 2 L z0/(κ v_on d T) - d < 1 - d, with v_on = (pL + qL)·w0, v_off = -pL·w0, w0 = [0, V_load, V_src, VD].
  κ (`tri_dcm_pulse`) is the exact pulse's area (exponential segments with the leg's resistances) over
  the straight-segment triangle's with the same times: the mean equation L dz0/dt = d v_on - d2 v_off - <R z>
  is exact for any shape, so with κ the averaged rows' steady state is the exact one (without κ: 30-34 mV
  in buck 3 / 5 Ω, κ ≈ 0.98). Its rows, linear for κ and v_off/v_on held over the period (exact step):
  L dz0/dt = d (v_on + v_off) - (2 L v_off/(κ v_on d T)) z0 - R_off z0 - (R_on - R_off) c_on v_on and, to the
  capacitor, pC z0 + qC c_on v_on, c_on v_on T the exact on-interval charge. The current is i_pk τ(t),
  τ the unit-peak shape with straight segments (rise d T, fall d2 T, idle), i_pk = 2 z0/(d + d2) so that
  its mean is z0; the voltage gets i_pk Z, Z the zero-mean antiderivative of (pC + u qC) τ minus its mean
  (`tri_dcm_shape`). No jump in DCM (the current is zero at the latch); DCM -> CCM gets the jump map.
- **Start:** the averaged model's CCM steady state (`tri_steady_state`), the means Simscape and PWL
  start at.
- Neglected: the curvature from R_L and R_on in the shapes (exponential pieces, R T/L ≈ 0.06; in the DCM
  means it is in κ), the bus ripple times u
  in the inductor equation, the load current's ripple.
- **Dead time** (complementary gates, `tri_dead_time`, `tp.t_dead`): at each latch the period is walked from the current at
  the pulse start (continuity) through the four gate intervals, bus voltages held, L di/dt = v - R i (exponential pieces), v
  from the gate and the current's sign (low gate: IGBT V_LV / diode V_LV + VD; high gate: diode V_LV - V_HV - VD / IGBT
  V_LV - V_HV; no gate: the diode of the sign, which drives the current to zero, then idle at 0 until the next gate). The
  period's mean v maps onto the averaged leg's v_L(u) = a + b u: d_eff = (<v> - a)/b; the pulse starts late by the first
  dead interval's high-like time; the jump map runs when they change. One sign far from zero at both edges: d ∓ t_dead/T (the fixed `p.t_dead_shift` of the GSSAM, identical);
  a triangle crossing zero far from the edges: d. Left out: the node's swing through the device capacitances, the drops in
  the idle's flat segment in the shape and its missing charge on the switched bus. Earlier versions: all-or-nothing shift
  (chatter); the current passing to the other diode at zero (period-2 oscillation); straight segments with the idle as a
  V_LV/V_HV share of high (stable, but 0.3 V off at light load: #63).

## Simulink test model (every plant)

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
    Timing and accuracy of every plant: `run_plant_study.m`.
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
  only on `p`, so it is saved and looked up with `p` plus `switching_reference` (field name kept; the name of the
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
| `diode.sldd` | `diode.Vf` = 1.1 V, `diode.R_on` = 3.9 mΩ (SKiM450GD126D datasheet, 25 °C typ, with the module terminals) | antiparallel diodes of `half_bridge_3ph`, `p.VD`, `p.R_open` |
| `igbt.sldd` | `igbt.R_on` = 2.5 mΩ; `.V_CE0` 1.0 V (`p.VI`, every plant); switching times `.td_on`, `.tr`, `.td_off`, `.tf` | IGBTs of `half_bridge_3ph`, `p.R_closed`; `p.t_on_delay` / `p.t_off_delay` (`igbt_timing`) |
| `gate_driver.sldd` | `gate_driver.t_delay` = 50 ns (the Simscape block default, until the real driver's value is known) | Gate-driver propagation delay, part of `p.t_on_delay` / `p.t_off_delay` (with the IGBT's delays): Simscape Gate Driver tHigh / tLow, SPS (two MCPWMs OR'ed), every averaged plant (`igbt_timing`) |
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
`run_order_study` selects the inductor with `inductor_dict = ...`; the inductor is part of the study folder name.

## DCM study: learnings (2026-12-10)

What the DCM study (the removed `run_dcm_study`, results/old_dcm/20261209_233748, rerun through the plants in results/old_dcm/20261210_185227; now `run_plant_study(Name="dcm")`, page `docs/dcm.html`) taught, for whoever
ports it to the project's GSSAM or extends it. Open work: `task_plan.md` Phase C (#51, #53, #78).

### Physics
- Three ways a phase current reaches zero here: buck/boost diode blocking (third, idle interval);
  Bidirectional dead time, whose interval takes the diode of the current's sign at each edge; and
  current reversal. The GSSAM's PWM coefficients cover none of them.
- Steady DCM boundary (per phase, one third of the load current): buck R > 2L/(3(1-d)T)
  (1.73 Ω at d 0.383, 2.78 Ω at 0.617); boost R > 2L/(3d(1-d)²T) >= 7.2 Ω. With the bench's
  R <= 5 Ω the boost reaches DCM only in transients (tested by a duty step down).
- **The per-phase dead-time compensation sign makes the Bidirectional bistable** near zero current
  (source HV, 5 Ω, d 0.383): symmetric state at 4.853 V, or phase 2 reversed (+0.83/-0.76/+0.83 A,
  4.41-4.47 V). Simscape lands in the second from the GSSAM's CCM start. The initial state decides,
  so models must start from the same state to be compared in this region.

### Modelling
- An exact event-driven switched model is cheap for this circuit: 5 states, a few events per period,
  5×5 exponentials (outputs sampled every T/30; period means from the samples). 1-3 s per 0.1 s interpreted, 0.6-0.8 s compiled (2026-12-11), within 0.4 mA of Simscape.
  It is the better reference for model studies than Simscape (minutes, compile included).
- The GSSAM generalizes to DCM by replacing the PWM signal by one indicator function per conduction
  interval (Q0 = δ/T, Qk = e^{-jkωα}(1 - e^{-jkωδ})/(j2πk)); idle intervals drop out. The states
  are unchanged; A depends on the state, so it is rebuilt and exponentiated every T/3 step.
- Interval predictors: "edge" (integrate the period in closed form from the waveform's current at
  the pulse start) gives the best waveform; "average" (Sun et al.'s d2 = 2L<i>/(v_on d T) - d)
  gave the best period means in buck and boost, but needed several predictions per step and was the
  slowest: removed on 2026-12-16 (user). The notes below on it are kept as history.
- **Sun's constraint is continuous**: evaluated once per period and held, it becomes a sampled
  feedback and the phases oscillate apart (buck 3 Ω: -0.89/-0.42/-0.69 A vs exact -0.82 A each).
  Re-predicting 3 times per T/3 step fixes it (`Substeps=3`; 10 and 30 give the same digits).
- At order 0 the products with the current need Sun's correction δ/(T - t_idle) instead of δ/T
  (current terms only); at order >= 1 the waveform itself is zero when idle and needs none.
- Order 6 "edge" costs a third of order 12 with 2-4× its waveform error.

### Implementation
- MATLAB's `expm` costs ~0.3 ms even for 10×10: a degree-18 scaling-and-squaring Taylor
  (`expm_small` in `pwl_step`) gives the same result 5× faster.
- Zero crossings: Newton on e_k' e^{Aτ} z inside a bisection bracket; `fzero` failed on rounding
  at the interval ends (endpoints of equal sign).
- Conventions: `res.IL` of every plant is "toward the load" (i_dir·IL); inside the dcm code the
  currents are physical (LV -> switch node); `gssam_dcm_step` converts to the GSSAM's states (i_dir·IL).
- Duty timing as the model: a profile change applies at the next control update (k·T_ctrl); each
  phase latches at its pulse start (k-1)T/3 + gate delay.
- Run cost (interpreted, before 2026-12-11): the Bidirectional "average" predictor (bisection per
  prediction) was 30-50× slower than in buck/boost; compiled, 1.5-12.8 s per 0.1 s (2.6× "edge" at most). `study.mat` with every
  waveform is 124 MB (results/ is git-ignored).

### Port into the Simulink model (2026-12-10, plants PWL and GSSAM_DCM)
- (Superseded 2026-12-11 by compiling everything, see *Speed*.) One extrinsic call per sample (T_sensor = T/30) costs ~0.4 ms of marshalling (the parameter struct is copied
  every call): 3x the work. Call MATLAB only where the model changes, every h = T/3 (a pulse start): PWL returns
  the step's 10 samples, GSSAM_DCM the sample propagator (Phi, g) that the block applies itself. Same results
  to 1.5e-13 A.
- A Simulink parameter struct cannot hold strings: `dcm_leg` is numeric (gating code, predictor code).
- The study's own dead-time compensation (sign of the last period mean) is gone: the plants get the
  Controller's D_bot / D_top, with its compensation, as Simscape.
- PWL starts where Simscape does (the GSSAM's CCM waveforms at t = 0), so it needs no pre-run.

### Speed (2026-12-11): both plants compiled, GSSAM_DCM cached
- Code generation instead of extrinsic calls: the PWL class became a state struct (`pwl_state`) and
  `pwl_step`, the interval / matrix code fixed-size arrays (8 intervals per phase, numeric predictor).
  PWL: identical results (difference 0), 3.4× faster; GSSAM_DCM: 1e-12 A, 1.5× faster.
- `SimCompilerOptimization` was off (Simulink's default): on, PWL runs 2.2× faster, GSSAM_expint 16 %,
  results identical, cold build 84 s (no longer than before). Now on in the model.
- Persistent state belongs inside the compiled function: passing a 2.6 MB state struct (the
  propagator cache) in and out of it every sample made GSSAM_DCM 3× slower than before.
- In the compiled block, a dense `A*x` beats index loops over A's nonzero blocks (bounds checks on
  every element: 3× slower); and watch `(dt/k)*A*x`, which scales the whole matrix.
- GSSAM_DCM per T/3 step (compiled, order 12): A's blocks 0.25 ms (now only the phase that changed),
  `expm` of the 104×104 Van Loan matrix 1.1 ms, Taylor of e^{A Ts} on the vector ~0.05 ms per sample
  (‖A Ts‖₁ ≈ 2.6, ~30 terms, one step up to 3.5: no digits lost to cancellation). A new set of
  intervals is stepped by Taylor; a set seen twice gets its propagator cached (`expm` once) and then
  costs one matrix-vector product per sample.
- Cache keys need rounding: t mod T differs in the last bits from period to period, so exact keys
  never repeat even in CCM. Rounded to T·2^-30 (5e-14 s): currents within 0.2 µA of exact keys.
  In DCM the predicted extinction keeps moving (~6e-5 T per pulse start in buck 3 Ω while the bus
  settles), so no rounding small enough to keep accuracy makes those keys repeat: there the Taylor
  path is the cost.
- Result (results/old_dcm/benchmark_20261211_001928, per 0.1 s): GSSAM_expint 0.47-0.49 s, PWL 0.59-0.81 s
  (was 4-6 s), GSSAM_DCM 12 "edge" 0.68-5.5 s (was 26-57 s). The exact switched model is now nearly as
  cheap as the default GSSAM and stays cheaper than the harmonic DCM model in every case.

