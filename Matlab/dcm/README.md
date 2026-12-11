# dcm/ – DCM plants and study

Two plants of `simulate_converter` (`simulink/interleaved_3ph_converter.slx`) with the phase currents
reaching zero (buck/boost diode blocking, Bidirectional dead-time intervals) and the dead time, and
the study (2026-12-09, ported 2026-12-10) that compares them with Simscape. Ideal DC source and
resistor load only so far (side circuits and `LoadCurrent` give an error). Page: `docs/index.html`
(bilingual, theory, articles, results). Learnings: `LEARNINGS.md`; open items `task_plan.md` #28–#32.

- `Plant="PWL"`: exact event-driven switched model (Plant / PWL, MATLAB Function `PWL converter`):
  every h = T/3 `pwl_step` moves the state (`pwl_state`) over the step and returns the `meas`
  samples every `T_sensor`. Starts where Simscape does (the GSSAM's CCM waveforms at t = 0).
- `Plant="GSSAM_DCM"`: the GSSAM variant with State update / DCM step: `gssam_dcm_step`, every
  `T_sensor`, steps the harmonic state; every h (or `DCMSubsteps` times per h) it predicts the
  intervals (`DCMPredictor` = "edge" | "average" | "ccm") and rebuilds the blocks of the phase that
  changed. A set of intervals seen for the first time is stepped by the Taylor series of e^{A Ts}
  on the state vector; one seen again gets its propagator (one `expm`) cached, so a periodic
  steady state costs one matrix-vector product per sample. `Order=0` is the averaged model. Starts
  at its "ccm" steady state (`dcm_steady_state`).
- Both run compiled inside their MATLAB Function blocks (code-generation compatible, no MATLAB
  calls during the run) and get the Controller's gate duties with its dead-time compensation
  (`t_dead` on, as Simscape).

| File | Content |
|---|---|
| `run_dcm_study.m` | the study: every case, every model through `simulate_converter`; `results/<stamp>/` (metrics.csv, study.mat, figures), `docs/img/` with `docs = true`; Simscape runs cached in `reference/` (git-ignored) |
| `pwl_state.m`, `pwl_step.m` | PWL: initial state; one step h (matrix exponentials between gate edges and zero crossings, samples every `T_sensor`) |
| `gssam_dcm_step.m`, `gssam_dcm_state.m` | GSSAM_DCM: one sample (intervals, per-phase matrices, propagator cache, Taylor step); its persistent state |
| `dcm_steady_state.m` | GSSAM_DCM initial state |
| `dcm_cases.m` | the seven cases (buck R 1/3/5 Ω step up, boost 5 Ω step down, Bidirectional HV 1/5 Ω, LV 5 Ω) |
| `dcm_leg.m` | numeric description for both plants (a Simulink parameter): circuit values, five conduction states of a leg (LOW±, HIGH±, IDLE) as linear equations |
| `dcm_gates.m` | gate intervals of one period from the written duty (Low, High, Complementary with dead time) |
| `dcm_harmonic_matrices.m`, `dcm_phase_matrices.m` | the harmonic-balance matrices of the intervals; the blocks of one phase (order-0 Sun correction) |
| `dcm_intervals.m` | the three interval predictors for one phase and one period |
| `benchmark_dcm_plants.m` | execution time of GSSAM_expint, GSSAM_DCM and PWL on the seven cases (`TimingRuns`), with the study's accuracy; `results/benchmark_<stamp>/` |
| `dcm_period_means.m`, `dcm_plot_case.m` | period means; figures |

Run: `openProject("Matlab/Conversores.prj")`, then `run_dcm_study` (Simscape references ~10 min
the first time; the models ~11 min, mostly the compiles of the plants). `benchmark_dcm_plants` ~10 min.
Run time per 0.1 s (2026-12-11, results/benchmark_20261211_001928): GSSAM_expint 0.47-0.49 s, PWL 0.59-0.81 s,
GSSAM_DCM 12 "edge" 0.68-5.5 s (~5 s in DCM, where the intervals never repeat), Simscape 15-93 s.
