# dcm/ – DCM modelling study

Standalone study (2026-12-09): the converter's phase currents reaching zero (buck/boost diode
blocking, Bidirectional dead-time intervals), modelled two ways and compared with Simscape.
Ideal DC source and resistor load only; the project's GSSAM and Simulink model are unchanged.
Page: `docs/index.html` (bilingual, theory, articles, results). Learnings: `LEARNINGS.md`; open items
`task_plan.md` #28–#32.

| File | Content |
|---|---|
| `run_dcm_study.m` | the study: every case, every model; `results/<stamp>/` (metrics.csv, study.mat, figures), `docs/img/` with `docs = true` |
| `dcm_cases.m` | the seven cases (buck R 1/3/5 Ω step up, boost 5 Ω step down, Bidirectional HV 1/5 Ω, LV 5 Ω) |
| `dcm_leg.m` | five conduction states of a leg (LOW±, HIGH±, IDLE) as linear equations |
| `dcm_gates.m` | gate intervals of one period (Low, High, Complementary with dead time and its compensation) |
| `dcm_exact.m` | exact event-driven switched model: matrix exponentials between gate edges and zero crossings |
| `dcm_harmonic.m` | harmonic (GSSAM) model with one indicator per conduction interval; predictors "ccm", "edge", "average" |
| `dcm_harmonic_matrices.m` | the harmonic-balance matrices of the intervals (order-0 Sun correction) |
| `dcm_intervals.m` | the three interval predictors for one phase and one period |
| `dcm_reference.m` | Simscape run per case through `simulate_converter`, cached in `reference/` (git-ignored) |
| `dcm_period_means.m`, `dcm_plot_case.m` | period means; figures |

Run: `openProject("Matlab/Conversores.prj")`, then `run_dcm_study` (Simscape references ~10 min
the first time, the models ~20 min).
