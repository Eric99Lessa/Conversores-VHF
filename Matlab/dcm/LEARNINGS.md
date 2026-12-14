# DCM study – learnings (2026-12-10)

What the DCM study (`run_dcm_study`, results/20261209_233748, rerun through the plants in results/20261210_185227, page `docs/index.html`) taught, for whoever
ports it to the project's GSSAM or extends it. Open work: `task_plan.md` Phase 12 (#28–#32).

## Physics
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

## Modelling
- An exact event-driven switched model is cheap for this circuit: 5 states, a few events per period,
  5×5 exponentials (outputs sampled every T/30; period means from the samples). 1-3 s per 0.1 s interpreted, 0.6-0.8 s compiled (2026-12-11), within 0.4 mA of Simscape.
  It is the better reference for model studies than Simscape (minutes, compile included).
- The GSSAM generalizes to DCM by replacing the PWM signal by one indicator function per conduction
  interval (Q0 = δ/T, Qk = e^{-jkωα}(1 - e^{-jkωδ})/(j2πk)); idle intervals drop out. The states
  are unchanged; A depends on the state, so it is rebuilt and exponentiated every T/3 step.
- Interval predictors: "edge" (integrate the period in closed form from the waveform's current at
  the pulse start) gives the best waveform; "average" (Sun et al.'s d2 = 2L<i>/(v_on d T) - d)
  gives the best period means in buck and boost.
- **Sun's constraint is continuous**: evaluated once per period and held, it becomes a sampled
  feedback and the phases oscillate apart (buck 3 Ω: -0.89/-0.42/-0.69 A vs exact -0.82 A each).
  Re-predicting 3 times per T/3 step fixes it (`Substeps=3`; 10 and 30 give the same digits).
- At order 0 the products with the current need Sun's correction δ/(T - t_idle) instead of δ/T
  (current terms only); at order >= 1 the waveform itself is zero when idle and needs none.
- Order 6 "edge" costs a third of order 12 with 2-4× its waveform error.

## Implementation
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

## Port into the Simulink model (2026-12-10, plants PWL and GSSAM_DCM)
- (Superseded 2026-12-11 by compiling everything, see *Speed*.) One extrinsic call per sample (T_sensor = T/30) costs ~0.4 ms of marshalling (the parameter struct is copied
  every call): 3x the work. Call MATLAB only where the model changes, every h = T/3 (a pulse start): PWL returns
  the step's 10 samples, GSSAM_DCM the sample propagator (Phi, g) that the block applies itself. Same results
  to 1.5e-13 A.
- A Simulink parameter struct cannot hold strings: `dcm_leg` is numeric (gating code, predictor code).
- The study's own dead-time compensation (sign of the last period mean) is gone: the plants get the
  Controller's D_bot / D_top, with its compensation, as Simscape.
- PWL starts where Simscape does (the GSSAM's CCM waveforms at t = 0), so it needs no pre-run.

## Speed (2026-12-11): both plants compiled, GSSAM_DCM cached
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
- Result (results/benchmark_20261211_001928, per 0.1 s): GSSAM_expint 0.47-0.49 s, PWL 0.59-0.81 s
  (was 4-6 s), GSSAM_DCM 12 "edge" 0.68-5.5 s (was 26-57 s). The exact switched model is now nearly as
  cheap as the default GSSAM and stays cheaper than the harmonic DCM model in every case.
