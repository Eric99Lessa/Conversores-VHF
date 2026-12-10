# DCM study – learnings (2026-12-10)

What the DCM study (`run_dcm_study`, results/20261209_233748, page `docs/index.html`) taught, for whoever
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
  5×5 exponentials (Van Loan for the period integrals). 1-3 s per 0.1 s, within 0.4 mA of Simscape.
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
  (`small_expm` in `dcm_exact`) gives the same result 5× faster.
- Zero crossings: Newton on e_k' e^{Aτ} z inside a bisection bracket; `fzero` failed on rounding
  at the interval ends (endpoints of equal sign).
- Conventions: Simscape and GSSAM `res.IL` are "toward the load" (i_dir·IL); the dcm models are
  physical (LV -> switch node): sgn = 2·src_lv - 1.
- Duty timing as the model: a profile change applies at the next control update (k·T_ctrl); each
  phase latches at its pulse start (k-1)T/3 + gate delay.
- Run cost: the Bidirectional "average" predictor (bisection per prediction) is 30-50× slower than
  in buck/boost; `study.mat` with every waveform is 124 MB (results/ is git-ignored).
