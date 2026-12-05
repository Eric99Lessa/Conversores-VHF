# Task Plan: Conversores backlog

Open work of the project (replaces `TODO.md` since 2026-12-05). Item numbers (#N) are kept from
`TODO.md`, so older references ("TODO.md item 2") map to #2 here. Details and evidence of each
item: `findings.md`; finished work: `progress.md`.

## Goal

A validated simulation of the interleaved 3-phase converter (GSSAM + switching plants + firmware
controller) that matches the bench, ready to move control laws to the firmware.

## Next Step

Ask the user what to take next (open: #20 rewrite by the user, untested changes in findings.md, backlog Phase 2).

## Current Phase

Phase 2

## Phases

### Phase 1: Review fixes of the 2026-12-03 change (converters, profiles, model-free)

- [x] AC sources (Generator, Variac) allowed on either side (user, 2026-12-05)
- [x] One list of source circuits (`common/source_circuits.m`)
- [x] `ismember(p.hv_circuit, "DC")`: now `ismember(..., source_circuits())` (covers AC sources on HV)
- [x] TODO.md -> task_plan.md / findings.md / progress.md
- [x] CLAUDE.md trimmed
- **Status:** complete

Deferred: the duty conversion in `control_task` (`model_duty`, the `1 - d_cmd` at the top): the user
will rewrite it later (#20).

### Phase 2: GSSAM at zero current (DCM study)

- [ ] #1 Zero current not modelled (main averaged error after the step); validity flag meanwhile
- [ ] #2 DCM modelling study: buck third interval (d2), Bidirectional A(d_eff, delta), cost, validation
- [ ] #5 Ripple error right after the step rose with the new duties (probably #1/#2)
- [ ] #6 Bidirectional (source HV) residual at R_load = 0.5 Ohm
- [ ] #18 Dead-time edge shift with zero crossings (per-edge model, with #2)
- **Status:** pending

### Phase 3: GSSAM order choice and residuals

- [ ] #3 Agree the threshold of `gssam_order_gain` (order 12 meanwhile)
- [ ] #4 Buck / Bidirectional (source HV) V_LV ripple floor, cause not verified
- [ ] #13 ode45 GSSAM at order 3 worse than exact step
- **Status:** pending

### Phase 4: Placeholder parameters (bench / datasheet)

- [ ] #8 `gate_driver.t_delay` (50 ns block default) -> driver datasheet
- [ ] #9 `p.adc_noise_counts` = 12 -> bench data
- [ ] #10 `diode.Vf`, IGBT `R_on`, component tolerances
- [ ] Generator K_e / R / L; variac / grid impedance
- **Status:** pending

### Phase 5: Simulation and controller

- [ ] #11 Start-up bump (accepted for now)
- [ ] #14 / #19 Dead-time compensation: ramp instead of sign (light load), firmware after bench tests
- [ ] #15 Code Analyzer leftovers (`run_gssam_study`, `plot_gssam_comparison`)
- [ ] #20 Rewrite the duty conversion of `control_task` (user)
- [ ] #21 Rerun the Bidirectional (source LV) GSSAM runs set aside after the latch fix (2026-12-03:
  17 runs in `gssam/results/backup_before_rename_20261203/stale_latch_ic`), then delete that backup (231 MB)
- [ ] #22 Docs: `gssam/docs/index.html` says "low-IGBT duties 0.617 -> 0.383, the boost's" for the
  Bidirectional (source LV) study: the low IGBT goes 0.383 -> 0.617 (that was d_top)
- [ ] #23 `converter_control/results/plant_id_casadi_20261201/plant_id_long.m` (git-ignored) still uses `p.d1`
- [ ] Better averaged rectifier in the CasADi plant (light-load peak charging), if used with the generator
- **Status:** pending

### Phase 6: converter_control folder cleanup (asked 2026-12-05)

- [x] Layout: root = test scripts, `tools/` = helpers (as `gssam/`), `controller/` as is
- [x] One test script, `current_control_test.m`, instead of `control_test` + `compare_current_control` +
  `simulate_controller_casadi` (plant / converters / laws / observers as settings); `tools/step_metrics`
  with both metrics (plant and controller)
- [x] `script_converter_control.m` -> `observers/make_observer_dataset.m` (data in `observers/data/`);
  IL sign fixed (`gssam_leg(p).i_dir`)
- **Status:** complete

### Phase 7: HTML pages (asked 2026-12-05)

- [x] Shared `docs/style.css` + `docs/site.js` and a site bar; GSSAM and control pages use them
- [x] Project page `docs/index.html` (converter, simulation map, studies, status snapshot, folders)
- [x] `Matlab/observers/docs/index.html` (estimation in the controller) and `experiments.html`
- [ ] Folder split of `observers/` (methods used vs experiments): user said pages only for now
- **Status:** complete

### Phase 8: control_task as the firmware (user, 2026-12-05)

- [x] One local function per C function, same names and order as `control.c` (behaviour unchanged, user's choice)
- [x] Laws of `current_control_duty.m` moved in (`duty_cascade`, `duty_fb_lin`, `duty_model_free`); file removed
- [x] Behaviour differences marked "Firmware:" in the code and listed in findings.md
- **Status:** complete

## Key Questions

1. #3: what gain threshold (per Gflop) picks the GSSAM order, and should it scale with the run's cost?
2. #2: should the Controller's dead-time compensation also act on the GSSAM plants? (convention change: ask)

## Decisions Made

| Decision | Rationale |
|----------|-----------|
| Backlog kept in planning-with-files files at the repo root (legacy mode) | user, 2026-12-05: replaces TODO.md |
| AC sources allowed on HV too | user, 2026-12-05: no reason to limit the project; tests use LV |

## Errors Encountered

| Error | Attempt | Resolution |
|-------|---------|------------|
|       |         |            |
