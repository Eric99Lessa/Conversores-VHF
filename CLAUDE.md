# Conversores – notes for Claude Code

Interleaved 3-phase DC-DC converter (IGBT half-bridge legs, ESP32 controller): MATLAB/Simulink models,
GSSAM study, control design, firmware. Start from `Matlab/README.md`. HTML pages: project page `docs/index.html`
(shared `docs/style.css`, `docs/site.js`, site bar in every page) and one per study: `Matlab/plant_models/docs/index.html` (Plant Models: every plant's
accuracy and time, links to `gssam.html`, `sossam.html`, `dcm.html`, `triangle.html` in the same folder),
`Matlab/observers/docs/index.html` (Observers), `Matlab/converter_control/docs/` (Current Control Laws; one page per controller: `pi.html`, `fblin.html`, `model_free.html`),
`Matlab/generation_system/docs/` (Generation Subsystem), `Matlab/observers/docs/load_id.html` (Load Identification);
not in the site bar: `Matlab/observers/docs/experiments.html`,
`docs/signal_conditioning.html` (skeleton). Keep them up
to date with the code and results. How to write them (bilingual EN / PT-BR, derivations, widgets, checks in headless
Chrome): `docs/README.md`.

## How the user works
- Coding style and reviews: the ponytail plugin (`/ponytail`, `/ponytail-review`). Slides and
  presentations: the frontend-slides skill.
- Backlog and session state: planning-with-files at the repo root (`task_plan.md` open items #N, `task_plan_completed.md` finished ones,
  `findings.md` details, `progress.md` done log). Update them with each piece of work.
- Explain each design choice (what, where, why) before making it; minimal option first. Ask before
  anything that changes the physics or a convention below (never swap device types or invert a sign
  silently).
- Test what the task needs (the cases the user runs and the checks below), not every path a change
  opens: a change in a case nobody asked for (e.g. a circuit on a side the tests never use) goes
  untested into `findings.md` → *Untested changes* (what, which cases, how to check it), and what should be run into
  `PENDING_TESTS.md` (tick it with the date and result).
- Commit only when asked (the user pushes to `main`). Docs (READMEs, `docs/index.html`) updated with each
  change. Docs and comments in English.

## MATLAB
- `openProject("Matlab/Conversores.prj")` first; add / remove files with the project API so
  `runChecks(currentProject)` passes.
- 7.6 GB RAM, MATLAB crashes when it runs out: one Simulink model open at a time (`load_system` to read),
  save after each structural edit, close what you opened, short check runs, restart before long runs.
- Component values come from the data dictionaries (`Matlab/components/*.sldd`), never hard-coded.
- Every saved image through the standard plot functions (`Matlab/common/plot/`: `new_figure`, `plot_signals`,
  `save_figure`; widths, colours, sizes only there, labels and titles as inputs): Simscape / references black,
  each plant its fixed colour (position in `plant_names`), other series in MATLAB's default order. No
  dedicated figure scripts: a study draws its own figures (user, 2026-12-14). Choices of #69 (user, 2026-12-18): filters a row each
  over the whole run, one image per ADC sampling, dashed = no prefilter, ripple in gray.
- Speed in MATLAB Function blocks: compiled code, not `coder.extrinsic` in a per-sample path (fixed-size arrays,
  no strings in parameter structs); large state in a `persistent` inside the called function, never passed through
  the block; the model's `SimCompilerOptimization` is on (PWL 2.2x faster, results identical). Time A/B in one
  session: the cores run at 0.4-0.9 GHz on the charger.

## Converter conventions (decided; don't revisit without new data)
Details in `Matlab/README.md` and the `conversores-simulink` skill.
- One test model, `Matlab/simulink/interleaved_3ph_converter.slx`; every simulation goes through
  `simulink/simulate_converter.m` (`Plant=` "Simscape" | "SPS" | "PWL" (default since 2026-12-16) | "Triangle" | "GSSAM" | "GSSAM_expint" |
  "GSSAM_DCM" | "CasADi"). PWL / GSSAM_DCM (`Matlab/plant_models/`, one flat folder for every plant): DCM and dead time, every source / load circuit and LoadCurrent, as the GSSAM.
  Triangle: averaged model + the ripple of the period shapes, CCM / DCM, dead time per edge.
- Dead time in every Simulink plant (user, 2026-12-15): Simscape, SPS, PWL, Triangle, GSSAM_DCM per edge; GSSAM /
  GSSAM_expint as a duty correction of u (CCM, sign by the power flow: `igbt_timing` gssam_ext), so their T/3 instants
  stay the only events. CasADi: as the GSSAM (duty correction, #75). The compensation is the block *Dead-time compensation* between the
  Controller and the Plant (`dead_time_compensation.m`, `p.dead_time_comp`): off by default, as on the bench (the
  integrator absorbs the dead time); on only in plant comparisons (`model_cases`) (user, 2026-12-15).
  Adding it there changes every GSSAM result and study: ask first (user, 2026-12-10).
- `converter_params(conv, LV=, HV=)`: `p.converter` = "Boost" | "Buck" | "Bidirectional" is the gating
  (the firmware's PWM modes 0/1/2: low IGBTs, high IGBTs, complementary); `p.lv_circuit` / `p.hv_circuit`
  one source (`source_circuits`: "DC", "Generator", "Variac") and one load ("Resistor", "ZIP"). The
  source side sets the power flow (`converter_mode(p).flow`): Boost needs it on LV, Buck on HV,
  Bidirectional either (source on HV: simulation only). Names: `run_name(p)`.
- Simscape / SPS runs are saved and reused by `simulate_converter` (`simulink/run_cache.m`, `Matlab/reference_runs/`):
  studies call it directly, no own caches. `Refresh=true` after changing the Simscape / SPS variants inside the
  top model, `simulate_converter` or the Controller's open-loop path (not in the key).
- Bus quantities by side, never in/out: `V_LV`, `V_HV`, `C_LV`, `C_HV` (`bus_sides`).
- Bus capacitor ESR: `p.ESR` = `capacitor.ESR` = 21 mΩ (datasheet) on every bus except one fed by a rectifier (Generator,
  Variac): there 0, because it stalls Simscape's solver (user, 2026-12-15; `simulate_converter` `ESR_bus` = [LV HV] for the
  Simscape / SPS power stage; the averaged plants' ESR is on the load side, never a rectifier). Fixed-step local solvers
  were tested and not adopted (findings *ESR option 5*). Every plant supports p.ESR > 0 (`gssam_esr`, `esr_products`).
- Duty `p.d0` = the switched IGBT's: low IGBT in Boost and Bidirectional (d_top = 1 - d; the firmware's
  complementary duty_cmd too since 2026-12-16, user: no conversion anywhere), high IGBT in Buck. Tests are profiles:
  `p.duty_profile` (`duty_profiles`), `ctrl.IL_ref_profile` (`controller_settings(..., IL_ref=, t_ref=)`).
- MCPWM output A drives the LOW IGBT; dead time 2 µs; phases U at 0, V at T/3, W at 2T/3.
- IGBT switching delays in every plant (`p.t_on_delay` 328 ns, `p.t_off_delay` 910 ns: gate driver placeholder 50 ns +
  the SKiM450GD126D datasheet's times; `igbt_timing`): pulses 0.58 us longer, dead time effectively 1.42 us. Devices from the
  same datasheet: IGBT 1.0 V (`p.VI`) + 2.5 mOhm, diode 1.1 V + 3.9 mOhm. Dead-time compensation
  (simulation only, outside the Controller) of the effective dead time (`t_dead_comp`, 1.42 us); not in the firmware.
- Integrator start: bumpless preload only in `control_task.m`; the firmware starts at 0 (as on the bench,
  user 2026-12-10). Anti-windup in both: conditional integration (`integrator_free`), never a strict range test.
- Observers (firmware `observer.c`, `observer_type_t`, command `O none|kf|mkf`; simulation `Observer` / `ObserverMethod`): none,
  model-free Kalman per signal (boot default, Q = 100x the first values in both codes: user 2026-12-18), model-based Kalman.
- Firmware gains: computed in `gains.c` when the control mode changes, from `calibration.h` and the source voltage; equal to
  `current_control_gains`. The emulated bench runs the firmware as flashed: nothing of it set from MATLAB (user, 2026-12-18).
- The GSSAM gets the measured load current (or the side circuits' averages), never load parameters.
- Placeholder values awaiting the bench: `BENCH_MEASUREMENTS.md` (update it when one is measured).
- Measurements: noiseless `meas` for logging; the controller sees `sensor_noise` (discrete RC at
  `p.T_sensor`, ADC noise / `p.adc_samples`) + ZOH. No algebraic loops (diagnostic = error).

## Firmware (`Firmware/`, ESP-IDF 4.4)
- Modes in `main/config.h`; keep the simulation's Controller and MCPWM matching `control_step.c` / `pwm.c`.
- `idf.py` does not run here: syntax-check with xtensa-gcc and the flags of
  `Firmware/build/compile_commands.json` (paths point to `/home/eric/Documents/Poli/VHF/Conversores`;
  map them), once per `PWM_MODE`.
- The control core is hardware-free (`main/control_step.c`; `control.c` is the ESP32 glue) and runs in the
  simulation as a MEX: `simulate_converter(..., ControllerCode="Firmware")`. After changing it, compare with
  `control_task.m` (`findings.md`, *Code comparison on every plant*: how).

## Simulink models
- Before touching any `.slx`, load the skills `simulink-diagram-design` and `conversores-simulink`
  (plus MathWorks `building-simulink-models` / `arranging-simulink-layouts`).
- Validate first, prettify after (layout and labels only once the method is accepted).
- Always check the prints: regenerate them (`simulink/prints/export_model_prints`) after a model change and look at every changed
  image, also when the audit is clean (user, 2026-12-16).
- Finish with the audit (algebraic-loop check per plant touched, via
  `simulate_converter(p, Plant=..., SimulationInputOnly=true)`), `model_check`, and
  `Matlab/simulink_audit/run_model_audit` (commit its report; exceptions only in
  `accepted_findings.csv` with the user's agreement).
