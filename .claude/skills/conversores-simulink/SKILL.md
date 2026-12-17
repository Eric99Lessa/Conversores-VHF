---
name: conversores-simulink
description: Conventions specific to the Conversores project's Simulink models (Matlab/*.slx) — interleaved converter signal path, LV/HV side naming, U/V/W phases, meas/adc/duty buses, p and component dictionaries, converter variants, shared subsystem files, simulate_converter checks. Use together with simulink-diagram-design (the general rules) whenever creating, editing, rearranging or reviewing a model in this repository.
---

# Conversores Simulink conventions

Load **`simulink-diagram-design` first**: it holds the general rules (layout, naming, buses,
algebraic loops, parameters, hierarchy, Simscape) and the audit script. This skill only adds what is
specific to this project. The reference model is `Matlab/simulink/interleaved_3ph_converter.slx`.

## Workflow in this project

1. `openProject("Matlab/Conversores.prj")` first. New model files go in with the project API
   (`addFile`), then `runChecks(currentProject)`; add them to the table in `Matlab/README.md`
   (and `plant_models/docs/gssam.html` if they belong to the GSSAM), a row in `Matlab/simulink_audit/model_notes.csv`
   (what it is for), and its new prints to the project (`export_model_prints`, then `addFile` / `removeFile` on the PNGs).
   A model's run variables are set by the script that runs it (`setVariable`), never typed into its dialogs: e.g.
   `rectifier_test`'s DC voltage `V_src0`, set by `rectifier_average_model.m` (user, 2026-12-17).
2. Subsystem files: `half_bridge_3ph`, `half_bridge_3ph_sps`, `sensor_noise`, `PWM_Shifter`, `side_circuit`, `source_bus`
   (Subsystem References used by `interleaved_3ph_converter`). The legacy models (`boost_control`, ...) were deleted on 2026-11-30.
3. **Memory (this PC has 7.6 GB RAM + 2 GB swap; MATLAB crashes when it runs out):**
   - Save after each structural edit.
   - **Only one model open at a time** unless the task needs two (e.g. a top model and the
     subsystem file being edited). Before opening another model, save and `close_system` the
     previous one; close what you opened when done (check `get_param(m, 'Dirty')` first: never
     discard the user's unsaved changes).
   - Prefer `load_system` over `open_system` (no editor window) when only reading or auditing a
     model; open the editor only for the model being edited.
   - Don't open subsystem-reference files (`half_bridge_3ph`, `sensor_noise`, `PWM_Shifter`, `source_bus`) on
     their own unless editing them.
   - Keep check simulations short (`p.t_end = 5e-3`); restart MATLAB (`exit`; the MCP server
     starts a new session) before long runs or once it has grown past ~4 GB.
4. Audit:
   ```matlab
   addpath(fullfile(currentProject().RootFolder, "..", ".claude/skills/simulink-diagram-design/scripts"))
   p = converter_params("Boost");          % "Buck"; "Bidirectional" (source on LV; LV="Resistor", HV="DC": on HV)
   simIn = simulate_converter(p, Plant="Simscape", SimulationInputOnly=true);   % or Controller=controller_settings(p, Mode="PI", ...)
   % other plants: Plant="SPS" | "PWL" (the default since 2026-12-16) | "Triangle" | "GSSAM" | "GSSAM_expint" (Order by default gssam_order(plant, p.converter), since 2026-12-16) | "GSSAM_DCM"
   audit_simulink_model("interleaved_3ph_converter", SimulationInput=simIn)
   audit_simulink_model("half_bridge_3ph")                       % each subsystem file changed
   ```
   Run the loop check in each configuration touched: plants Simscape, SPS, PWL, Triangle, GSSAM, GSSAM_expint, GSSAM_DCM; Boost,
   Buck, Bidirectional with the source on LV and on HV; open loop and closed loop (PI, feedback
   linearization, observer on).
5. Project-wide: `run_model_audit` (`Matlab/simulink_audit/`, see its README) regenerates
   `report.md` / `findings.csv` for every model; `open` findings are problems. Exceptions go in
   `accepted_findings.csv` with a reason, only with the user's agreement. Commit the regenerated
   report with the model change.
6. Prints: after changing a model in `Matlab/simulink/`, regenerate its prints (`export_model_prints("<model>")`,
   `Matlab/simulink/prints/`; for the `generation_system` models, `print`) and **always open and check them**, every changed
   one (general skill, *Always check the prints*); commit them with the model. The project page shows the top-level one.
7. Checks that an edit changed nothing, by kind of edit (user, 2026-12-16):
   - **Layout only** (positions, sizes, line routes, names shown or hidden): compare every block's connections
     (`PortConnectivity`) and dialog parameters before and after, plus one short PWL run (Boost, `p.t_end = 5e-3`).
     No runs on the other plants, and no loop check: `run_model_audit(LoopConfigs=false)`.
   - **A block, parameter or connection changed**, result meant to stay the same: short runs of Boost and Buck before and
     after on each plant touched (`simulate_converter(p, Plant=...)`); `res.IL`, `res.V_LV`, `res.V_HV` must be identical.
     Then the full `run_model_audit`, with the loop check.
   - **A structural move** (general skill, *Check*): `simulate_converter` names blocks by path in two places: `SideSolver="Fixed"`
     (`setBlockParameter` on `Plant/<PWL|Triangle>/Source bus/Source/Circuits/Solver ...`) and the source operating point
     (`source_op_roots`: `SourceOperatingPoint=true`, `p.src_op`). Run those three on PWL besides Boost / Buck. A variant
     block inside a referenced file adds its own level to the path (`Source bus/Source/Circuits`), and `setBlockParameter`
     reaches a block inside a Subsystem Reference instance (checked 2026-12-16: PWL `SideSolver="Fixed"` identical).
     Example: the `Plant / Sampled` split (2026-12-16), baseline from the old model shadowed on the path (`findings.md`).

## Signal path and layout

- Top level of `interleaved_3ph_converter`: duty / current reference → **Controller** (inputs
  `d_cmd`, `IL_ref`, `adc`: the feedback enters the lowest port) → **Plant** (central, largest;
  Variant Subsystem on `plant`, `duty` bus in, `meas` bus out) → **Logging** (same top and height as the Plant: `meas` straight, `adc` from below). Sensors
  (`sensor_noise`, flipped) feed back below, right to left, into the Controller as the `adc` bus,
  from the Plant's second output `meas_sensor` (= `meas` in the switching plants; `meas` of the
  averaged outputs `y_dc` in the GSSAM plants).
- Simscape plant: `duty` → **MCPWM** (modulator, variant per mode) → **power stage**
  `half_bridge_3ph` (central, largest) → `meas` Bus Creator → outport. SPS plant: the same MCPWM →
  **Power stage** (`half_bridge_3ph_sps` with LV side / HV side instances of `side_circuit`,
  mask `domain` = "SPS"; powergui Continuous) → `meas`. SPS does not support Connection Labels: lay its lines out so they don't
  cross (one Ground block per device instead of a negative rail).
- GSSAM plant: `duty` → Duty of u → Per-phase PWM latch → bus `inputs` (`d`, `u`) → State update
  (variant: ode45 / Exact step / DCM step) → GSSAM outputs (logs `y`, `y_dc`, `y_win`; outputs `y`, `y_dc`) →
  GSSAM meas (two identical rows: `meas` from `y`, `meas_sensor` from `y_dc`).
  Each logger that needs the time window has its own Clock + In log window beside it.
- PWL and Triangle plants (`Plant / PWL`, `Plant / Triangle`: same layout, one MATLAB Function each: `PWL converter`,
  `plant_models/pwl_step`; `Triangle converter`, `plant_models/tri_step`, parameter `tri_p`): `duty` → Select duty (`D_bot`,
  `D_top`) → the converter block (steps from one sample to the next, every `T_sensor`) → `meas` Bus Creator → `meas` and
  `meas_sensor`. Source bus (the shared file `source_bus.slx`; its variant block `Source`, on `gssam_inputs`:
  `DC source (no circuit)` ("Constant": DC source with a resistor load or LoadCurrent), or `Circuits`, the side circuit driven by
  the converter's `V_load`, `I_into_src`) → `u of the last sample` (Unit Delay T_sensor: the plant moves from
  t - T_sensor to t with that sample's inputs; it breaks the loop through the Simscape network) →
  the converter block. Layout: the feedback runs below, right to left (Source bus and Unit Delay face left); the Source bus's inports
  are numbered I_into_src 1, V_load 2 (its variant choices match them by name), so the converter block's outputs 6 / 7 reach it
  without crossing. Its u = [V_src; VD; I_load]: V_src always, I_load only with a ZIP load or LoadCurrent
  (`pwl_p.current_load` / `tri_p.current_load`, resistor removed). A field of a parameter struct changed inside the block makes its sizes variable for
  code generation: carry run-time values in the persistent state (`s.V_src`) instead. Its parameter
  `pwl_p` (`dcm_leg`), and `gssam_p.dcm` of the DCM step, are numeric structs (no strings in a
  Simulink parameter). Both DCM blocks run their code compiled (code-generation compatible, no
  `coder.extrinsic`): keep the `plant_models/` runtime code (`pwl_*`, `gssam_dcm_step`, `dcm_*`, `tri_*`) fixed-size and string-free, and keep large state persistent
  inside the called function (passing it in and out every sample copies it).
- `Plant` choices: one column of equal blocks, Simscape, SPS, PWL, Triangle, GSSAM (switching, then averaged models; user, 2026-12-16). A new
  plant goes in that column (general skill, *Variant Subsystems*), as does a new choice of State update, MCPWM,
  Source (`source_bus`) or Inputs u. The MCPWM exists three times (Simscape; SPS turn-on and turn-off): same layout in all.
- LV side / HV side subsystems (source or load) sit left of the power stage, each level with the
  physical port it connects to; the Solver Configuration beside the LV connection.
- Utilities above the main path, each right above the block it feeds (Clock and `t_end` next to
  the Progress printer / Controller that use them), not gathered in a corner.
- No crossing lines: e.g. order Bus Creator / Selector elements as the ports they face.
- Inside `half_bridge_3ph`: gate-signal split top left, the three legs U, V, W stacked top to
  bottom with identical internal layout, LV side left, HV side right, outputs at the right edge
  through local Goto/From (`V_LV`, `V_HV`, `IL_U..W`, `I_LV`, `I_HV`). Physical nodes reached
  from across a leg use Connection Labels (`HV`, `LV`, `SW_U..W`: the gate driver's emitter
  reference to the switch node), so no physical line crosses the leg.

## Names

- **Bus quantities by side, never in/out**: `V_LV`, `V_HV`, `C_LV`, `C_HV`, `I_LV`, `I_HV`
  (`common/bus_sides.m`). The source side comes from the side circuits of `p` (`p.lv_circuit`,
  `p.hv_circuit`); converters "Boost" (source on LV), "Buck" (on HV), "Bidirectional" (either).
- Phase currents `IL` (vector) and `IL_U`, `IL_V`, `IL_W`; phases **U, V, W** in that order
  (U at 0, V at T/3, W at 2T/3, as the firmware). Leg blocks `High U`, `Low U`, `L_U`,
  `Enable U`, `Gate driver high U`; gate tags `D_Utop`, `D_Ubot`.
- Buses: `meas` (continuous, noiseless measurements), `adc` (what the controller sees: through
  `sensor_noise` + ZOH), `duty` (`D_bot`, `D_top`), `inputs` (GSSAM: `d`, `u`). The `meas`
  element names are the result fields of `simulate_converter` (`res.V_HV`, ...); every plant
  produces the same `meas` (conventions of `half_bridge_3ph`).
- Duty: `d` is the switched IGBT's duty (low IGBT in the Boost and the Bidirectional, d_top = 1 − d
  in the Bidirectional; high IGBT in the Buck); MCPWM output A drives the LOW IGBT.

## Parameters and data

- Component values: data dictionaries `Matlab/components/*.sldd`, linked through
  `components.sldd` (`use_components(p)`, per-phase `deviation` from `component_deviation`).
- Run values: `p` (`converter_params`), plus the variables `simulate_converter` sets
  (`plant`, `lv_side`, `hv_side`, `gating`, `pwm_mode`, `ctrl`, `t_dead`, `T_pwm`, `duty_profile`, `IL_ref_profile`, `IL0`, `V_LV0`, `V_HV0`, `ac_source`, `zip_load`; for the GSSAM
  also `gssam_p`, `x0`, `I_load_ts`, `log_windows`). Values derived for blocks are
  computed in the script (e.g. `gssam_p.u_src`, `gssam_p.h`, `gssam_p.T_phase`), not in dialogs.
- Selectors: workspace strings `plant` = "Simscape" | "SPS" | "PWL" | "Triangle" | "GSSAM" | "GSSAM_expint" | "GSSAM_DCM" (Plant and State
  update variants), `lv_side`, `hv_side` = "Source" | "Load" (resistor), plus "Generator"
  (3-phase generator + diode rectifier), "Variac" (the same blocks fed by the 220 V / 60 Hz
  grid through a variac, `variac.sldd`; source values in the workspace struct `ac_source`) and "ZIP" (ZIP load, `+side_circuits/zip_load.ssc`),
  from `p.lv_circuit` / `p.hv_circuit` ("DC" -> "Source", "Resistor" -> "Load"). Every circuit is in one shared file,
  `simulink/side_circuit.slx` (mask parameters `circuit`, `V_dc`), instanced as the Simscape plant's
  LV side / HV side (`lv_side`, `hv_side`) and, in the GSSAM plant, as Inputs u / Circuits / Source
  side and Load side (`source_circuit`, `load_circuit`; `gssam_inputs` = "Constant" | "Circuits":
  the GSSAM's input u from constants or from the circuits, coupled through V_load(t) and the
  converter's source-bus current, averaged back over each GSSAM step; `simulate_converter`
  `SideSolver` = "Variable" | "Fixed"). Capacitor deviation on every side that is not "Source";
  logging and `gating` = "Low" | "High" | "Complementary" (MCPWM variant: the
  firmware's three PWM modes); `IL0` is as measured (LV -> switch node); the Controller reads the
  number `pwm_mode` (the firmware's 0 boost, 1 buck, 2 complementary) and `ctrl.load_hv`,
  `ctrl.ref_sign` (load side, reference direction). All set from `p` by `simulate_converter`
  (`common/converter_mode.m`).
- Accepted literals (e.g. in `half_bridge_3ph`) are listed with their reasons in
  `Matlab/simulink_audit/accepted_findings.csv`.
- `1*(n_phases >= k)` in the phase-enable constants is the one expression left in a dialog.
- IGBT switching delays (`p.t_on_delay`, `p.t_off_delay` = `gate_driver.t_delay` + the IGBT's td_on + tr/2 /
  td_off + tf/2, `igbt.sldd`; `common/igbt_timing.m`): Simscape Gate Driver blocks read `Devices.t_on` (tHigh) /
  `Devices.t_off` (tLow); SPS has no driver model: `Plant / SPS` builds the gates twice, `MCPWM, turn-on delay` and
  `MCPWM, turn-off delay` (`PWM_Shifter` mask `t_gate_delay` = p.t_on_delay / p.t_off_delay), and ORs them
  (`On OR off delay`, max) so each IGBT conducts from rising edge + t_on to falling edge + t_off (the Simscape
  MCPWM's shifters stay at 0, else the delay counts twice). PWL / GSSAM_DCM / Triangle: shifted period, longer
  pulse, shorter effective dead time (`dcm_leg`); GSSAM: `Duty of u` adds `gssam_p.d_ext` (the delays, and in the
  complementary gating the dead time as a duty: - i_dir*t_dead_eff/T, CCM).
- Dead-time compensation: the top-level block `Dead-time compensation` between the Controller and the Plant (inputs
  `duty_ctrl` = the Controller's duty bus and `adc`; MATLAB Function `Compensation` calling
  `converter_control/controller/dead_time_compensation.m`; logs `duty`, the written duties). Its parameter
  `t_dead_comp` (`simulate_converter`: `igbt_timing(p).t_comp`, the effective dead time when `p.dead_time_comp`,
  complementary gating; else 0). The Controller (`control_task`) writes the duties as the firmware, no compensation.

## Compile time (measured 2026-12-09, GSSAM_expint, Controller with the model Kalman filter)

- Compiling the Controller's `control_task` code dominates a run: 130-190 s each time it is rebuilt,
  vs ~0.2-60 s of solver time. It is rebuilt when a **non-tunable** parameter it reads changes.
- `ctrl` is a **tunable** parameter of `Controller/Control logic` (since 2026-12-09): new gains, another
  law, observer settings or Burst <-> DMA reuse the build (compile ~1 s after the first run of the
  session). Results equal the non-tunable build within 6e-14 A. A tunable struct cannot hold text:
  `simulate_converter` passes `ctrl` without `name` / `observer_name` (`res.ctrl` keeps them). Keep
  new `ctrl` fields numeric or logical, or leave them out of the model's copy the same way; don't make
  `ctrl` non-tunable again.
- The build does not survive a MATLAB restart: the first run of a session costs ~2 min (cold:
  openProject 14-27 s + compile 84-110 s), the following ones ~1 s.
- `SimCompilerOptimization` is on (since 2026-12-11; Simulink's default is off): identical results,
  PWL 2.2× and GSSAM_expint 16 % faster, cold build 84 s (not longer). Leave it on. Batch the runs of a study in one
  session; the "restart before long runs" rule costs one build.
- Still non-tunable: `p` (Controller, Sensors, Duty/IL_ref update, logging, Progress), `gssam_p`,
  `log_windows`, the DMA scan's `n_block` / `n_IL`. Changing them rebuilds; they hold sizes and
  structure, so leave them so.
- **Fast Restart: not used.** It gains < 1 s per run once `ctrl` is tunable, needs the run's solver
  settings applied to the model first (a SimulationInput cannot change `SolverType` under it), errors
  on a Burst <-> DMA switch, and silently ignores a changed `p` (only a warning): a new operating
  point would run with the old one.
- **Model reference: not used.** A referenced Controller would still rebuild on every non-tunable
  change, Simscape networks cannot cross the boundary, bus ports need `Simulink.Bus` objects, and it
  breaks the one-test-model convention. Code reuse ("reusable function") gains nothing: the
  expensive block exists once. Accelerator modes add build time.
- Timing per run: `res.init_time` (compile), `res.exec_time` (solver), `res.sim_time`
  (`simulate_converter`).

## Algebraic loops here

- `interleaved_3ph_converter` has the loop diagnostics set to error. The measurement → controller
  loop is broken physically by `sensor_noise` (discrete RC, forward Euler: no direct feedthrough)
  and the ADC ZOH; keep it that way (no delays added to silence a loop).

## Simscape here

- Bus capacitor ESR (`capacitor.ESR` = 21 mOhm since 2026-12-15): `half_bridge_3ph` mask ESR = `ESR_bus` ([LV HV], set by
  `simulate_converter`: 0 on a bus fed by a rectifier, which stalls the solver), the SPS instance's mask parameter `ESR`
  (RC branches); the side circuits' `C_src` keep r = 1e-6.
  The averaged plants add it in code (`gssam_esr`, `gssam_bus`): the GSSAM outputs and the coupling block read `d` and
  the load current (the previous GSSAM step's average) for it.
- Simscape / SPS also log on a T/`p.sw_log_spp` grid (`OutputOption` AdditionalOutputTimes, set by
  `simulate_converter`): the ripple comparison reads Simscape between those points.

- Simscape plant: `ode23t` (the model's own solver), Simscape network on the global solver (local
  solver off). Don't change without saying so: it changes the results compared in the GSSAM study.
  `simulate_converter` sets the solver of the GSSAM runs (ode45, or fixed-step discrete with step `h`).
- With a Generator or Variac source, `simulate_converter` sets adaptive zero-crossing location on every plant but SPS (#77,
  user 2026-12-15): the Simscape diode bridge (the Simscape plant's, or the averaged plants' source circuit) chatters at
  its zero crossings and stops the run with the datasheet Vf; adaptive leaves runs that already ran unchanged to the
  digit. SPS (own diodes) runs without it. DC-source runs keep the model's settings.
- The GSSAM only gets the measured load current as input, never load parameters.

## Docs

- Docs and comments in English. Keep `Matlab/README.md`, `plant_models/README.md` and
  `plant_models/docs/gssam.html` in step with model changes.
