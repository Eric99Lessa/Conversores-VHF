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
   (and `gssam/docs/index.html` if they belong to the GSSAM).
2. Subsystem files: `half_bridge_3ph`, `sensor_noise`, `PWM_Shifter` (Subsystem References used by
   `interleaved_3ph_converter`). The legacy models (`boost_control`, ...) were deleted on 2026-11-30.
3. **Memory (this PC has 7.6 GB RAM + 2 GB swap; MATLAB crashes when it runs out):**
   - Save after each structural edit.
   - **Only one model open at a time** unless the task needs two (e.g. a top model and the
     subsystem file being edited). Before opening another model, save and `close_system` the
     previous one; close what you opened when done (check `get_param(m, 'Dirty')` first: never
     discard the user's unsaved changes).
   - Prefer `load_system` over `open_system` (no editor window) when only reading or auditing a
     model; open the editor only for the model being edited.
   - Don't open subsystem-reference files (`half_bridge_3ph`, `sensor_noise`, `PWM_Shifter`) on
     their own unless editing them.
   - Keep check simulations short (`p.t_end = 5e-3`); restart MATLAB (`exit`; the MCP server
     starts a new session) before long runs or once it has grown past ~4 GB.
4. Audit:
   ```matlab
   addpath(fullfile(currentProject().RootFolder, "..", ".claude/skills/simulink-diagram-design/scripts"))
   p = converter_params("Boost");          % "Buck"; "Bidirectional" (source on LV; LV="Resistor", HV="DC": on HV)
   simIn = simulate_converter(p, Plant="Simscape", SimulationInputOnly=true);   % or Controller=controller_settings(p, Mode="PI", ...)
   % other plants: Plant="SPS" | "GSSAM" | "GSSAM_expint" (the default; Order=12 by default)
   audit_simulink_model("interleaved_3ph_converter", SimulationInput=simIn)
   audit_simulink_model("half_bridge_3ph")                       % each subsystem file changed
   ```
   Run the loop check in each configuration touched: plants Simscape, SPS, GSSAM, GSSAM_expint; Boost,
   Buck, Bidirectional with the source on LV and on HV; open loop and closed loop (PI, feedback
   linearization, observer on).
5. Project-wide: `run_model_audit` (`Matlab/simulink_audit/`, see its README) regenerates
   `report.md` / `findings.csv` for every model; `open` findings are problems. Exceptions go in
   `accepted_findings.csv` with a reason, only with the user's agreement. Commit the regenerated
   report with the model change.
6. Behaviour-neutral edits: simulate a short run (`p.t_end = 5e-3`) of Boost and Buck before and
   after (each plant touched: `simulate_converter(p, Plant=...)`) and compare
   `res.IL`, `res.V_LV`, `res.V_HV`: they must be identical.

## Signal path and layout

- Top level of `interleaved_3ph_converter`: duty / current reference → **Controller** (inputs
  `d_cmd`, `IL_ref`, `adc`: the feedback enters the lowest port) → **Plant** (central, largest;
  Variant Subsystem on `plant`, `duty` bus in, `meas` bus out) → **Logging**. Sensors
  (`sensor_noise`, flipped) feed back below, right to left, into the Controller as the `adc` bus,
  from the Plant's second output `meas_sensor` (= `meas` in the switching plants; `meas` of the
  averaged outputs `y_dc` in the GSSAM plants).
- Simscape plant: `duty` → **MCPWM** (modulator, variant per mode) → **power stage**
  `half_bridge_3ph` (central, largest) → `meas` Bus Creator → outport. SPS plant: the same MCPWM →
  **Power stage** (`half_bridge_3ph_sps` with LV side / HV side instances of `side_circuit`,
  mask `domain` = "SPS"; powergui Continuous) → `meas`. SPS does not support Connection Labels: lay its lines out so they don't
  cross (one Ground block per device instead of a negative rail).
- GSSAM plant: `duty` → Duty of u → Per-phase PWM latch → bus `inputs` (`d`, `u`) → State update
  (variant: ode45 / Exact step) → GSSAM outputs (logs `y`, `y_dc`, `y_win`; outputs `y`, `y_dc`) →
  GSSAM meas (two identical rows: `meas` from `y`, `meas_sensor` from `y_dc`).
  Each logger that needs the time window has its own Clock + In log window beside it.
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
- Selectors: workspace strings `plant` = "Simscape" | "SPS" | "GSSAM" | "GSSAM_expint" (Plant and State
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
- Gate-driver delay `gate_driver.t_delay` (`gate_driver.sldd`): Simscape Gate Driver blocks read
  `Devices.t_delay`; SPS has no driver model, so its MCPWM's `PWM_Shifter` instances get it as the
  mask parameter `t_gate_delay` (0 in the Simscape MCPWM, which would otherwise count it twice).

## Algebraic loops here

- `interleaved_3ph_converter` has the loop diagnostics set to error. The measurement → controller
  loop is broken physically by `sensor_noise` (discrete RC, forward Euler: no direct feedthrough)
  and the ADC ZOH; keep it that way (no delays added to silence a loop).

## Simscape here

- Simscape plant: `ode23t` (the model's own solver), Simscape network on the global solver (local
  solver off). Don't change without saying so: it changes the results compared in the GSSAM study.
  `simulate_converter` sets the solver of the GSSAM runs (ode45, or fixed-step discrete with step `h`).
- The GSSAM only gets the measured load current as input, never load parameters.

## Docs

- Docs and comments in English. Keep `Matlab/README.md`, `gssam/README.md` and
  `gssam/docs/index.html` in step with model changes.
