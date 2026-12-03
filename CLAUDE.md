# Conversores – notes for Claude Code

Interleaved 3-phase DC-DC converter (IGBT half-bridge legs, ESP32 controller): MATLAB/Simulink models,
GSSAM study, control design, and the firmware. Folder overview: `Matlab/README.md`; GSSAM:
`Matlab/gssam/README.md` and `Matlab/gssam/docs/index.html`; control: `Matlab/converter_control/README.md` and
`Matlab/converter_control/docs/index.html` (keep it up to date with the control laws and tests).

Coding style for every change: @AGENTS.md

## How the user works
- Explain each change (what, where, why) before making it when it is a design choice; propose the minimal
  option first. Ask before any decision that changes the physics or the user's conventions (e.g. never swap
  device types or invert a convention silently).
- Commit only when asked; the user commits and pushes to `main`. Docs (README, `docs/index.html`) are kept
  up to date with each change.
- Docs and code comments in English.

## MATLAB
- Always open the project first: `openProject("Matlab/Conversores.prj")`. Add new files with the project API
  (`addFile`, `removeFile`) so project checks (`runChecks(currentProject)`) keep passing.
- Simulink edits: model_edit tools; save after each structural edit (MATLAB can crash on this machine).
  Subsystem references (`half_bridge_3ph`, `sensor_noise`, `PWM_Shifter`) are separate files used by
  `interleaved_3ph_converter`.
- Low memory (7.6 GB RAM): MATLAB crashes when it runs out. Keep only one Simulink model open at a time
  unless the task needs more; save and close a model before opening the next, `load_system` (no editor)
  when only reading/auditing, close what you opened when done. Short check runs; restart MATLAB before
  long runs.
- Component values come from data dictionaries (`Matlab/components/*.sldd`), never hard-coded in blocks.

## Converter conventions (decided, don't revisit without new data)
- One test model, `Matlab/simulink/interleaved_3ph_converter.slx`: Controller → Plant → `meas` → Logging,
  Sensors → `adc` back to the Controller. The workspace string `plant` = "Simscape" | "SPS" | "GSSAM" |
  "GSSAM_expint" selects the Plant variant: the switching model on the power stage `half_bridge_3ph.slx`
  (the hardware: IGBT + antiparallel diode legs, LV/HV bus capacitors; Simscape), the same with
  Specialized Power Systems blocks (`half_bridge_3ph_sps.slx`, `simulate_converter(p, Plant="SPS")`),
  or the GSSAM (ode45 / exact step), all with the same `duty` → `meas` interface. Four converter cases
  (`common/converter_mode.m`): the orientation `p.converter` = "Boost" | "Buck" (source on LV or HV)
  times the gating, single switch or complementary (`converter_params(..., Bidirectional=true)`); case
  names "Boost", "Buck", "BoostBidirectional", "BuckBidirectional". The model itself sees no case
  (since 2026-12-02): workspace strings `lv_side`, `hv_side` = "Source" | "Load" (side variants; the
  source is a measured voltage) and `gating` = "Low" | "High" | "Complementary" (MCPWM variant: the
  firmware's PWM_MODE_BOOST / BUCK / COMPLEMENTARY); `IL0` as measured (LV -> switch node). The Controller's
  mode is the workspace number `pwm_mode`, the firmware's three modes (0 boost, 1 buck, 2 complementary;
  since 2026-12-03 no mode 3): where the load is goes in `ctrl.load_hv` (the firmware fixes it per mode:
  LV only in buck; the complementary mode with the load on LV, the bidirectional buck, is simulation
  only, by application choice), and `ctrl.ref_sign` converts the reference from the source -> load
  direction (results) to the controller's (measured, flipped only in the buck mode). `simulink/simulate_converter.m` (every plant: `Plant=`, default `"GSSAM_expint"`; `Order=` for the GSSAM, default 12) sets
  both from `p`. Every converter simulation goes through it, including `Plant="CasADi"` (the firmware
  controller in a MATLAB loop on the averaged model, CVODES; no Simulink). Closed-loop results carry `res.est`
  (what the controller used every T_ctrl, logged by the Controller as `x_est` / `duty`; `LogWindows=[0 t_end]` keeps
  the GSSAM's ripple over the whole run).
- Bus quantities are named by side, never in/out: `V_LV`, `V_HV`, `C_LV`, `C_HV` (`common/bus_sides.m`).
  Boost orientation: source on LV, load (capacitor state) on HV; Buck orientation: source on HV, load on
  LV (single switch or bidirectional alike). `p` has
  only the source side's voltage (`p.V_LV` or `p.V_HV`) and both capacitances; results have `V_LV` and `V_HV`.
- Duty convention: `p.d0`/`p.d1` are the main switch's duty (low IGBT in boost, high IGBT in buck); in
  bidirectional mode (either orientation) d = d_top, d_bot = 1 - d. The bidirectional boost's defaults
  are 1 - 0.383 / 1 - 0.617 (the single boost's low-IGBT duties).
- The ESP32 MCPWM in complementary mode drives the LOW IGBT on output A (its pulse starts the period); the
  high gate is the complement, with dead time 2 µs (`PWM_DEADTIME_RED/FED = 20`). The simulation reproduces
  this: the bidirectional GSSAM's u is the low IGBT, duty 1 - d; in the buck orientation that needs
  `switch_mode = 1` (NC), in the boost orientation it is the single boost's u (`switch_mode = 0`).
  The GSSAM itself is one leg model (`gssam/gssam_leg.m`, since 2026-12-02): `src_lv` (source side; the
  source is not modelled, its voltage is a measured input), `i_dir` (current direction, picks the
  conducting diode in CCM; current states i_dir*IL) and `u_low` (which IGBT u drives), derived from `p`.
  Next stages (agreed): the model's selectors are done (sides + firmware gatings, 2026-12-02); still to
  do: `p` without the four cases (`p.converter`). Controller with the firmware's three modes since
  2026-12-03. Side circuits (2026-12-03): `lv_side` "Generator" (3-phase
  generator + diode rectifier, `generator.sldd` / `rectifier.sldd`, values as given in
  `generation_system`, to be revised), "Variac" (the same circuit and blocks, with the grid through a
  3-phase variac: `variac.sldd`, 220 V line-line / 127 V phase, 60 Hz (Brazil), ideal source, R = L = 0
  as decided; fixed position `p.variac_ratio`, default 12 V no-load rectified; both read the struct
  `ac_source` from `simulate_converter`) and "ZIP" on either side (`simulink/+side_circuits/zip_load.ssc`:
  constant conductance + current + power, I and P parts conductances below V_min), from
  `converter_params(..., SourceCircuit="Generator" | "Variac", LoadCircuit="ZIP")`. All circuits live in one
  shared file, `simulink/side_circuit.slx` (mask `circuit`, `V_dc`): the Simscape plant's LV / HV
  side, and the GSSAM plant's Inputs u / Circuits (since 2026-12-03): the GSSAM gives the circuits
  V_load(t) and the converter's source-bus current (y = C(t)*x, ripple included) and gets back the
  averages over each GSSAM step of V_src and I_load; the GSSAM keeps its own step, the circuits run
  on ode23t or a Simscape local solver (`simulate_converter` `SideSolver`). SPS plant: the same
  file with mask `domain` = "SPS" (SPS blocks; its ZIP load reads the bus voltage through the lag
  `p.sps_zip_tau` = T/30, since the SPS network has direct feedthrough). CasADi plant: averaged
  models (ZIP law; generator + rectifier as an averaged diode bridge with commutation overlap).
- Phase order (firmware and simulation): U at 0, V at T/3, W at 2T/3.
- Gate-driver propagation delay `gate_driver.t_delay` (`components/gate_driver.sldd`, 50 ns placeholder =
  the Simscape block default, until the real driver's datasheet value): every switching edge comes that
  long after the PWM edge, in every plant. Simscape: the Gate Driver blocks of `half_bridge_3ph`
  (`Devices.t_delay`); SPS: the `PWM_Shifter` mask parameter `t_gate_delay` of its MCPWM (exact PWM
  edges; a Transport Delay on the gates is not, it lands on the next solver step); GSSAM: pulses start
  at t_i + `p.t_gate_delay` (`gssam_matrices`, field `t_delay` of its parameter struct), plus
  `p.t_dead_shift` (= `t_dead`) in the bidirectional boost: in CCM its compensated low pulse is
  `t_dead` late (the dead-time compensation fixes the width, not the position). CCM only.
- Dead-time compensation (`D_top = d - sign(IL)*t_dead/T`) exists only in the simulation's Controller, and
  only with the Simscape plant (`t_dead = 0` for a GSSAM plant, which has no dead time). Not in
  the firmware until bench tests (would need a ramp instead of sign, a calibrated magnitude, and the model /
  observer fed with the uncompensated d).
- The GSSAM only ever gets the measured load current as input, never load parameters.
- Measurements: continuous, noiseless signals for logging/ripple; the controller sees them through
  `sensor_noise` (RC filter, discrete: exact for its input held over `p.T_sensor = T/30`, short enough to
  average the switching ripple like the analog filter; no direct feedthrough, which breaks the algebraic
  loop; then the ADC noise, variance of one reading / `p.adc_samples` as the firmware averages readings)
  + ZOH (ADC). The Plant's second output `meas_sensor` is what the Sensors filter: `meas` itself for
  Simscape / SPS; for the GSSAM plants `meas` from the averaged outputs `y_dc` (no ripple, so the RC
  steps at `T/p.sensor_spp_gssam` = T/3; at T/3 the instantaneous ripple would alias into a ~0.1 A
  offset of IL). Controller and Sensors are discrete, so the exact-step GSSAM (step T/3, the duty-latch
  period) runs on a fixed-step discrete solver.

## Firmware (`Firmware/`, ESP-IDF 4.4)
- Modes in `main/config.h` (`PWM_MODE_BOOST/BUCK/COMPLEMENTARY`); keep the simulation's Controller and MCPWM
  matching `control.c` / `pwm.c`.
- `idf.py` does not run on this machine (broken Python env). Syntax-check with xtensa-gcc using the flags in
  `Firmware/build/compile_commands.json` (its paths point to the old folder
  `/home/eric/Documents/Poli/VHF/Conversores`; map them), once per `PWM_MODE`.

## Simulink models: always use the Simulink skills
- **Before creating, editing, rearranging or reviewing any `.slx` file, load both project skills**
  (in `.claude/skills/`), alongside the MathWorks `building-simulink-models` /
  `arranging-simulink-layouts` skills:
  - `simulink-diagram-design`: general diagram rules, project-independent (signal flow left to right,
    feedback below, naming, buses, no algebraic loops, no literals, hierarchy, Simscape placement;
    based on the MAB guidelines) and the audit script `scripts/audit_simulink_model.m`.
  - `conversores-simulink`: this project's conventions (Controller → Plant (MCPWM → `half_bridge_3ph`, or
    the GSSAM) → `meas` path, `plant` variants, LV/HV sides, U/V/W phases, `meas`/`adc`/`duty` buses, `p` and component dictionaries,
    side and gating variants, shared subsystem files, how to run the checks here).
- Validate first, prettify after: while a model change is still being tested (works? accurate? fast
  enough?), keep it functional only; spend time on layout, crossings and labels only once the method is
  accepted (then before committing).
- Finish every model edit with the audit (including the algebraic-loop check with
  `SimulationInput=simulate_converter(p, Plant=..., SimulationInputOnly=true)` for each plant touched:
  `"Simscape"`, `"SPS"`, `"GSSAM"`, `"GSSAM_expint"`) and `model_check`; fix new
  findings, report pre-existing ones. No algebraic loops: models set the loop diagnostic to error.
- Project-wide audit: `Matlab/simulink_audit/` (`run_model_audit` writes `report.md` / `findings.csv`;
  status `open` = something wrong; exceptions only in `accepted_findings.csv`, with a reason and the
  user's agreement). Rerun it after model changes and commit the report with them.
- The legacy models (`boost_control` and the subsystems only it used) were deleted on 2026-11-30; they are
  in git history. All converter work goes in `interleaved_3ph_converter`.
