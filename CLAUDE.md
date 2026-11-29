# Conversores – notes for Claude Code

Interleaved 3-phase DC-DC converter (IGBT half-bridge legs, ESP32 controller): MATLAB/Simulink models,
GSSAM study, control design, and the firmware. Folder overview: `Matlab/README.md`; GSSAM:
`Matlab/gssam/README.md` and `Matlab/gssam/docs/index.html`.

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
  Subsystem references (`half_bridge_3ph`, `sensor_noise`, `PWM_Shifter`) are shared with `boost_control.slx`:
  changing them changes that model too.
- Component values come from data dictionaries (`Matlab/components/*.sldd`), never hard-coded in blocks.

## Converter conventions (decided, don't revisit without new data)
- One switching test model, `Matlab/simulink/interleaved_switching.slx`, on the power stage
  `half_bridge_3ph.slx` (the hardware: IGBT + antiparallel diode legs, LV/HV bus capacitors). The workspace
  string `converter` = "Boost" | "Buck" | "Bidirectional" selects the LV/HV side variants (source or load),
  the Controller's duty logic and the MCPWM variant. `simulate_switching` sets it from `p`.
- Duty convention: `p.d0`/`p.d1` are the main switch's duty (low IGBT in boost, high IGBT in buck); in
  bidirectional mode d = d_top, d_bot = 1 - d.
- The ESP32 MCPWM in complementary mode drives the LOW IGBT on output A (its pulse starts the period); the
  high gate is the complement, with dead time 2 µs (`PWM_DEADTIME_RED/FED = 20`). The simulation reproduces
  this, so the bidirectional GSSAM uses `switch_mode = 1` (NC: u = low IGBT, duty 1 - d).
- Phase order (firmware and simulation): U at 0, V at T/3, W at 2T/3.
- Dead-time compensation (`D_top = d - sign(IL)*t_dead/T`) exists only in the simulation's Controller. Not in
  the firmware until bench tests (would need a ramp instead of sign, a calibrated magnitude, and the model /
  observer fed with the uncompensated d).
- The GSSAM only ever gets the measured load current as input, never load parameters.
- Measurements: continuous, noiseless signals for logging/ripple; the controller sees them through
  `sensor_noise` (continuous RC, no direct feedthrough, which breaks the algebraic loop) + ZOH (ADC).

## Firmware (`Firmware/`, ESP-IDF 4.4)
- Modes in `main/config.h` (`PWM_MODE_BOOST/BUCK/COMPLEMENTARY`); keep the simulation's Controller and MCPWM
  matching `control.c` / `pwm.c`.
- `idf.py` does not run on this machine (broken Python env). Syntax-check with xtensa-gcc using the flags in
  `Firmware/build/compile_commands.json` (its paths point to the old folder
  `/home/eric/Documents/Poli/VHF/Conversores`; map them), once per `PWM_MODE`.

## Simulink diagram layout (the user's style)
- Main signal path in one row, left to right: command → Controller → MCPWM (modulator) → power stage →
  measurement bus → logging.
- The power stage is the central, largest block.
- Physical (Simscape) elements sit beside the physical ports they connect to, flipped so their ports face
  them (sources/loads, Solver Configuration).
- Feedback paths run right to left below the main path, with their blocks flipped (e.g. Sensors).
- Utilities (Clock, t_end, progress printer) above the main path, out of the signal flow.
- Outputs/logging at the right end, below the main path.
- Signals between subsystems travel on named buses (`meas`, `adc`, `duty`); Bus Creators/Selectors as tall
  as the ports they collect, right next to that block.
- Inside subsystems: inports left, outports right; Bus Selector right after the inport, Bus Creator right
  before the outport; constants/mode parameters below the main computation; several sinks stacked at the
  right edge.
