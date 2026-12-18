# Pending tests

What was built or changed and never run, in the order to run it. Tick an item with the date and the result, or move a failure to
`task_plan.md`. Details of each (what changed, which cases): `findings.md`, *Untested changes*, by the date or the #N.
Values to measure on the bench (not tests): `BENCH_MEASUREMENTS.md`.

## 1. Emulated bench (PC only: `run_bench_emulator`, page or script)

- [ ] **E1** Feedback linearization in the Buck with `O mkf` (#47): still wanders +-1 A in the 0.3 s study runs (not in the emulator's
  longer holds, 2026-12-18: 7.6-8.3 A for 8 A); with `O kf` / `O none` not usable anywhere
- [ ] **E5** `M pi` with the source off, then on (#105): duty 0 until 5 V, then the PI starts (the emulator's source is always on)
- [ ] **E2** `O mkf` with the generator and the variac
- [ ] **E3** Generator right after Buck runs in the same MATLAB session: failed to compile once, passed later; see if it comes back
- [ ] **E4** AC source on HV (Buck, Bidirectional): not tried here (see S7)

## 2. Firmware build (ESP-IDF; no converter needed)

- [ ] **F1** `idf.py build` for both ESP32s, every `PWM_MODE` used (#85, #97): no errors; app size with Bluetooth under the
  1 MB partition. Only syntax-checked so far

## 3. Boards only (power stage off)

Nothing in the firmware disables the PWM yet (#95): keep the power source off in this whole section.

- [ ] **B1** Flash both; the control ESP32 boots with the Bluetooth memory released (#97)
- [ ] **B2** USB from the script (#85): INFO on the first try, the 921600 baud switch, `M` / `D` / `I` answered
- [ ] **B3** USB from the page (#96): connects (does reopening the port reset the ESP32?), run saved in `results/bench/`, same
  header as the script's CSV
- [ ] **B4** 1 kHz telemetry for 1 min (#85): 1000 frames/s, gaps / duplicates / overruns 0; again with more groups
- [ ] **B5** Control timing (#85): `t_exec_us` and `t_period_us` steady at 1 ms, also with Bluetooth on (#97), no `bad SPI frames`
- [ ] **B10** Gains at `M` (#105): `t_exec_us` peak of that period under 1 ms with `G 32768`; `M pi` with the source off: `Kp_i` 0, duty 0
- [ ] **B6** PWM with a scope: `D` sets the LOW IGBT's duty in Boost and Bidirectional, the high one's in Buck (#20, #85); dead time
  2 us; phases at 0, T/3, 2T/3; `d_bot_*` telemetry equal to the scope's
- [ ] **B7** Profile on the board (#85, #96): the points applied at their times (compare `_commands.csv` with `d_bot_*`), also with
  the browser tab in the background
- [ ] **B8** Unplug and replug the USB mid-run (#96): the file ends cleanly, the page reconnects
- [ ] **B9** Bluetooth (#97): pairing with the PIN, page and script (`/dev/rfcomm0`), frames/s and gaps at the default groups and with
  more, the client dropped mid-run and reconnected

## 4. Converter powered

Before this section: decide on the safety stop (#95). `D 0` is not a stop in complementary mode, where it keeps the high IGBTs on.
Start at a low source voltage, load at or below 5 Ohm, with a way to cut the source by hand.

- [ ] **P1** ADC noise, converter off, then at a fixed duty (#9, `BENCH_MEASUREMENTS.md` row 2): decides burst or DMA sampling (#86)
- [ ] **P2** Open loop, small duty steps from 0: signs and scales of every current and voltage against a meter
- [ ] **P3** `duty_step`, compared with the same run on the emulator. Emulator at 12 V: 37 A peak per phase at duty 0.6
- [ ] **P4** Current loop (PI): a small `I` step, then `il_ref_steps`; `IL_ref` follows the profile (#85)
- [ ] **P5** `duty_staircase`, only if the source, load and inductors take it: on the emulator at 12 V it peaked at 54 A per phase
  at duty 0.8
- [ ] **P6** Derivatives (#40, #41): `x_dot_model_Vc` follows `x_dot_V_HV` in closed loop
- [ ] **P7** Plant and load identification (`PLANT_ID_ON`, `LOAD_ID_ON`, #42), one at a time, open loop first; never run
- [ ] **P8** Voltage loop (`VOLTAGE_CTRL_PI_EQ`): not before its design (#43); never run

## 5. Simulation

- [ ] **S2** Discrete model-free control on Buck and Bidirectional (#26): `model_free_study.m` with `convs` in `current_control_test.m`
- [ ] **S3** Default observer (model Kalman with the load ID) in closed loop on Buck / Bidirectional (Boost, DC source: run 2026-12-18)
- [ ] **S4** Triangle plant after the `Plant / Sampled` split: `SideSolver="Fixed"` and `SourceOperatingPoint=true`, 5 ms Boost
  generator run before and after (git)
- [ ] **S5** `simulacao_gerador.slx` after its new layout (#94): same `Iout` and `Vout` as before (git)
- [ ] **S6** Variac placeholders on Simscape, SPS and CasADi: one 5 ms Boost run each
- [ ] **S7** Generator / variac on HV: Simscape stopped at 4.9 us (zero crossings, cause unknown); PWL not run
- [ ] **S8** PWL / GSSAM_DCM closed loop with feedback linearization and the observers, against Simscape

Options nobody uses yet (other `dcm_quantum`, `merge_from`, Savitzky-Golay order 2, ...) stay only in `findings.md`: test them the
first time they are used.

## 6. Pages (a click each, in a normal browser)

- [ ] **W1** Night / Day button: changes the theme and is kept on the next page
- [ ] **W2** Observers page, Filter study: the 1 / 2 kHz and burst / DMA buttons change the tables and figures

## Done

- 2026-12-18 **S1** full control rerun on PWL with "MF discrete" (#80): 48 runs, 9.4 min, control page updated; F linear with the variac still
  runs away (#81)
- 2026-12-18 both controller codes on PWL, GSSAM_expint, CasADi, SPS and Simscape, three converters, `kf` and `mkf`: open loop and PI match
- 2026-12-18 observers (`O none|kf|mkf`) on the emulated bench, Buck / Boost / Bidirectional, switched with the PI running: ALL PASS
- 2026-12-18 emulated bench, one simulation per converter and source (results: `findings.md`, *Emulated bench: every mode and its speed*):
  cyclical staircase with *From start*, PNGs in `<run>_images/`; profile stopped midway from the page and from the script; the script's
  `F` list and folders; every telemetry group for 60 s; 308 s run (memory flat, at real time) and the page's 300 s limit (fed
  directly with 310 s of data); Buck, Bidirectional, generator, variac: commands, clamps, profiles, telemetry pass; PI holds the
  reference except in the Buck; feedback linearization run, not usable with `O kf`. Found and fixed: PWL hang in the Bidirectional

- 2026-12-18 (user's emulator runs): `run_bench_emulator` starts `serve.py`; page's *Simulation* runs, `_commands.csv` and PNGs saved in
  `results/emulator/`; `duty_step` and the first `duty_staircase` (0 to 0.8) run by profile button, 2746 and 27760 rows, 0 missing
