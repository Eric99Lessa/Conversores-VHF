# Task Plan: Conversores backlog

Open work only. Finished items: `task_plan_completed.md` (same numbers #N); details and evidence: `findings.md`; done log:
`progress.md`; tests to run: `PENDING_TESTS.md` (details: `findings.md` -> *Untested changes*). Phases 1-15 are the old grouping, kept there.

## Goal

A validated simulation of the interleaved 3-phase converter (GSSAM + switching plants + firmware
controller) that matches the bench, ready to move control laws to the firmware.

## Next Step

1. #80, the control page's full rerun (its data predates the IGBT delays and the device drops).
2. On the bench: ADC noise (#9), which decides the sampling (#86), and the first telemetry run (#85).

## Current Phase

Phase A

## Phases

### Phase A: Control

- [ ] #80 Control page data: full rerun of `current_control_test` on PWL with "MF discrete" (the page's runs are of
  2026-12-09, before the IGBT delays and device drops)
- [ ] #47 (2026-12-18: solved with the model-based KF in Boost / Bidirectional, +-1 A left in the Buck; findings *Observers in the
  firmware*. Open: the gains with the other observers) FL poorly damped at 1 kHz in both codes (wanders ±2 A about the reference with noise, 0.9 A swing
  without; FL + plant ID unstable): gains / design check. Recheck first: measured before the device drops (#73)
- [ ] #81 Model-free F linear with the variac runs away at the switch (duty 0.31 -> 0.77, ~72 A peak, 730-820 % overshoot;
  findings *Full control rerun at the shared point*). Last seen 2026-12-09
- [ ] #43 Voltage loop design (VOLTAGE_CTRL_PI_EQ gains are placeholders, Kp_V = 0: feed-forward only); the
  simulation's Controller has no voltage loop (matches the firmware with VOLTAGE_CTRL_OFF)
- **Status:** pending

### Phase B: Observer and identification

- [ ] #82 Load identification on its own: the load current reads ~7 % low (G 0.16-0.18 S instead of 0.2 S); variac at 2 kHz
  converges to a constant-current load (G ~ 0); variac + rectifier model +1.6 A at 4 kHz; process noise tuning
- [ ] #83 Plant identification on its own (separate algorithm, user 2026-12-06); it drifts with the FL (#47)
- [ ] #84 Model-based Kalman with the block average as its measurement (the DMA mean's 0.5 ms lag modelled), if DMA is chosen (#86)
- **Status:** pending

### Phase C: Plants

- [ ] #78 GSSAM_DCM load-side V ripple error 30 % (boost) / 26 % (Bidirectional, source LV) at every order, against
  GSSAM_expint's 1.1 % and its own 1.1 % in the buck (results/order_*_dcm_20261216_*). Guess, not checked: the 21 mOhm ESR is
  missing from its output voltage. Then redo its order study (user, 2026-12-16)
- [ ] #51 GSSAM_DCM with the ZIP load: its DCM -> CCM jump inside each falling constant-duty hold comes 0.3-0.5 ms early; whole
  run 0.12 A RMS, max 1.1 A (PWL 8.5 mA). Left: a slight DCM bias (edge predictor at the boundary, or the order). History:
  findings and progress 2026-12-15
- [ ] #53 GSSAM_DCM final IL ripple error 0.32 % in CCM against GSSAM_expint's 0.26 % at the same order (PWL's part solved)
- [ ] #87 CasADi plant, generator below ~1.4 A (pulsed conduction: its no-load voltage is ~5 % low); only if used there
  (the variac's light load is modelled since 2026-12-07)
- **Status:** pending

### Phase D: Bench and datasheets

How to measure each value: `BENCH_MEASUREMENTS.md`.
- [ ] #9 `p.adc_noise_counts` = 12 (guess) -> bench data
- [ ] #8b `gate_driver.t_delay` (50 ns block default) -> the SKYPER 42 LJ's own Technical Explanation (not in `Documentação`,
  which has only the adapter board's: no propagation delay). Board defaults that matter: interlock off (2 us if R22 is fitted),
  digital input filter (adds delay). The board is made for SEMITRANS 3 modules (ours: SKiM450): confirm it is the bench's
- [ ] #88 Variac / grid impedance (placeholders R 20 mOhm, L 30 uH since 2026-12-09)
- **Status:** waiting for the bench

### Phase E: Firmware

- [ ] #85 First run on the ESP32s of the telemetry and the 2026-12-10 fixes (#33-#42), and of the complementary `D` command
  (low IGBT since 2026-12-16, #20)
- [ ] #86 Choose the sampling, burst or DMA mean, once the ADC noise is measured (#9: burst wins the current up to 12 counts, DMA
  mean at 24); if DMA: ESP32 continuous ADC mode, ADC1, 40 kHz x 5 channels (a multiple of f_PWM, >= 2 readings per period)
- [ ] #37 MCPWM resolution 1 MHz timer = 50 ticks (2 % duty steps, truncated): choose 10 or 160 MHz;
  quantize in the simulation too? (findings *MCPWM duty resolution*)
- [ ] #95 Safety stop (user, 2026-12-17): a firmware command that disables the MCPWM outputs (no such command today; `D 0` +
  `M open` is not one: in complementary mode d_bot = 0 keeps the high IGBT on), a Stop button in `Firmware/web/bench.html` and
  `serial_telemetry.py`, then interlocks (limits in the firmware, link-loss timeout). The page's limits are only a typing guard
- [ ] #98 Firmware update over Bluetooth (OTA; flow agreed with the user 2026-12-17): the image over #97's SPP link to the
  communication ESP32, PWM disabled first (#95). For the communication ESP32: written to its spare OTA slot (`esp_ota_write`),
  reboot. For the control ESP32: relayed over the existing SPI link in acknowledged chunks with CRC (flash writes stall the
  slave), written to its own spare slot, reboot; no hardware change (the board has no wire to its EN / IO0 / UART). Both:
  partition table with `otadata` + two ~960 KB app slots (2 MB flash; app with BT to be measured), the image's role
  (`COMMS_MODE`) checked, rollback on (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`), "Update firmware" in `bench.html`. The first
  OTA-capable firmware goes in by cable
- [ ] #89 Kalman load identification in the firmware (it has Adam); the model-based Kalman itself is there since 2026-12-18 (#104)
- **Status:** pending

### Phase F: Pages, figures, models

- [ ] #69 Other figure scripts on the standard plot functions (compare_filters, compare_dma_noise,
  current_control_test with plot_control_results, pi_design_sweep, rectifier_average_model)
- [ ] #90 Signal conditioning page `docs/signal_conditioning.html`: empty skeleton (user, 2026-12-08); to cover the sensors,
  the resistor / op-amp / RC conditioning circuit, the microcontroller and the PWM generation circuit
- [ ] #91 Photo labels to confirm with the user: capacitor (6) = LV bus at the rectifier output, blue parts = current sensors
- [ ] #93 Observer experiments page (`observers/docs/experiments.html`): not now (user, 2026-12-14)
- **Status:** pending

## Decisions Made

| Decision | Rationale |
|----------|-----------|
| Backlog kept in planning-with-files files at the repo root (legacy mode) | user, 2026-12-05: replaces TODO.md |
| AC sources allowed on HV too | user, 2026-12-05: no reason to limit the project; tests use LV |
| Filter: model-based Kalman + Kalman load identification; + rectifier source model with the variac | user, 2026-12-08: lowest current step error at every source and rate (observers page "Best options"); the rectifier model removes the variac's 360 Hz ripple. Reopened by Phase 11 (remains the default meanwhile) |
| Observer study remake: generator + variac only, 1 / 2 kHz, burst / DMA mean, ADC / KF / KF + load ID / KF + source model + load ID, values and derivatives; per-signal Kalman and block algebraic out | user, 2026-12-08: what works with the generator works with DC (1 kHz sensor RC); the variac is bench-only and may get its own observer; 4 / 5 kHz gained nothing before |

## Errors Encountered

| Error | Attempt | Resolution |
|-------|---------|------------|
|       |         |            |
