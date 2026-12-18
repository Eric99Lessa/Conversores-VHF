# Bench measurements pending

Simulation values that are guesses, datasheet fits or defaults, and what to measure on the bench to
replace them. When one is measured: put the value where the "Where" column says, note the date and
the method here (move the row to *Done*), and rerun the studies it affects. Related backlog items:
`task_plan.md` Phase D (#8b, #9, #88) and `findings.md` → *Placeholder parameters*.

## Pending

| # | Quantity | Value now (source) | Where | Affects |
|---|----------|--------------------|-------|---------|
| 1 | Variac + grid series R and L per phase, output side, at the test positions | R 20 mΩ, L 30 µH: estimate, 3–8 % short-circuit impedance at the test point (2026-12-09) | `components/build_component_dictionaries.m` (variac entry) and `components/variac.sldd` | Variac runs: bus ripple, loaded voltage, variac position of the control test, controller variac model (R in `var_R`; L left out) |
| 2 | ADC noise per channel (IL, V_LV, V_HV), counts std of one reading | 12 counts (guess; was 3 until 2026-12-03) | `common/converter_params.m` `p.adc_noise_counts` | Observer choice (burst vs DMA mean), every closed-loop result |
| 3 | Gate-driver propagation delay (the IGBT's own delays are in `igbt.sldd` from its datasheet since 2026-12-15) | 50 ns (Simscape block default) | `components/gate_driver.sldd` `t_delay` | Every plant (edge shift, on top of the IGBT delays) |
| 4 | Switch-leg voltage error from the dead time vs current (2 µs dead time) | sign compensation in the simulation only | `control_task` dead-time compensation; firmware later | Dead-time compensation magnitude and shape (ramp at light load) |
| 5 | Converter IGBT on-resistance and diode forward drop | SKiM450GD126D datasheet (2026-12-15, 25 °C typ): IGBT 1.0 V + 2.5 mΩ, diode 1.1 V + 3.9 mΩ; a bench check at our 5–15 A, where the curves bend | `components/igbt.sldd`, `components/diode.sldd`, `p.VD` | Duty at a given current, controller's `VD` (plant ID) |
| 6 | Phase inductors: L at 0 / 25 / 50 / 75 A, winding R (DC and at 20 kHz), mismatch between phases | IT 80-75: 80 µH ±10 % (datasheet), R estimated from the datasheet; core loss not modelled | `components/estimation/estimate_inductor_IT80_75.m` → `inductor_IT80_75.sldd`; `component_deviation` | Current ripple, phase balance, FL gains |
| 7 | Bus capacitors C_LV, C_HV and their ESR | 12 mF each (nominal), ESR 21 mΩ (datasheet; 0 on a rectifier-fed bus in the models) | `components/capacitor.sldd` | Voltage ripple, rectifier ripple (with the AC sources), observer model |
| 8 | Rectifier (VUO110-12NO7) forward drop at 2–3 currents, warm | Vf 0.79 V + R_on 3.3 mΩ (the datasheet's equivalent circuit for simulation, #24, 2026-12-15) | `components/rectifier.sldd` | Loaded voltage of the generator and the variac |
| 9 | Generator: EMF constant, pole pairs (electrical frequency at a known rpm), R, L vs current | K_e 5.4 V/krpm phase, R 1.94 mΩ, L 77 µH (~60 µH at 45–70 A), 5 pole pairs assumed (2023 test report) | `components/generator.sldd` | Generator runs, controller's rectifier model |
| 10 | Engine speed range: real idle and the speed held under load | idle 1800 rpm (`p.rpm_min`), tests at 3000 rpm | `common/converter_params.m`, `current_control_test.m` `rpm_gen` | Generator voltage of every test |
| 11 | Sensor chain: analog RC cutoff per channel, gains and offsets | 1 kHz RC (`p.f_sensor`), `calibration.h` slopes | `common/converter_params.m`, `Firmware/main/calibration.h` (tools: `Matlab/bench_tests/`) | Observers, control delay |
| 12 | Load resistor actual value (hot) | 2.5 Ω in the control test (bench limit ≤ 5 Ω) | `current_test_point` (from V_HV_of); `Firmware/main/calibration.h` `R_LOAD_nom` (1 Ω) | Operating point of the tests; the firmware's PI gains |

## How to measure

1. **Variac impedance.** Either:
   - *Load test*: at the test position, read the DC bus with no load and with a known DC load current
     (scope on the bus for the mean and the ripple). The drop minus the bridge's 2 × Vf gives
     R_eq = ΔV / I; the length of the diode conduction pulses (current probe on one AC line) gives L.
   - *AC short-circuit test*: short the variac output (3 phases) through ammeters, raise the position
     until 30–40 A flows, record line voltage V, current I and power P: per phase R = P / (3 I²),
     X = sqrt((V_ph / I)² − R²), L = X / (2π·60).
   Repeat at two or three positions (the leakage changes with the brush position).
2. **ADC noise.** Converter off, sensors at fixed inputs (0 A, a fixed bus voltage): log a few thousand raw
   readings per channel, burst and DMA; std in counts. Then with the converter switching at a fixed
   duty (switching noise).
3. **Gate-driver delay.** Scope the PWM pin and the gate–emitter voltage; delay to the threshold.
4. **Dead-time effect.** Fixed duty, sweep the load current through zero; switch-node mean voltage vs current.
5. **IGBT / diode drops.** Pulse a known current through one leg; V_CE(sat) and diode V_F at 2–3 currents.
6. **Inductors.** LCR meter at 20 kHz for L (small signal) and R; L vs DC bias from the current ripple slope at
   known V and duty.
7. **Capacitors.** LCR meter (C and ESR at 20 kHz and at 360 Hz).
8. **Rectifier.** DC current through two diodes in series at 20 / 50 / 100 A, after warming.
9. **Generator.** Open-circuit line voltage and frequency at 3 speeds (K_e, pole pairs); DC R between lines;
   L from a short-circuit test at low speed.

## Done

(none yet)
