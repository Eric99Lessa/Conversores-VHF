# Conversores – interleaved 3-phase DC-DC converter

Interleaved 3-phase bidirectional DC-DC converter (IGBT half-bridge legs, 80 µH per phase, 20 kHz, ESP32 controller at
1 kHz) between a low-voltage bus fed by an engine-generator + rectifier and a high-voltage bus. This repository holds
the MATLAB / Simulink models, the plant-model and control studies, and the firmware.

| Folder | Contents |
|---|---|
| `Matlab/` | Simulink test model, plant models, control laws, observers ([`Matlab/README.md`](Matlab/README.md)) |
| `Firmware/` | ESP32 firmware (ESP-IDF 4.4); its control core also runs in the simulation as a MEX |
| `docs/` | Project page and the study pages (HTML, EN / PT-BR: open them in a browser from a local clone) |
| `task_plan.md`, `task_plan_completed.md`, `findings.md`, `progress.md` | Open work, finished items, evidence, done log |

## Main results so far

All in simulation; nothing is validated on the bench yet. Results from 2026-12-14; the device and delay updates of
2026-12-15 (datasheet IGBT / diode drops, switching delays) are not rerun yet.

### Plant models

Eight plants of the same converter, compared against the Simscape switching circuit on nine cases (boost, buck,
bidirectional; 1-5 Ω; duty step), 0.1 s each
([page](Matlab/plant_models/docs/index.html)):

| Plant | What it is | Run time for 0.1 s | DC current error, median / worst |
|---|---|---|---|
| Simscape | switching circuit (reference) | 32 s | – |
| SPS | same circuit, Specialized Power Systems | 11 s | 12 / 103 mA |
| PWL | exact switched model (matrix exponentials between edges; the default plant) | 0.71 s | 9 / 35 mA |
| Triangle | averaged states + period ripple shapes, DCM | 0.68 s | 15 / 104 mA |
| GSSAM_expint | harmonic averaged model, exact step every T/3 (order 21 / 39 / 33 boost / buck / bidirectional) | 1.2 s | 0.43 / 4.0 A |
| GSSAM_DCM | harmonic model with conduction intervals (order 21 / 21 / 33) | 15 s | 18 / 92 mA |
| CasADi | averaged, no ripple | 0.20 s | 0.38 / 3.9 A |

- **PWL** is the accurate fast plant: 45x faster than Simscape, ≤ 1 mA error after the step.
- **Triangle** is the fastest Simulink plant (~60x Simscape) and stays within ~100 mA, DCM included.
- **GSSAM** models are continuous-conduction only: up to 4 A error when the current reaches zero (DCM, light load).
  Otherwise they match within ~35 mA.
- With the generator, the variac and a ZIP load, PWL stays within 5-25 mA of Simscape and the Triangle within 44-116 mA,
  8-30x faster than Simscape.

Results of 2026-12-15 / 16: datasheet devices and switching delays, 21 mΩ bus ESR (none on a rectifier's bus), CPU on battery.

![Plant run time and error](Matlab/plant_models/docs/img/plants_summary.png)

### Current control

Boost at 32.8 V LV (45 V HV before the step, about 60 V after), current reference step from 8.8 to 16 A per phase, PWL plant, with three sources (DC, generator +
rectifier, variac + rectifier), ADC noise and the model-based Kalman observer; designed response 30 ms, 4.3 % overshoot
([page](Matlab/converter_control/docs/index.html), with one per controller):

| Law | In firmware | Overshoot | 2 % settling | Notes |
|---|---|---|---|---|
| PI (180 Hz, −60°) | yes | ≤ 0.2 % (2.3 % variac, burst) | 58–70 ms | robust, slower than designed; not settled in 100 ms with the variac, burst |
| Feedback linearization, discrete inversion | no | 16–33 % | 34–53 ms | closest to the design (RMS 0.51–0.83 A); not settled with the generator, or the variac with burst sampling |
| Feedback linearization, continuous inversion | yes | 33–44 % | 78 ms (generator only) | ends 0.5–1.2 A above the reference |

Runs of 2026-12-18; the feedback linearization rows are with the reference prefilter. The firmware computes the gains of its two
laws itself (`Firmware/main/gains.c`). The variations of each law are run by
`pi_study.m`, `fblin_study.m` and `model_free_study.m` (`Matlab/converter_control/`); the best model-free law (simulation only) overshoots 29–89 % and settles with DC only. The generator is the hardest source (largest overshoot, slowest settling). Observers and load identification:
[observers page](Matlab/observers/docs/index.html), [load identification](Matlab/observers/docs/load_id.html).

## Next

Run the firmware on the ESP32s (observers, gains, telemetry) and measure the bench
placeholders ([`BENCH_MEASUREMENTS.md`](BENCH_MEASUREMENTS.md)).
Tests still to run: [`PENDING_TESTS.md`](PENDING_TESTS.md).
