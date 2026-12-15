# Conversores – interleaved 3-phase DC-DC converter

Interleaved 3-phase bidirectional DC-DC converter (IGBT half-bridge legs, 80 µH per phase, 20 kHz, ESP32 controller at
1 kHz) between a low-voltage bus fed by an engine-generator + rectifier and a high-voltage bus. This repository holds
the MATLAB / Simulink models, the plant-model and control studies, and the firmware.

| Folder | Contents |
|---|---|
| `Matlab/` | Simulink test model, plant models, control laws, observers ([`Matlab/README.md`](Matlab/README.md)) |
| `Firmware/` | ESP32 firmware (ESP-IDF 4.4); its control core also runs in the simulation as a MEX |
| `docs/` | Project page and the study pages (HTML, EN / PT-BR: open them in a browser from a local clone) |
| `task_plan.md`, `findings.md`, `progress.md` | Open work, evidence, done log |

## Main results so far

All in simulation; nothing is validated on the bench yet. Results from 2026-12-14; the device and delay updates of
2026-12-15 (datasheet IGBT / diode drops, switching delays) are not rerun yet.

### Plant models

Eight plants of the same converter, compared against the Simscape switching circuit on nine cases (boost, buck,
bidirectional; 1-5 Ω; duty step), 0.1 s each
([page](Matlab/plant_models/docs/index.html)):

| Plant | What it is | Run time for 0.1 s | DC current error, median / worst |
|---|---|---|---|
| Simscape | switching circuit (reference) | 21 s | – |
| SPS | same circuit, Specialized Power Systems | 7.5 s | 11 / 39 mA |
| PWL | exact switched model (matrix exponentials between edges) | 0.40 s | 8 / 44 mA |
| Triangle | averaged states + period ripple shapes, DCM | 0.21 s | 13 / 176 mA |
| GSSAM_expint | harmonic averaged model, exact step every T/3 (default) | 0.48 s | 0.5 / 4.7 A |
| GSSAM_DCM | harmonic model with conduction intervals | 1.1 s | 34 / 404 mA |
| CasADi | averaged, no ripple | 0.14 s | 0.5 / 4.7 A |

- **PWL** is the accurate fast plant: 44x faster than Simscape, ≤ 0.7 mA error after the step.
- **Triangle** is the fastest Simulink plant (~100x Simscape) and stays within tens of mA, DCM included.
- **GSSAM** models are continuous-conduction only: up to 4.7 A error when the current reaches zero (DCM, light load).
  Otherwise they match within ~15 mA.

![Plant run time and error](Matlab/plant_models/docs/img/plants_summary.png)

### Current control

Boost at 32.5 V LV / 60.5 V HV, current reference step from 8.7 to 16 A per phase, with three sources (DC, generator +
rectifier, variac + rectifier), ADC noise and the Kalman observer; designed response 30 ms, 4.3 % overshoot
([page](Matlab/converter_control/docs/index.html)):

| Law | In firmware | Overshoot | 2 % settling | Notes |
|---|---|---|---|---|
| PI (180 Hz, −60°) | yes | ≤ 0.1 % | 59–73 ms | robust, slower than designed |
| Feedback linearization, discrete inversion | yes | 12–30 % | 32–79 ms | closest to the design (RMS 0.44–0.76 A) |
| Feedback linearization, continuous inversion | yes | 32–47 % | – | settles above the reference |
| Model-free (ultra-local model) | no | 31–67 % | – | phase imbalance up to 2 A; F-linear runs away with the variac |

The generator is the hardest source (largest overshoot, slowest settling). Observers and load identification:
[observers page](Matlab/observers/docs/index.html), [load identification](Matlab/observers/docs/load_id.html).

## Next

Rerun the studies with the datasheet device values, fix the model-free runaway with the variac, measure the bench
placeholders ([`BENCH_MEASUREMENTS.md`](BENCH_MEASUREMENTS.md)), and port the chosen laws to the firmware.
