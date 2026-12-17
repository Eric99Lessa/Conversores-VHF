# Generation system – internal combustion engine + generator

| Folder | Contents |
|---|---|
| `ice/` | Engine model: `CalcICE` (torque/power vs rpm and throttle), efficiency maps (`Efficiency*`, `Valida*`), `ComportamentoDinamicoMotor`; `data/` (`Dados_MCI.mat`, `Eff_Data.mat`), `figures/`. |
| `scripts/` | `rectifier_average_model.m` (average model of the AC source + diode rectifier + bus capacitor against the switching circuit, see below), `script_motor_gerador_tensao.m` (engine + generator sweep), `dados_conversor.m` (generator / rectifier / converter values, to move to `../components/`). |
| `models/` | `rectifier_test.slx` (the converter's source circuits, `simulink/side_circuit.slx`, on the bus capacitor with a current-source load profile; no converter; its variables, the DC voltage `V_src0` included, set by `scripts/rectifier_average_model.m`), `simulacao_gerador.slx` (engine + generator simulation). |
| `docs/` | Page `index.html` (rectified AC sources: average models vs switching circuit), linked from `docs/index.html`. |
| `results/` | Outputs of `rectifier_average_model` (`rectifier_<stamp>/`: figures, `metrics.csv`; not tracked). |

Planned: the generator output stays AC, so the AC-DC converters can be connected later; the
diode rectifier becomes an optional variant.

## Average model of the rectified source (`scripts/rectifier_average_model.m`)

Generator at 1800 / 3464 / 6000 / 8400 rpm (engine idle, the filter study's 43.9 V no-load point, nominal, engine
maximum) and the variac at 43.9 V (ideal in these results; `variac.sldd` now has placeholders R 20 mOhm, L 30 uH,
`BENCH_MEASUREMENTS.md`), C_LV = 12 mF, load-current staircase 0, then 9 to 180 A in 20 steps of 9 A (180 A: the bench maximum), 50 ms each, compared with:

- continuous conduction (needs L_s): V = 3 sqrt(2)/pi E - 2 Vf - R_eq I, R_eq = 3 w L_s/pi + 2 R_s + 2 R_on,
  dynamics L_eq di/dt = V0 - R_eq i - v, C dv/dt = i - I (i >= 0, L_eq = 2 L_s): the CasADi plant's model;
  valid while the commutation overlap is below 60 deg, I < I_sc/2, I_sc = sqrt(2) E/(2 w L_s);
- peak charging, resistive (the CasADi plant without L_s until 2026-12-07: mean pulse current through R_eq);
- peak charging, ideal source (`common/rectifier_peak_ideal.m`: the capacitor follows the falling envelope
  while it falls slower than I/C, then discharges linearly until the next pulse's envelope catches it up;
  continuous conduction from I = C sqrt(2) E w/2), minus the conduction drop 2 R_on I;
- ripple formulas: I/(6 f C) (capacitor-dominated bound), 2 (2/35) V0/|1 - (6 w)^2 L_eq C| (inductance-dominated).

Results (2026-12-07, `results/rectifier_20261207_205650`; page `docs/index.html`: generator section with a speed switch, then
the variac). Figures: one per case (bus voltage, power, currents) and `rectifier_generator_summary.png` (V(I), P(I) per speed):

| Source | Model that fits | Mean voltage error | Ripple |
|---|---|---|---|
| Generator (L_s = 77 µH, 1800–8400 rpm, 150–700 Hz) | continuous conduction from ~1.4 A up to I_sc/2 ≈ 82 A | ≤ 0.23 / 0.31 / 0.45 / 0.64 V from 9 to 54 A (1800 / 3464 / 6000 / 8400 rpm); up to 0.9 / 1.5 / 2.3 / 3.1 V low in mode II (63–126 A); the bus collapses toward I_sc ≈ 164 A at every speed; max 1.4 / 3.1 / 5.6 / 8.0 kW at ≈ 126 A | 37–130 mV pp at 1.7 kHz, the L-C formula gives 22 mV (no overlap) |
| Variac (ideal: L = R = 0, 60 Hz) | peak charging, ideal source, minus 2 R_on I | ≤ 0.015 V from 0 to 180 A (continuous conduction from 90–99 A; model 104 A); resistive model up to 1 V high, V_pk - I/(12 f C) up to 18 V low | ideal-source pp 4–9 % high; I/(6fC) up to 7x too high |

The dynamic models follow the simulated 1/(6f) mean through the steps.

Since 2026-12-07 the CasADi plant (`simulate_converter`, `Plant="CasADi"`) models a source without
inductance with the ideal-source curve: Boost + variac at 43.9 V, R_load 5 Ohm: V_LV 42.49 V against
42.44 V of the GSSAM + Simscape side circuit (43.22 V before).

## Generator data and power (2026-12-07)

Test report `Documentação/Gerador Thema` (2023): k = 5.4 V/krpm **phase** RMS EMF (the simulations took it
as line-line until 2026-12-07: EMF √3 too low; fixed in `common/ac_source_values.m`, `converter_params`),
R 1.94 mΩ and Ls 77 ± 13 µH per phase, nominal 6000 rpm, rated 100 A; 5 pole pairs (not in the report,
consistent with its frequencies). The report's tests: no-load, short-circuit (low speed only),
load (Ls, falling with the current: ~60 uH at 45-70 A), heating (EMF -1.8 % in 15 min, winding 63 deg C).
The old `models/simulacao_gerador.slx` feeds `K_e*rpm` to the source's line-line magnitude: the same
sqrt(3) error (not fixed: kept as received). Diode bridge: maximum ≈ 126 A DC whatever the speed, 1.4 / 3.1 / 5.6 / 8.0 kW at
1800 / 3464 / 6000 / 8400 rpm. 11 kW needs an active rectifier (current in phase with the EMF): 3 k N I = 11 kW at
100 A and ≈ 6800 rpm, DC bus ≥ ≈ 112 V (page `docs/index.html#power`).
