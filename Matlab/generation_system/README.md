# Generation system – internal combustion engine + generator

| Folder | Contents |
|---|---|
| `ice/` | Engine model: `CalcICE` (torque/power vs rpm and throttle), efficiency maps (`Efficiency*`, `Valida*`), `ComportamentoDinamicoMotor`; `data/` (`Dados_MCI.mat`, `Eff_Data.mat`), `figures/`. |
| `scripts/` | `script_motor_gerador_tensao.m` (engine + generator sweep), `dados_conversor.m` (generator / rectifier / converter values, to move to `../components/`). |
| `models/` | `simulacao_gerador.slx` (engine + generator simulation). |

Planned: the generator output stays AC, so the AC-DC converters can be connected later; the
diode rectifier becomes an optional variant.
