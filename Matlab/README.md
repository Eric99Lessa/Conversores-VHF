# MATLAB – Conversores

Project page (all studies): `../docs/index.html`; how the HTML pages are written: `../docs/README.md`.

Open the MATLAB Project **`Conversores.prj`** (double-click it, or `openProject("Conversores.prj")`).
It puts every folder below on the path (except `external/` and generated outputs),
and sends the Simulink cache and generated code to `work/` (not tracked by git).
Add new files to the project (right-click → Add to Project) so they are tracked for
dependencies and renames.

## Shared

| Folder | Contents |
|---|---|
| `simulink/` | Shared Simulink models: the converter test model `interleaved_3ph_converter` (what each bus is connected to chosen by `lv_side` / `hv_side` = "Source" | "Load" (also "Generator": 3-phase generator + diode rectifier, "Variac": the same with the 220 V / 60 Hz grid through a 3-phase variac (`components/variac.sldd`, position `p.variac_ratio`), and "ZIP": ZIP load `+side_circuits/zip_load.ssc`; `converter_params(..., LV=, HV=)`; every circuit in the shared `side_circuit.slx`, in Simscape and SPS versions (mask `domain`), used by the Simscape and SPS plants and coupled to the GSSAM through its inputs, `simulate_converter(..., SideSolver="Variable" | "Fixed")`; averaged models in the CasADi plant), the MCPWM by `gating` = "Low" | "High" | "Complementary", the firmware's three PWM modes; set from `p` (`p.converter` = "Boost" | "Buck" | "Bidirectional" and `p.lv_circuit` / `p.hv_circuit`, `common/converter_mode.m`); plant chosen by `plant`: `Simscape` switching model, `SPS` (the same switching model with Specialized Power Systems blocks), `GSSAM` (ode45), `GSSAM_expint` (exact step), `PWL` (exact event-driven switched model, DCM and dead time; `plant_models/`), `Triangle` (averaged model + the ripple of the period shapes, CCM / DCM; `plant_models/`; it shares the `Sampled` variant with `PWL`) or `GSSAM_DCM` (harmonic model with conduction intervals: DCM and dead time; `plant_models/`)), `PWM_Shifter`, `half_bridge_3ph` (3-phase IGBT bridge: boost/buck/bidirectional power stage, Simscape), `half_bridge_3ph_sps` (the same with Specialized Power Systems blocks), `sensor_noise` (discrete RC filter + ADC noise). `simulate_converter.m`: every converter simulation, any plant: the model's variants and the CasADi averaged plant (the only simulation entry point); it saves every Simscape / SPS run in `reference_runs/` (git-ignored) and loads it again for the same `p` (duty profile included) and options (`run_cache.m`: what the key holds; `Refresh=true` after a change it does not see). `prints/`: PNG prints of every model and subsystem (index in `prints/README.md`, regenerate with `export_model_prints`). |
| `simulink_audit/` | Audit of every Simulink model against the diagram rules: `run_model_audit.m` writes `report.md` and `findings.csv`; `accepted_findings.csv` lists reviewed exceptions. See its `README.md`. |
| `components/` | Component data dictionaries, one `.sldd` per part (inductors, capacitor, diode, IGBT, MOSFET): nominal values + relative tolerance `tol`. `build_component_dictionaries.m` creates them; models link to `components.sldd`, which `use_components(p)` points at the chosen parts and which holds the per-phase `deviation` drawn by `component_deviation` (switching models only; the GSSAM uses nominal values). `estimation/`: parameter estimation from datasheets (e.g. `estimate_inductor_IT80_75`: winding resistance of the 80 µH inductor, sources in `../Documentação/Indutor/`). |
| `common/` | Shared helpers: `enums.m` (maps `map_conv`, `map_control`, `map_switch`), `converter_params.m` (converter and test parameters `p` of every simulation, `converter_params(conv, LV=, HV=)`; component values from the data dictionaries), `source_voltage.m` / `load_capacitance.m` / `ac_source_values.m` (the 3-phase source behind the rectifier: generator or variac) / `rectifier_peak_ideal.m` (bus voltage and ripple of the rectifier with an ideal source) (source-side voltage and load-side capacitance of `p`), `converter_mode.m` (converter, power flow, PWM mode of `p`), `run_name.m` (name of a configuration for result files: converter + side circuits), `bus_sides.m` (source / load bus from the side circuits, `source_circuits.m` the ones that are sources: bus quantities are named by side, `V_LV`, `V_HV`, `C_LV`, `C_HV`), `setup_casadi.m` (puts CasADi on the path without a hard-coded folder), `symbolic/`, `signal/`, `plot/` (the standard plot functions of every image: `new_figure`, `plot_signals`, `save_figure`), `control/`. |

## Projects

Each project keeps its Simulink models in its own `models/` when nobody else uses them.

| Folder | Contents |
|---|---|
| `plant_models/` | The models behind the averaged and model-based plants of `simulate_converter` (GSSAM / GSSAM_expint, PWL and GSSAM_DCM: DCM and dead time, Triangle: averaged model + the period's ripple shapes; their runtime functions, compiled in the plants' blocks) and their two studies: `run_plant_study` (every plant on every case of `model_cases`, against Simscape: accuracy, run time, figures) and `run_order_study` (the spectral plants' order). `compare_models`: the one metric. `symbolic/`: the symbolic GSSAM. Pages in `docs/` (plants page `docs/index.html`, linking the GSSAM, SOSSAM, DCM and Triangle pages). See `plant_models/README.md`. |
| `generation_system/` | Internal combustion engine + generator. `ice/` engine model (efficiency maps, dynamics, data), `scripts/` (`rectifier_average_model.m`: average model of the AC source + rectifier + bus capacitor against the switching circuit), `models/` (`simulacao_gerador.slx`, `rectifier_test.slx`: the converter's source circuits on the bus capacitor with a current-source load), page `docs/index.html`. See its `README.md`. |
| `control_design/` | Control-law derivation (IDA-PBC, Krasovskii, feedback linearization of the inductor currents, model-free, PI of the inductor currents). `generated/` is written by `matlabFunction`. PI and feedback linearization: one law per converter (Boost, Buck, Bidirectional) on `lib/controlDesignModel.m` (Bidirectional: synchronous leg, VD = 0, either power flow). Model-free feedback linearization (`scripts/script_modelFree.m`): ultra-local model IL_dot = F + alpha*d per phase, the FL's law and gains with F estimated online (`lib/modelFreeEstimatorCoeffs.m`: algebraic or Savitzky-Golay derivative kernel plus the matching duty kernel, exact for a constant F); `generated/ModelFree/` (law, alpha per converter). Uses `plant_models/symbolic/interleavedConverterModel` (order 0). |
| `converter_control/` | Closed-loop simulation: `current_control_test.m` (every closed-loop test of the firmware controller, any plant of `simulate_converter`: laws, model-free, observers, converters; figures of `docs/index.html`, the control page: PI and feedback-linearization equations, gains, Simulink model, closed-loop tests), `compare_filters.m` (the observers' filtering, open loop); `controller/` the controller code (`controller/firmware/`: the firmware's C control core as a MEX, `simulate_converter(..., ControllerCode="Firmware")`, any plant); `tools/` its helpers (gains, test operating point, step metrics, figures). |
| `observers/` | Observer and filter experiments (Kalman, WyNDA, adaptive, derivative filters). Their data: `observer_dataset.m` (one simulated Boost run, component values from the data dictionaries). Pages `docs/index.html` (estimation in the controller) and `docs/experiments.html`. |
| `bench_tests/` | Bench test tools: sensor calibration, test plots, test planning. |

## Other

| Folder | Contents |
|---|---|
| `figures/` | Old exported figures. |
| `external/` | Code from collaborators, kept as received. Not on the path. |
| `work/` | Simulink cache / codegen (regenerated, not tracked). |
