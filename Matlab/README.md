# MATLAB – Conversores

Open the MATLAB Project **`Conversores.prj`** (double-click it, or `openProject("Conversores.prj")`).
It puts every folder below on the path (except `external/` and generated outputs),
and sends the Simulink cache and generated code to `work/` (not tracked by git).
Add new files to the project (right-click → Add to Project) so they are tracked for
dependencies and renames.

## Shared

| Folder | Contents |
|---|---|
| `simulink/` | Shared Simulink models: the converter test model `interleaved_3ph_converter` (what each bus is connected to chosen by `lv_side` / `hv_side` = "Source" | "Load" (also "Generator": 3-phase generator + diode rectifier on LV, "Variac": the same with the 220 V / 60 Hz grid through a 3-phase variac (`components/variac.sldd`, position `p.variac_ratio`), and "ZIP": ZIP load `+side_circuits/zip_load.ssc`; `converter_params(..., SourceCircuit=, LoadCircuit=)`; every circuit in the shared `side_circuit.slx`, in Simscape and SPS versions (mask `domain`), used by the Simscape and SPS plants and coupled to the GSSAM through its inputs, `simulate_converter(..., SideSolver="Variable" | "Fixed")`; averaged models in the CasADi plant), the MCPWM by `gating` = "Low" | "High" | "Complementary", the firmware's three PWM modes; set from the four cases of `common/converter_mode.m`; plant chosen by `plant`: `Simscape` switching model, `SPS` (the same switching model with Specialized Power Systems blocks), `GSSAM` (ode45) or `GSSAM_expint` (exact step)), `PWM_Shifter`, `half_bridge_3ph` (3-phase IGBT bridge: boost/buck/bidirectional power stage, Simscape), `half_bridge_3ph_sps` (the same with Specialized Power Systems blocks), `sensor_noise` (discrete RC filter + ADC noise). `simulate_converter.m`: every converter simulation, any plant: the model's variants and the CasADi averaged plant (the only simulation entry point). `prints/`: PNG prints of every model and subsystem (index in `prints/README.md`, regenerate with `export_model_prints`). |
| `simulink_audit/` | Audit of every Simulink model against the diagram rules: `run_model_audit.m` writes `report.md` and `findings.csv`; `accepted_findings.csv` lists reviewed exceptions. See its `README.md`. |
| `components/` | Component data dictionaries, one `.sldd` per part (inductors, capacitor, diode, IGBT, MOSFET): nominal values + relative tolerance `tol`. `build_component_dictionaries.m` creates them; models link to `components.sldd`, which `use_components(p)` points at the chosen parts and which holds the per-phase `deviation` drawn by `component_deviation` (switching models only; the GSSAM uses nominal values). `estimation/`: parameter estimation from datasheets (e.g. `estimate_inductor_IT80_75`: winding resistance of the 80 µH inductor, sources in `../Documentação/Indutor/`). |
| `common/` | Shared helpers: `enums.m` (maps `map_conv`, `map_control`, `map_switch`), `converter_params.m` (converter and test parameters `p` of every simulation; component values from the data dictionaries), `source_voltage.m` / `load_capacitance.m` (source-side voltage and load-side capacitance of `p`), `bus_sides.m` (source / load bus of each converter: bus quantities are named by side, `V_LV`, `V_HV`, `C_LV`, `C_HV`), `setup_casadi.m` (puts CasADi on the path without a hard-coded folder), `symbolic/`, `signal/`, `plot/`, `control/`. |

## Projects

Each project keeps its Simulink models in its own `models/` when nobody else uses them.

| Folder | Contents |
|---|---|
| `gssam/` | Generalized state-space averaged model of the interleaved converter vs the switching model. See `gssam/README.md`. |
| `generation_system/` | Internal combustion engine + generator. `ice/` engine model (efficiency maps, dynamics, data), `scripts/`, `models/simulacao_gerador.slx`. |
| `control_design/` | Control-law derivation (IDA-PBC, Krasovskii, feedback linearization of the inductor currents, model-free, PI of the inductor currents). `generated/` is written by `matlabFunction`. Uses `gssam/symbolic/interleavedConverterModel` (order 0). |
| `converter_control/` | Closed-loop simulation: `compare_current_control.m` (current-control laws on `interleaved_3ph_converter`), `simulate_controller_casadi.m` (the same controller code on the CasADi averaged plant, `simulate_converter(p, Plant="CasADi")`), `script_converter_control.m` (one run, writes the observers' dataset `data/boost_data.mat`); `controller/` holds the controller code. `variac_control_test.m` (both laws with the variac + rectifier source) and `plot_control_results.m` (plant vs what the controller used; controller vs controller) make the figures of `docs/index.html`, the control page (PI and feedback-linearization equations, gains, Simulink model, closed-loop tests). |
| `observers/` | Observer and filter experiments (Kalman, WyNDA, adaptive, derivative filters). Load `converter_control/data/boost_data.mat`. |
| `bench_tests/` | Bench test tools: sensor calibration, test plots, test planning. |

## Other

| Folder | Contents |
|---|---|
| `figures/` | Old exported figures. |
| `external/` | Code from collaborators, kept as received. Not on the path. |
| `work/` | Simulink cache / codegen (regenerated, not tracked). |
