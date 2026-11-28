# MATLAB – Interleaved converter

Start MATLAB in this folder (so `startup.m` runs), or run `setup_paths` once per session.
Every script assumes the project path is set up.

| Folder | Contents |
|---|---|
| `simulink/` | **All Simulink models.** Projects call them from here. |
| `utils/` | Shared helpers: `dictionaries.m`, `symbolic/` (symbolic-math helpers), `signal/` (e.g. `period_average`), `plot/` (e.g. `save_figure_fullscreen`). |
| `GSSAM/` | **Project:** generalized state-space averaged model of the interleaved converter and its comparison with the switching model. See `GSSAM/README.md`. |
| `02_control_design/` | Control-law derivation (IDA-PBC, Krasovskii, cascade, model-free). `generated/` is written by `matlabFunction`. Uses `GSSAM/model/interleavedConverterModel` (order 0). |
| `03_observers_filters/` | State observer and filter experiments (Kalman, WyNDA, adaptive, derivative filters). Load `data/boost_data.mat`. |
| `04_simulation/` | Controller MATLAB Function code and `script_converter_control.m` (runs `simulink/boost_control.slx`, writes `data/boost_data.mat`). |
| `05_experiments/` | Bench test tools: sensor calibration, test plots, test planning. |
| `06_engine_generator/` | Separate project: parametric model of the combustion engine and engine + generator simulation. |
| `data/` | Data shared between scripts (`boost_data.mat`). |
| `figures/` | Exported figures. |
| `external/` | Code from collaborators, kept as received. Not on the path. |
| `_archive/` | Old files kept for reference. Not on the path. |
