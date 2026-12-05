# Observers and filters

State observer and filter experiments: `kalman/` (KF, EKF, UKF), `wynda/`, `adaptive/`
(MRAC, RLS), `derivative_filters/` (Savitzky-Golay, algebraic estimators).
Scripts load `boost_data.mat` (`data/`, on the project path). Pages: `docs/index.html` (the estimators the
controller runs, the filter study, identification) and `docs/experiments.html` (these experiments).

## The dataset

`make_observer_dataset.m` (until 2026-12-05 `converter_control/script_converter_control.m`) runs
`../simulink/interleaved_3ph_converter.slx` once (Simscape plant, `simulate_converter`) with a
Controller from `controller_settings` (default open loop), plots the ideal signals and the ADC
samples, and (`save_data = true`) overwrites `data/boost_data.mat`: `IL_m`, `LV_m`, `HV_m` (ADC
samples every `Ts = p.T_ctrl`, times `td`), `IL`, `LV`, `HV`, `I_load` (ideal, times `tc`). The
committed `boost_data.mat` is still the dataset of the former `boost_control` model (3 s, load
steps); the older controller code it used (`../converter_control/controller/controller_0107.m`,
`matlabfunction_0207_ukf.m`) is kept but no longer called; `controller_mtlbfun.m` is used by
`test_observer.m`.
