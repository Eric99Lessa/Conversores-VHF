# Observers and filters

State observer and filter experiments: `kalman/` (KF, EKF, UKF), `wynda/`, `adaptive/`
(MRAC, RLS), `derivative_filters/` (Savitzky-Golay, algebraic estimators).
Every script gets its data from `observer_dataset.m`. Pages: `docs/index.html` (the estimators the
controller runs, the filter study, identification), `docs/load_id.html` (load identification) and `docs/experiments.html` (these experiments). Page rules:
`../../docs/README.md`.

## The dataset

`[data, p] = observer_dataset()` (since 2026-12-05; replaces `make_observer_dataset.m` and
`data/boost_data.mat`) simulates the Boost once through `simulate_converter` (GSSAM_expint, order 12, by
default, `Plant=`; open loop, duty step of `duty_profiles(p, "step")`, `t_end=` 0.1 s) and
returns `data`: `IL_m`, `LV_m`, `HV_m` (ADC samples every `Ts = p.T_ctrl`, times `td`; `IL_m`
N x n_phases, as measured), `duty` (the low IGBT's, per sample), `IL`, `LV`, `HV`, `I_load`
(plant, times `tc`). `p = converter_params("Boost")`: the scripts take L, R_L, V_D and C from it,
so the component values come from the data dictionaries (`../components/*.sldd`). The scripts
keep their boost names `Vin_m = data.LV_m`, `Vout_m = data.HV_m`. The older controller code
(`../converter_control/controller/controller_0107.m`, `matlabfunction_0207_ukf.m`) is kept but
no longer called; `controller_mtlbfun.m` is used by `test_observer.m`.
