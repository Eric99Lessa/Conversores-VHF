# Modelagem (Nov 2026) – versions from the old `../../../MATLAB/Modelagem/` folder

Kept when the duplicate `MATLAB/` folder was removed (2026-11-28): these 8 files were in no
git commit and differ from the active versions in `Matlab/`. Off the MATLAB path.

| File | Active version | Difference |
|---|---|---|
| `controlLawCascadeExpr.m` | `control_design/lib/` | PI current loop (`int_eIL`, `Ti_i`) instead of P only |
| `script_CascadeControl.m` | `control_design/scripts/` | uses the version above |
| `refExpr.m` | `control_design/lib/` | extra output `coeffs_IL_ref` |
| `dictionaries.m` | `common/enums.m` | converter 2 named `"Bidirectional"` instead of `"BuckBoost"` |
| `interleavedConverterModel.m`, `approxPWM.m` | `gssam/symbolic/` | older/alternative versions |
| `recoverVarsExpr.m` | `common/symbolic/` | older/alternative version |
| `script_model_test.m` | – | only here |
