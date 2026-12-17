# Model audit

Checks every Simulink model of the project against the diagram rules of the
`simulink-diagram-design` skill (`.claude/skills/simulink-diagram-design/`) and records the result.

| File | Contents |
|---|---|
| `run_model_audit.m` | Runs the audit on every `.slx` (and the algebraic-loop check of `interleaved_3ph_converter` in each run configuration: plants and modes), writes the two files below |
| `report.md` | Generated: summary table, then one section per model (verdict, open / accepted / unchecked findings, notes) |
| `findings.csv` | Generated: one row per finding (model, file, rule, status, path, detail, reason) |
| `accepted_findings.csv` | Hand-kept: findings reviewed and accepted, each with a reason (`*` wildcards) |
| `model_notes.csv` | Hand-kept: what each model is for and what is recommended for it |

## Verifying the models (for an agent)

1. `openProject("Matlab/Conversores.prj")`, then `run_model_audit` (a few minutes: it compiles
   `interleaved_3ph_converter` in 17 configurations: every plant, open and closed loop). `run_model_audit(Models="half_bridge_3ph")` checks
   one model and writes `report_partial.md` instead.
2. Read `report.md` (or filter `findings.csv`):
   - **open**: something wrong with the model. Report it; fix it if that is the task. If it is
     intentional, propose a row for `accepted_findings.csv` with the reason and ask the user.
   - **accepted**: reviewed before; recheck only if the reason no longer holds.
   - **legacy**: model in `simulink/legacy/`, not maintained: don't fix.
   - **unchecked**: the algebraic-loop check could not run (subsystem file: checked through its
     parent; top model without run variables: see its notes).
3. The audit only sees mechanical rules. Always regenerate the prints (`simulink/prints/export_model_prints`) and look at each
   changed one (names, labels, detours; the layout rules are `crossing`, `diagonal`, `through-block`, `misaligned`,
   `variant-layout`, `text-overlap`), and check that the edit changed nothing else (layout only: connections and parameters, one short PWL run);
   see the `simulink-diagram-design` and `conversores-simulink` skills.
4. Rerun `run_model_audit` after fixing, and commit `report.md` / `findings.csv` with the model
   changes so the next diff shows what changed.
