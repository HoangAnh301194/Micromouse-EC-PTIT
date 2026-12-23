# Motor Physics Model v1.0 Release Package

Self-contained release of Micromouse Motor Physics Model v1.0 (GA12-N20 1500 RPM, ~9.607:1, 269 PPR, TB6612FNG).

## Contents
- `motor_parameters.json` — Single canonical parameter source
- `src/` — `motor_physics_model_v1.py` + identification & 94-CSV validation scripts
- `docs/` — `MODEL_SPEC.md`, `MOTOR_PHYSICS_MODEL_V1.md`, `evidence_index.md`, `data_audit.md`, `report_phase1_1.md`
- `parameters/` & `validation/` — CSV tables & 94-file validation summary
- `figures/` — All verification & friction/validation plots
- `examples/demo_step_coast_and_load.py` — Standalone example
- `tests/` — Regression test suite
- `CHANGELOG.md`, `RELEASE_NOTES.md`, `experiment_manifest.json`

## Standalone Quick Run
```powershell
python src/motor_physics_model_v1.py
python examples/demo_step_coast_and_load.py
```
