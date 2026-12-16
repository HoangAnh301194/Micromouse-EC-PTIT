# Phase 1 — Physics-Based Motor System Identification (`2026-12-17`)

## Reproducible Command

```powershell
python tests/regression/motor_system_id_test.py
python tools/motor_system_identification.py --input results/vm_1khz_debug_20261216 --validation results/vm_slew_sweep_20261216 --resistance-left 12.2 --resistance-right 12.2 --encoder-cpr 269 --wheel-diameter-mm 34 --out results/motor_system_identification_20261217
```

## Deliverables
- [report.md](report.md) — Full 18-section identification report
- [data_audit.md](data_audit.md) & [data_audit.csv](data_audit.csv) — Firmware & CSV audit
- [identified_parameters.csv](identified_parameters.csv) & [identified_parameters.json](identified_parameters.json)
- [model_comparison.csv](model_comparison.csv), [validation_metrics.csv](validation_metrics.csv), [parameter_uncertainty.csv](parameter_uncertainty.csv)
- [additional_experiments.md](additional_experiments.md)
- `processed_data/` — SI-converted trajectories + estimated current/torque
- `figures/` — 15 required verification & diagnostic figures
