# One-off analysis scripts

Throwaway scripts written while debugging and benchmarking (2026-11-30 to
2026-12-04). Not part of the control code; kept so every number in
`change_log.md` and the comparison page can be reproduced. Run on the Pi from
`moteus/` (they read `logs/`, which is git-ignored; the logs behind the
comparison are in `data/logs_comparison_2026-12-01_to_04.zip`).

| Script | Produced |
|---|---|
| `latency_probe.py` | Loop delay budget (change_log 2026-12-01): per-bus send → TX echo → reply timing with kernel timestamps. Commands zero torque. |
| `vibration_bands.py` | Hands-off vibration in the STM rig's bands (change_log 2026-12-03/04) |
| `cogging_residual.py` | Cogging left after the stored map (change_log 2026-12-03) |
| `cogging_curve_export.py` | `comparison/cogcurve.csv` |
| `ripple_windows.py`, `ripple_windows_per_motor.py` | Ripple-vs-time tables in the step 8 hand-test entries |
