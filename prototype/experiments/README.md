# Experiments

Readiness, needed equipment and open decisions: **`READINESS.md`**.

| Folder | Contents |
|---|---|
| `protocols/` | P1 friction by slip onset, P2 servo bench characterization, P3 tray flatness and stiffness (procedures, acceptance criteria) |
| `tools/` | Analysis scripts `p1_analysis.py`, `p2_analysis.py`, `p3_analysis.py`; optional tracker `p1_track.py`; `p2_load_points.py`; log decoder `p2_decode_log.py` (checked on synthetic data by `test_tools.py`; synthetic data are never results) |
| `p2_logger/` | Wiring and timing plan; firmware core `logger_core.h` (host-tested with simulated inputs), Teensy skeleton `p2_logger.ino` (not compiled), host test |
| `templates/` | Blank run lists, track/log formats, rig configuration, P2 load points and test matrix |
| `YYYY-MM-DD_P1_friction_<surface>/`, `YYYY-MM-DD_P2_servo_<id>/` | One folder per session: `raw/` (unedited), `runs.csv`, analysis outputs. Created when a test is actually performed |

No experiment has been performed yet. Every value in a session folder is labelled measured,
identified, simulated or assumed.

Run the analyses:
```bash
.venv/bin/python prototype/experiments/tools/p1_analysis.py <session folder> --radius 0.0125
.venv/bin/python prototype/experiments/tools/p2_analysis.py <session folder>
.venv/bin/python prototype/experiments/tools/p3_analysis.py <readings.csv>
```
