# Interactive balancing-tray demo

This self-contained, static browser demo uses the shared project values and the `sim-v1.0` reduced rolling model. The browser-side controller uses the frozen discrete LQR and steady-state Kalman gains; the first-order servo and carriage acceleration/jerk limits are represented. The feedback-plus-acceleration-feedforward option uses `atan(a_c/g)`.

It is an educational visualization, not the seven-state full rotating-plate truth plant. It does not calculate contact reactions or friction feasibility, model slip, or reproduce the full simulator's command-update impulses. It must not be used to claim hardware performance. The active-carriage research controller remains a separate, unfinished research branch.

Run locally from the repository root:

```bash
python3 -m http.server 8000 --directory web-demo
```

Then open `http://localhost:8000`. The page itself has no server-side dependencies and can be deployed as static files. The hosted site must include only this directory; do not copy project reports, datasets, the master guide, or credentials into the deployment artifact.
