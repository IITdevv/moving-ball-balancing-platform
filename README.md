# Interactive balancing-tray demo

This self-contained, static browser demo ports the `sim-v1.0` reduced rolling model equations, shared values, frozen discrete LQR gains, and steady-state Kalman gains into JavaScript. It includes an automatic balance toggle, feedback-only and feedback-plus-acceleration-feedforward options, slider/keyboard carriage control, selectable ball-release/impulse/braking scenarios, and four synchronized live plots. Carriage acceleration and jerk limits are represented.

It is an educational visualization, not the seven-state full rotating-plate truth plant. The linkage drawing is schematic, not CAD; the “rolling entry” is an initial position/velocity condition rather than a simulated ramp or impact. It does not calculate contact reactions or friction feasibility, model slip, or reproduce the full simulator's command-update impulses. It must not be used to claim hardware performance. The active-carriage research controller remains a separate research extension.

Run locally from the repository root:

```bash
python3 -m http.server 8000 --directory web-demo
```

Then open `http://localhost:8000`. The page itself has no server-side dependencies and can be deployed as static files. The hosted site must include only this directory; do not copy project reports, datasets, the master guide, or credentials into the deployment artifact.
