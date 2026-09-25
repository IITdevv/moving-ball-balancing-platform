"""E2c estimator start-up: two-frame initialisation using only measurements available in hardware.

Frame k0 (first valid frame): position only. The velocity is unknown, so the controller commands
NEUTRAL (tray level, carriage acceleration 0) instead of acting on an assumed zero velocity.
Frame k0 + 1 (second consecutive valid frame): the frozen Kalman filter is initialised
retrospectively AT FRAME k0 with
    position = y0,  velocity = (y1 - y0) / Ts - a0 Ts / 2,
where a0 is the model acceleration from the commands applied over that interval (k gamma alpha - gamma a_c;
zero here because the command was neutral). Then the filter's standard predict/correct step
processes y1. With camera noise sigma, the initial velocity error is sqrt(2) sigma / Ts (71 mm/s for
1 mm at 20 ms). A dropped frame restarts the two-frame wait. Nothing else in the controller changes.

The wrapper is identical for every compared controller (tilt-only, hierarchical, joint, friction-aware).
"""
import numpy as np


def estimator_owner(ctrl):
    """The frozen LQR object that owns `est` (unwrapping TiltOnly / Shaped / joint wrappers)."""
    obj = ctrl
    for _ in range(4):
        if hasattr(obj, "est"):
            return obj
        obj = getattr(obj, "inner", None) or getattr(obj, "ctrl", None)
        if obj is None:
            break
    raise ValueError("no Kalman-estimator owner found")


class TwoFrameStart:
    def __init__(self, ctrl, p):
        self.ctrl, self.p = ctrl, p
        self.Ts = p["sensor"]["sample_time"]
        self.name = getattr(ctrl, "name", "ctrl") + "+2F"
        self.ff_preview = getattr(ctrl, "ff_preview", 0.0)
        self.reset()

    @property
    def xhat(self):
        return self.ctrl.xhat if self.started else np.full(4, np.nan)

    @property
    def inner(self):
        return getattr(self.ctrl, "inner", None)

    def reset(self):
        self.ctrl.reset()
        self.started, self.y0 = False, None
        self.n_neutral = 0

    def step(self, tk, y, ref, ac_in, car):
        y = np.asarray(y, float)
        if not self.started:
            if np.isnan(y).any():
                self.y0 = None                      # a dropped frame restarts the two-frame wait
            elif self.y0 is None:
                self.y0 = y.copy()
            else:
                owner = estimator_owner(self.ctrl)
                a0 = np.zeros(2)                    # neutral command over the interval -> no model acceleration
                v0 = (y - self.y0) / self.Ts - a0 * self.Ts / 2
                owner.est.x = np.concatenate([self.y0, v0])
                owner.u_prev, owner.ac_prev = np.zeros(2), 0.0
                self.started = True
                return self.ctrl.step(tk, y, ref, ac_in, car)
            self.n_neutral += 1
            return np.zeros(2), 0.0
        return self.ctrl.step(tk, y, ref, ac_in, car)
