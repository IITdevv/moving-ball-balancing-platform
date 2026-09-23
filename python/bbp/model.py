"""Plant model: parameters, quasi-static nonlinear dynamics, linearisation (docs/model_derivation.md)."""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import expm

REPO = Path(__file__).resolve().parents[2]
DEFAULT_PARAMS = REPO / "config" / "parameters.json"


def load_params(path=DEFAULT_PARAMS, overrides=None):
    """Load the shared JSON parameters and add derived quantities (gamma, k, rim)."""
    with open(path) as fh:
        p = json.load(fh)
    if overrides:
        for dotted, value in overrides.items():
            node = p
            keys = dotted.split(".")
            for key in keys[:-1]:
                node = node[key]
            node[keys[-1]] = value
    derive(p)
    return p


def derive(p):
    b = p["ball"]
    p["gamma"] = 1.0 / (1.0 + b["inertia_coeff"])
    p["k"] = p["gamma"] * p["gravity"]
    p["rim"] = p["plate"]["half_width"] - b["radius"]
    return p


def rotation(alpha, beta):
    """Plate orientation R = R_Y(alpha) R_x(-beta); columns are x_T, y_T, n in world coordinates."""
    ca, sa, cb, sb = np.cos(alpha), np.sin(alpha), np.cos(beta), np.sin(beta)
    return np.array([
        [ca, -sa * sb, sa * cb],
        [0.0, cb, sb],
        [-sa, -ca * sb, ca * cb],
    ])


def accel(alpha, beta, ac, p):
    """Ball acceleration relative to the tray (quasi-static model, eqs. in section 3)."""
    g, gam = p["gravity"], p["gamma"]
    ax = gam * (g * np.sin(alpha) - ac * np.cos(alpha))
    ay = gam * (g * np.cos(alpha) * np.sin(beta) + ac * np.sin(alpha) * np.sin(beta))
    return ax, ay


def f_ideal(q, u, ac, p):
    """4-state derivative; u = actual tilts [alpha, beta]."""
    ax, ay = accel(u[0], u[1], ac, p)
    return np.array([q[2], q[3], ax, ay])


def servo_rates(theta, cmd, p):
    """First-order servo with rate limit; cmd is saturated to the tilt limit."""
    lim = p["plate"]["tilt_limit"]
    cmd = np.clip(cmd, -lim, lim)
    rate = (cmd - theta) / p["actuator"]["tau"]
    rl = p["actuator"]["rate_limit"]
    return np.clip(rate, -rl, rl)


def f_servo(z, cmd, ac, p):
    """6-state derivative z = [x, y, vx, vy, alpha, beta]; cmd = commanded tilts."""
    ax, ay = accel(z[4], z[5], ac, p)
    th_dot = servo_rates(z[4:6], np.asarray(cmd, float), p)
    return np.array([z[2], z[3], ax, ay, th_dot[0], th_dot[1]])


def normal_accel(alpha, beta, ac, p):
    """N/m; the ball loses contact if this is <= 0."""
    return np.cos(beta) * (p["gravity"] * np.cos(alpha) + ac * np.sin(alpha))


def linear_model(p):
    """Continuous ideal model: q' = A q + B u + E ac, y = C q + D u."""
    k, gam = p["k"], p["gamma"]
    A = np.zeros((4, 4))
    A[0, 2] = A[1, 3] = 1.0
    B = np.zeros((4, 2))
    B[2, 0] = B[3, 1] = k
    E = np.array([[0.0], [0.0], [-gam], [0.0]])
    C = np.hstack([np.eye(2), np.zeros((2, 2))])
    D = np.zeros((2, 2))
    return A, B, C, D, E


def linear_servo_model(p):
    """Continuous 6-state model with first-order actuators (no rate limit)."""
    A, B, C, _, E = linear_model(p)
    tau = p["actuator"]["tau"]
    A6 = np.block([[A, B], [np.zeros((2, 4)), -np.eye(2) / tau]])
    B6 = np.vstack([np.zeros((4, 2)), np.eye(2) / tau])
    E6 = np.vstack([E, np.zeros((2, 1))])
    C6 = np.hstack([C, np.zeros((2, 2))])
    return A6, B6, C6, np.zeros((2, 2)), E6


def c2d(A, B, E, Ts):
    """Exact ZOH discretisation of [B E] via the augmented matrix exponential."""
    n, m = A.shape[0], B.shape[1] + E.shape[1]
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = np.hstack([B, E])
    Md = expm(M * Ts)
    Ad = Md[:n, :n]
    BEd = Md[:n, n:]
    return Ad, BEd[:, :B.shape[1]], BEd[:, B.shape[1]:]


def ctrb(A, B):
    n = A.shape[0]
    return np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])


def obsv(A, C):
    n = A.shape[0]
    return np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(n)])


def analyze_linear_model(p):
    A, B, C, D, E = linear_model(p)
    eigA = np.linalg.eigvals(A)
    return {
        "A": A, "B": B, "C": C, "D": D, "E": E,
        "eig": eigA,
        "rank_ctrb": int(np.linalg.matrix_rank(ctrb(A, B))),
        "rank_obsv": int(np.linalg.matrix_rank(obsv(A, C))),
        "geometric_mult_zero": int(4 - np.linalg.matrix_rank(A)),
        "disturbance_matched": bool(np.linalg.matrix_rank(np.hstack([B, E])) == np.linalg.matrix_rank(B)),
    }


def rot_validity(alpha, beta, alpha_dot, beta_dot, alpha_ddot, beta_ddot, x, y, vx, vy, p):
    """In-plane magnitude of the frame accelerations neglected by the quasi-static model (docs section 6).

    Tray-frame components: Omega = (-b', a' cos b, a' sin b),
    Omega' = (-b'', a'' cos b - a' b' sin b, a'' sin b + a' b' cos b), rho = (x, y, r), v = (vx, vy, 0);
    e = -Omega' x rho - Omega x (Omega x rho) - 2 Omega x v; returns |(e_x, e_y)|.
    """
    cb, sb = np.cos(beta), np.sin(beta)
    W = np.stack([-beta_dot, alpha_dot * cb, alpha_dot * sb], axis=-1)
    Wd = np.stack([-beta_ddot, alpha_ddot * cb - alpha_dot * beta_dot * sb,
                   alpha_ddot * sb + alpha_dot * beta_dot * cb], axis=-1)
    rho = np.stack([x, y, np.full_like(np.asarray(x, float), p["ball"]["radius"])], axis=-1)
    v = np.stack([vx, vy, np.zeros_like(np.asarray(vx, float))], axis=-1)
    e = -np.cross(Wd, rho) - np.cross(W, np.cross(W, rho)) - 2.0 * np.cross(W, v)
    return np.hypot(e[..., 0], e[..., 1])


def authority(p):
    return p["gamma"] * p["gravity"] * np.sin(p["plate"]["tilt_limit"])
