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


def _omega(beta, ad, bd, add, bdd):
    cb, sb = np.cos(beta), np.sin(beta)
    W = np.array([-bd, ad * cb, ad * sb])
    Wd = np.array([-bdd, add * cb - ad * bd * sb, add * sb + ad * bd * cb])
    return W, Wd


def accel_full(q, alpha, beta, ad, bd, add, bdd, ac, p):
    """Rigid-body rolling (no slip) on a rotating, translating plate (docs section 6.2).

    q = [x, y, vx, vy, w_n] with w_n the ball's spin about the plate normal RELATIVE to the plate.
    rho'' = gamma * { [f - W' x rho - W x (W x rho) - 2 W x v]_t - c r [W' x n + (W x w_r) x n]_t },
    w_n'  = -(W')_n - (W x w_r)_n,   w_r = (n x v)/r + w_n n,   c = I/(m r^2).
    Returns (ax, ay, w_n_dot).
    """
    r, c = p["ball"]["radius"], p["ball"]["inertia_coeff"]
    W, Wd = _omega(beta, ad, bd, add, bdd)
    R = rotation(alpha, beta)
    f = R.T @ np.array([-ac, 0.0, -p["gravity"]])
    rho = np.array([q[0], q[1], r])
    v = np.array([q[2], q[3], 0.0])
    n = np.array([0.0, 0.0, 1.0])
    wr = np.array([-q[3] / r, q[2] / r, q[4]])
    Wxwr = np.cross(W, wr)
    br = f - np.cross(Wd, rho) - np.cross(W, np.cross(W, rho)) - 2.0 * np.cross(W, v) \
        - c * r * (np.cross(Wd, n) + np.cross(Wxwr, n))
    g = p["gamma"]
    return g * br[0], g * br[1], -Wd[2] - Wxwr[2]


def _servo_kin(z, cmd, p):
    th = z[4:6]
    lim, tau, rl = p["plate"]["tilt_limit"], p["actuator"]["tau"], p["actuator"]["rate_limit"]
    unsat = (np.clip(np.asarray(cmd, float), -lim, lim) - th) / tau
    rate = servo_rates(th, cmd, p)
    thdd = np.where(np.abs(unsat) < rl, -rate / tau, 0.0)   # d/dt of the first-order servo rate
    return rate, thdd


def f_servo_full(z, cmd, ac, p):
    """7-state full model z = [x, y, vx, vy, alpha, beta, w_n] with first-order rate-limited servos.

    Command-update rate jumps are applied as impulses by the engine (full_impulse).
    """
    rate, thdd = _servo_kin(z, cmd, p)
    ax, ay, wnd = accel_full(np.r_[z[:4], z[6]], z[4], z[5], rate[0], rate[1], thdd[0], thdd[1], ac, p)
    return np.array([z[2], z[3], ax, ay, rate[0], rate[1], wnd])


def full_impulse(z, cmd_old, cmd_new, p):
    """Jumps (dvx, dvy, dw_n) from integrating the W' terms across a servo-rate jump dW."""
    dr = servo_rates(z[4:6], np.asarray(cmd_new, float), p) - servo_rates(z[4:6], np.asarray(cmd_old, float), p)
    dW, _ = _omega(z[5], dr[0], dr[1], 0.0, 0.0)
    r, c, g = p["ball"]["radius"], p["ball"]["inertia_coeff"], p["gamma"]
    rho, n = np.array([z[0], z[1], r]), np.array([0.0, 0.0, 1.0])
    j = -g * (np.cross(dW, rho) + c * r * np.cross(dW, n))
    return np.array([j[0], j[1], -dW[2]])


def contact_full(q, alpha, beta, ad, bd, add, bdd, ac, p):
    """Contact reaction per unit ball mass, recovered from the full model (docs section 6.3).

    F_c/m = rho'' + W' x rho + W x (W x rho) + 2 W x v - f   (tray-frame components, rho''_n = 0)
    Returns (N/m, F_t/m as a 2-vector). N/m <= 0 means contact loss; |F_t|/N is the friction
    coefficient needed for rolling without slip.
    """
    r = p["ball"]["radius"]
    W, Wd = _omega(beta, ad, bd, add, bdd)
    f = rotation(alpha, beta).T @ np.array([-ac, 0.0, -p["gravity"]])
    rho = np.array([q[0], q[1], r])
    v = np.array([q[2], q[3], 0.0])
    ax, ay, _ = accel_full(q, alpha, beta, ad, bd, add, bdd, ac, p)
    spec = np.array([ax, ay, 0.0]) + np.cross(Wd, rho) + np.cross(W, np.cross(W, rho)) + 2.0 * np.cross(W, v) - f
    return spec[2], spec[:2]


def mu_required(N, Ft):
    """Friction coefficient needed for rolling without slip; inf when contact is lost (N <= 0)."""
    return float(np.hypot(*Ft) / N) if N > 0 else np.inf


def contact_state(z, cmd, ac, p, variant):
    """(N/m, mu_required) for a plant state. Quasi-static formulas for 'ideal'/'servo'; full recovery for 'full'/'full2'."""
    if variant in ("full", "full2"):
        rate, thdd = (z[7:9], servo2_accel(z, cmd, p)) if variant == "full2" else _servo_kin(z, cmd, p)
        N, Ft = contact_full(np.r_[z[:4], z[6]], z[4], z[5], rate[0], rate[1], thdd[0], thdd[1], ac, p)
        return N, mu_required(N, Ft)
    tilt = z[4:6] if variant == "servo" else np.asarray(cmd, float)
    f = rotation(tilt[0], tilt[1]).T @ np.array([-ac, 0.0, -p["gravity"]])
    N = -f[2]
    return N, mu_required(N, (p["gamma"] - 1.0) * f[:2])


def servo2_accel(z, cmd, p):
    """Second-order servo (sensitivity variant): theta'' = wn^2 (sat(cmd) - theta) - 2 zeta wn theta'.

    Angular acceleration is bounded and the rate is continuous, so no command-update impulses occur.
    The rate limit holds theta' at +-rate_limit (acceleration set to 0 while pushing further).
    """
    s = p["actuator"]["second_order"]
    wn, zeta = s["wn"], s["zeta"]
    lim, rl = p["plate"]["tilt_limit"], p["actuator"]["rate_limit"]
    th, rate = z[4:6], z[7:9]
    acc = wn ** 2 * (np.clip(np.asarray(cmd, float), -lim, lim) - th) - 2.0 * zeta * wn * rate
    return np.where((np.abs(rate) >= rl) & (acc * np.sign(rate) > 0), 0.0, acc)


def f_servo2_full(z, cmd, ac, p):
    """9-state sensitivity plant z = [x, y, vx, vy, alpha, beta, w_n, alpha_dot, beta_dot]: full rolling
    model + second-order servo (bounded angular acceleration, no impulses)."""
    rate = z[7:9]
    thdd = servo2_accel(z, cmd, p)
    ax, ay, wnd = accel_full(np.r_[z[:4], z[6]], z[4], z[5], rate[0], rate[1], thdd[0], thdd[1], ac, p)
    return np.array([z[2], z[3], ax, ay, rate[0], rate[1], wnd, thdd[0], thdd[1]])


def impulse_normal_jump(z, cmd_old, cmd_new, p):
    """Normal velocity jump of the plate point under the ball at a first-order-servo rate jump [m/s].

    Negative = the plate surface jumps AWAY from the ball, which a real (acceleration-limited) servo
    cannot do; used as a diagnostic of the first-order idealisation, not as physics.
    """
    dr = servo_rates(z[4:6], np.asarray(cmd_new, float), p) - servo_rates(z[4:6], np.asarray(cmd_old, float), p)
    dW, _ = _omega(z[5], dr[0], dr[1], 0.0, 0.0)
    return float(np.cross(dW, np.array([z[0], z[1], p["ball"]["radius"]]))[2])
