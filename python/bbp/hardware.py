"""Stage 5 hardware feasibility: tray properties, linkage Jacobian, plate moments and servo torques by
virtual work, linkage geometry checks, carriage/belt and camera requirements.

All masses/inertias come from config 'hardware' (ASSUMED). Results are REQUIREMENTS derived from
simulation, not manufacturer specifications. Dynamic loads use the second-order ('full2') servo
logs: the first-order servo's instantaneous rate jumps imply unbounded angular acceleration.
"""
import numpy as np

from . import model as M, mechanism as K


def tray_properties(p):
    """Mass, centre-of-mass offset below the pivot, and inertia about the pivot (tray frame)."""
    h = p["hardware"]["plate"]
    L = 2 * p["plate"]["half_width"]
    t, rho = h["thickness"], h["density"]
    m_plate = rho * L * L * t
    m_rim = rho * 4 * L * h["rim_height"] * h["rim_thickness"]
    m = m_plate + m_rim + h["extra_mass"]
    # plate occupies z in [-t, 0] (top surface in the pivot plane); rim z in [0, rim_height]
    z_plate, z_rim = -t / 2, h["rim_height"] / 2
    zc = (m_plate * z_plate + m_rim * z_rim) / m                     # extra mass assumed at the pivot
    # inertia about pivot axes x_T (= about y_T by symmetry) and about the normal
    I_plate_x = m_plate * (L ** 2 + t ** 2) / 12 + m_plate * z_plate ** 2
    I_rim_x = m_rim * (L ** 2 / 12 * 0.5 + (L / 2) ** 2 * 0.5 + h["rim_height"] ** 2 / 3)   # two walls ∥x + two ∥y
    I_x = I_plate_x + I_rim_x
    I_z = m_plate * L ** 2 / 6 + m_rim * (L / 2) ** 2 * 4 / 3
    return dict(mass=m, m_plate=m_plate, m_rim=m_rim, z_cm=zc, I=np.diag([I_x, I_x, I_z]))


def plate_to_horn_jacobian(p, alpha, beta, h=1e-7):
    """J = d(alpha, beta)/d(theta_x, theta_y) by inverting the (tested) inverse kinematics numerically."""
    L0 = K.linkage(p, 0.0, alpha, beta)
    Jinv = np.zeros((2, 2))                                            # d(theta)/d(alpha, beta)
    for j, (da, db) in enumerate(((h, 0.0), (0.0, h))):
        Lp, Lm = K.linkage(p, 0.0, alpha + da, beta + db), K.linkage(p, 0.0, alpha - da, beta - db)
        Jinv[:, j] = [(Lp["theta_x"] - Lm["theta_x"]) / (2 * h), (Lp["theta_y"] - Lm["theta_y"]) / (2 * h)]
    return np.linalg.inv(Jinv), L0


def plate_moment(p, tray, alpha, beta, ad, bd, add, bdd, ac, ball_xy, ball_force_T):
    """Moment [N m] the actuators must apply to the tray about the pivot (world frame).

    Tray: rigid body rotating with Omega about the pivot, pivot accelerating with a_c X.
    Loads: tray inertia, tray weight and carriage inertial force at the CoM, and the ball pressing on
    the tray with -F_c at the contact point (x, y, 0).
    """
    R = M.rotation(alpha, beta)
    W_T, Wd_T = M._omega(beta, ad, bd, add, bdd)
    I = tray["I"]
    M_inertia_T = I @ Wd_T + np.cross(W_T, I @ W_T)
    r_cm_T = np.array([0.0, 0.0, tray["z_cm"]])
    g_eff = np.array([-ac, 0.0, -p["gravity"]])                        # gravity minus pivot acceleration (world)
    M_ext_world = np.cross(R @ r_cm_T, tray["mass"] * g_eff)           # moment of weight + inertial force
    r_c_T = np.array([ball_xy[0], ball_xy[1], 0.0])
    M_ball_world = R @ np.cross(r_c_T, -np.asarray(ball_force_T))     # ball pushes on tray with -F_c
    # Euler: sum of moments = dH/dt  ->  M_act = R I Wd + ... - M_ext - M_ball
    return R @ M_inertia_T - M_ext_world - M_ball_world


def servo_torques(p, tray, alpha, beta, ad, bd, add, bdd, ac, ball_xy, ball_force_T):
    """Servo horn torques [N m] by virtual work: tau = J^T [M.Y, -M.x_T] (massless rigid rods)."""
    Mw = plate_moment(p, tray, alpha, beta, ad, bd, add, bdd, ac, ball_xy, ball_force_T)
    J, L0 = plate_to_horn_jacobian(p, alpha, beta)
    xT = M.rotation(alpha, beta)[:, 0]
    gen = np.array([Mw @ np.array([0.0, 1.0, 0.0]), -(Mw @ xT)])      # generalised forces on (alpha, beta)
    return J.T @ gen, J, L0


def transmission_angles(L):
    """Angle between horn and push-rod at each servo [deg]; 90 = ideal, near 0/180 = toggle (singular)."""
    out = []
    for s, tip, att in (("x", L["tip_x"], L["attach_x"]), ("y", L["tip_y"], L["attach_y"])):
        horn = tip - L[f"shaft_{s}"]
        rod = att - tip
        c = horn @ rod / (np.linalg.norm(horn) * np.linalg.norm(rod))
        out.append(np.degrees(np.arccos(np.clip(c, -1, 1))))
    return np.array(out)


def segment_distance(p1, p2, q1, q2):
    """Minimum distance between segments p1-p2 and q1-q2 (dense sampling, adequate for clearance checks)."""
    s = np.linspace(0, 1, 101)[:, None]
    P = p1 + s * (p2 - p1)
    Q = q1 + s * (q2 - q1)
    return float(np.min(np.linalg.norm(P[:, None, :] - Q[None, :, :], axis=2)))


def workspace_check(p, n=31):
    """Linkage over the full +-tilt_limit square: reachability, horn range, transmission angle, clearances,
    Jacobian conditioning."""
    lim = p["plate"]["tilt_limit"]
    post_bot, post_top = np.array([0, 0, 0.03]), np.array([0, 0, p["plate"]["pivot_height"] - 0.008])
    rows = []
    for a in np.linspace(-lim, lim, n):
        for b in np.linspace(-lim, lim, n):
            J, L = plate_to_horn_jacobian(p, a, b)
            ta = transmission_angles(L)
            rows.append(dict(alpha=a, beta=b, reachable=L["reachable"], theta_x=L["theta_x"], theta_y=L["theta_y"],
                             trans_x=ta[0], trans_y=ta[1], cond_J=np.linalg.cond(J),
                             rod_rod=segment_distance(L["tip_x"], L["attach_x"], L["tip_y"], L["attach_y"]),
                             rod_post=min(segment_distance(L["tip_x"], L["attach_x"], post_bot, post_top),
                                          segment_distance(L["tip_y"], L["attach_y"], post_bot, post_top)),
                             tip_above_deck=min(L["tip_x"][2], L["tip_y"][2]) - 0.03))
    return rows


def carriage_requirements(p):
    c, h = p["carriage"], p["hardware"]["carriage"]
    F = h["moving_mass"] * c["a_max"] + h["rail_friction_force"]
    r = h["pulley_pitch_radius"]
    return dict(belt_force_N=F, pulley_torque_Nm=F * r, pulley_speed_rpm=c["v_max"] / r * 60 / (2 * np.pi),
                mech_power_W=F * c["v_max"])


def camera_requirements(p, v_ball_max):
    cam = p["hardware"]["camera"]
    sigma = p["sensor"]["position_noise_std"]
    px = sigma / cam["centroid_noise_px"]                              # footprint per pixel for the noise budget
    return dict(pixel_footprint_max_mm=1e3 * px, min_pixels_across=int(np.ceil(cam["field_of_view"] / px)),
                motion_blur_mm=1e3 * v_ball_max * cam["exposure"], frame_rate_Hz=1 / p["sensor"]["sample_time"])
