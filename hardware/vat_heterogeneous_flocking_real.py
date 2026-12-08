#!/usr/bin/env python3
"""
SwarmLab — Heterogeneous VAT Flocking Controller
Implements Bonnefond's VAT Flocking Model (Vasarhelyi + Attraction, IROS 2021 & PhD Thesis 2023)
updated with Drone-Type-Specific Anisotropic Avoidance Envelopes calibrated from simulation & flight data:
  - Crazyflie 2.1 (27g):   R_xy = 0.28m, Z_down = 0.38m, Z_up = 0.16m
  - Crazyflie Bolt (350g): R_xy = 0.40m, Z_down = 1.30m, Z_up = 0.20m
  - Heavy Quad (2.0kg):    R_xy = 0.70m, Z_down = 2.20m, Z_up = 0.25m
"""

import numpy as np
import math


def _unit_vec(v):
    norm = float(np.linalg.norm(v))
    if norm < 1e-6:
        return np.zeros_like(v, dtype=float)
    return v / norm


def _vel_decay_lin_sqrt(dist, p, acc, vmax, r0):
    """Vasarhelyi (2018) / Bonnefond (2021) piecewise linear-sqrt braking curve."""
    d = dist - r0
    if d <= 0.0:
        return 0.0
    a_p2 = acc / (p * p) if p > 1e-6 else 0.0
    if d < a_p2:
        val = d * p
    else:
        val = math.sqrt(max(0.0, 2.0 * acc * d - (acc / p) ** 2))
    return min(vmax, val) if vmax > 0.0 else val

# Calibrated Heterogeneous Avoidance Envelopes per Drone Type (from & Simulation Experiments)
HETEROGENEOUS_AVOIDANCE_PROFILES = {
    "CRAZYFLIE": {
        "mass_kg": 0.027,
        "tip_radius": 0.0685, # Arm (4.6cm) + Prop radius (2.25cm)
        "R_xy": 0.28,         # Lateral side-by-side safety radius (m)
        "Z_down": 0.38,       # Downwash depth below rotor (m)
        "Z_up": 0.16,         # Over-crossing clearance above rotor (m)
        "tan_alpha": 0.15,    # Jet cone expansion slope
        "gain": 0.90
    },
    "BOLT": {
        "mass_kg": 0.350,
        "tip_radius": 0.1225, # Arm (8.5cm) + Prop radius (3.75cm)
        "R_xy": 0.40,
        "Z_down": 1.30,
        "Z_up": 0.20,
        "tan_alpha": 0.17,
        "gain": 1.35
    },
    "HEAVY_QUAD": {
        "mass_kg": 2.000,
        "tip_radius": 0.300,  # Arm (21cm) + Prop radius (9cm)
        "R_xy": 0.70,
        "Z_down": 2.20,
        "Z_up": 0.25,
        "tan_alpha": 0.20,
        "gain": 1.85
    }
}


def compute_heterogeneous_aero_avoidance(positions, drone_types, which_uri, envelope_scale=1.0, box=None):
    """
    Two-shell heterogeneous avoidance: keeps a fixed physical propeller-collision floor
    r_coll = tip_i + tip_j + 0.04m and scales only the extra wind bubble by envelope_scale.
    """
    avoid_vel = np.zeros(3)
    p_i = positions[which_uri]
    type_i = drone_types.get(which_uri, "CRAZYFLIE")
    prof_i = HETEROGENEOUS_AVOIDANCE_PROFILES[type_i]
    mass_i = prof_i["mass_kg"]
    kappa = max(0.0, min(2.0, float(envelope_scale)))

    for uri_j, p_j in positions.items():
        if uri_j == which_uri:
            continue

        type_j = drone_types.get(uri_j, "CRAZYFLIE")
        prof_j = HETEROGENEOUS_AVOIDANCE_PROFILES[type_j]

        diff = p_i - p_j  # ENU frame: diff[0]=dx, diff[1]=dy, diff[2]=dz (vertical altitude)
        d_xy = math.hypot(diff[0], diff[1])
        dz = diff[2]      # +dz: agent i is ABOVE neighbor j; -dz: agent i is BELOW neighbor j

        r_coll = max(0.16, prof_i["tip_radius"] + prof_j["tip_radius"] + 0.04)
        z_coll = 0.16 if type_j == "HEAVY_QUAD" else 0.11

        z_wake = prof_j["Z_up"] if dz >= 0.0 else prof_j["Z_down"]
        z_lim = z_coll + kappa * max(0.0, z_wake - z_coll)
        r_base = r_coll + kappa * max(0.0, prof_j["R_xy"] - r_coll)
        r_cone = r_base + max(0.0, -dz) * prof_j["tan_alpha"] * kappa

        norm_xy = d_xy / max(0.05, r_cone)
        norm_z = abs(dz) / max(0.05, z_lim)
        s_metric = math.hypot(norm_xy, norm_z)

        if s_metric < 1.0:
            urgency = (1.0 - s_metric) ** 2
            if d_xy > 1e-3:
                horiz_dir = np.array([diff[0] / d_xy, diff[1] / d_xy, 0.0])
            else:
                horiz_dir = np.array([1.0, 0.0, 0.0])

            strength = prof_j["gain"] * urgency
            avoid_vel += horiz_dir * strength

            # Experimental Rule (Section III.4.3):
            # Lighter followers privilege passing ABOVE a heavier leader rather than below!
            if dz >= -0.20 and mass_i <= prof_j["mass_kg"]:
                avoid_vel[2] += strength * 0.55

    return avoid_vel


def compute_vat_heterogeneous_velocity(
    positions,
    velocities,
    drone_types,
    which_uri,
    v_flock=0.25,
    r0_att=1.10,
    p_att=0.35,
    c_frict=1.20,
    v_frict=0.15,
    acc_frict=0.80,
    p_frict=3.50,
    r0_frict=0.50,
    vmax=0.40,
    envelope_scale=1.0
):
    """
    Full Bonnefond VAT Flocking Law (Eq. 8 of Bonnefond, Simonin, Guerin-Lassous 2021)
    augmented with Drone-Type-Specific Heterogeneous Avoidance scaled by envelope_scale.
    """
    vel_i = velocities[which_uri]
    p_i = positions[which_uri]
    kappa = max(0.25, min(2.0, float(envelope_scale)))

    # 1. Self-propulsion term
    v_spp = v_flock * _unit_vec(vel_i)

    # 2. Drone-type-specific heterogeneous avoidance (replaces homogeneous spherical repulsion)
    v_avoid = compute_heterogeneous_aero_avoidance(positions, drone_types, which_uri, envelope_scale=kappa)

    # 3. Half-spring attraction (cohesion for q_ij > r0_att) & Vasarhelyi viscous friction alignment
    v_att = np.zeros(3)
    v_frict_vec = np.zeros(3)

    for uri_j, p_j in positions.items():
        if uri_j == which_uri:
            continue
        diff_ji = p_j - p_i
        dist = float(np.linalg.norm(diff_ji))
        if dist < 1e-4:
            continue

        type_j = drone_types.get(uri_j, "CRAZYFLIE")
        prof_j = HETEROGENEOUS_AVOIDANCE_PROFILES[type_j]
        r_coll_j = max(0.16, HETEROGENEOUS_AVOIDANCE_PROFILES[drone_types.get(which_uri, "CRAZYFLIE")]["tip_radius"] + prof_j["tip_radius"] + 0.04)
        r_eff_j = r_coll_j + kappa * max(0.0, prof_j["R_xy"] - r_coll_j)
        r_att_eff = max(r0_att * (0.45 + 0.55 * kappa), r_eff_j + 0.14)

        if dist > r_att_eff:
            v_att += p_att * (dist - r_att_eff) * (diff_ji / dist)

        v_diff = velocities[uri_j] - vel_i
        speed_diff = float(np.linalg.norm(v_diff))
        if speed_diff > 1e-4:
            v_allow = max(v_frict, _vel_decay_lin_sqrt(dist, p_frict, acc_frict, vmax, r0_frict))
            if speed_diff > v_allow:
                v_frict_vec += c_frict * (speed_diff - v_allow) * (v_diff / speed_diff)

    v_desired = v_spp + v_avoid + v_att + v_frict_vec
    norm_d = float(np.linalg.norm(v_desired))
    if norm_d > vmax and norm_d > 1e-5:
        v_desired = v_desired * (vmax / norm_d)

    return v_desired
