#!/usr/bin/env python3
"""Generate standalone open-source assets for NEREUS RT without any restricted thesis weights or datasets.

Deterministically builds:
  1. models/nereus_open_baseline.nrtw      (70-tensor passive NRTW0001 bundle: Seed0 enc/res, b3, het, e4_op)
  2. models/open_runtime_config.json       (first-principles 52m twin-azimuth patrol vessel + nominal OOD bank)
  3. models/open_baseline_manifest.json    (SHA-256 checksums and open provenance metadata)
  4. tests/parity/fixtures/open_baseline_vectors.json (independent FP64 mathematical reference vectors)
"""
from __future__ import annotations

import hashlib
import json
import math
import pathlib
import struct


ROOT = pathlib.Path(__file__).resolve().parent.parent

# First-principles 52 m twin-azimuth coastal patrol vessel parameters (rounded SI units)
OPEN_PATROL_VESSEL = {
    "mass": [
        [400000.0, 0.0, 0.0],
        [0.0, 1500000.0, -700000.0],
        [0.0, -700000.0, 75000000.0],
    ],
    "linear": [
        [26000.0, 0.0, 0.0],
        [0.0, 240000.0, -300000.0],
        [0.0, -300000.0, 72000000.0],
    ],
    "quadratic": [15000.0, 80.0, 1000000000.0],
    "strip_x": [-24.0, -18.0, -12.0, -6.0, 6.0, 12.0, 18.0, 24.0],
    "strip_weight": [40000.0, 80000.0, 110000.0, 130000.0, 130000.0, 110000.0, 80000.0, 40000.0],
    "lbp": 52.0,
    "beam": 8.8,
    "rho": 1025.0,
    "propeller_diameter": 0.75,
    "wake_fraction": 0.25,
    "propeller_separation": 8.0,
    "propeller_x": -25.0,
    "ahead_thrust_polynomial": [],
    "thrust_coefficient": 3.2,
    "reverse_thrust_coefficient": 1.6,
    "propulsion": "twin_azimuth",
    "wind_is_apparent": False,
}


def wrap_pi(x: float) -> float:
    r = math.fmod(x + math.pi, 2.0 * math.pi)
    if r < 0.0:
        r += 2.0 * math.pi
    return r - math.pi


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def sigmoid(x: float) -> float:
    if x >= 0.0:
        return 1.0 / (1.0 + math.exp(-x))
    e = math.exp(x)
    return e / (1.0 + e)


def sinc_cosc(theta: float) -> tuple[float, float]:
    if abs(theta) < 1e-4:
        t2 = theta * theta
        t4 = t2 * t2
        return 1.0 - t2 / 6.0 + t4 / 120.0, 0.5 * theta - (theta * t2) / 24.0 + (theta * t4) / 720.0
    return math.sin(theta) / theta, (1.0 - math.cos(theta)) / theta


def solve_spd_3x3(A: list[list[float]], b: list[float]) -> list[float]:
    s = [1.0 / math.sqrt(max(abs(A[i][i]), 1e-12)) for i in range(3)]
    a = [[s[i] * A[i][j] * s[j] for j in range(3)] for i in range(3)]
    bv = [s[i] * b[i] for i in range(3)]
    adj00 = a[1][1] * a[2][2] - a[1][2] * a[2][1]
    adj10 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0])
    adj20 = a[1][0] * a[2][1] - a[1][1] * a[2][0]
    det = a[0][0] * adj00 + a[0][1] * adj10 + a[0][2] * adj20
    if abs(det) <= 1e-18:
        det = 1e-18 if det >= 0.0 else -1e-18
    inv = 1.0 / det
    adj01 = -(a[0][1] * a[2][2] - a[0][2] * a[2][1])
    adj02 = a[0][1] * a[1][2] - a[0][2] * a[1][1]
    adj11 = a[0][0] * a[2][2] - a[0][2] * a[2][0]
    adj12 = -(a[0][0] * a[1][2] - a[0][2] * a[1][0])
    adj21 = -(a[0][0] * a[2][1] - a[0][1] * a[2][0])
    adj22 = a[0][0] * a[1][1] - a[0][1] * a[1][0]
    y0 = (adj00 * bv[0] + adj01 * bv[1] + adj02 * bv[2]) * inv
    y1 = (adj10 * bv[0] + adj11 * bv[1] + adj12 * bv[2]) * inv
    y2 = (adj20 * bv[0] + adj21 * bv[1] + adj22 * bv[2]) * inv
    return [y0 * s[0], y1 * s[1], y2 * s[2]]


def se2_pose_step(east: float, north: float, psi: float, nu_prev: list[float], nu_next: list[float], dt: float) -> tuple[float, float, float]:
    ub = 0.5 * (nu_prev[0] + nu_next[0])
    vb = 0.5 * (nu_prev[1] + nu_next[1])
    rb = 0.5 * (nu_prev[2] + nu_next[2])
    theta = rb * dt
    sc, cc = sinc_cosc(theta)
    du_b = dt * (sc * ub - cc * vb)
    dv_b = dt * (cc * ub + sc * vb)
    s0, c0 = math.sin(psi), math.cos(psi)
    return east + du_b * s0 + dv_b * c0, north + du_b * c0 - dv_b * s0, psi + theta


def compute_D_M_tau(vp: dict, x: list[float], ctrl: list[float]) -> tuple[list[list[float]], list[list[float]], list[float], list[float]]:
    u, v, r = x[3], x[4], x[5]
    d_dia = vp["propeller_diameter"]
    n = ctrl[1]
    kt = vp["thrust_coefficient"] if n >= 0.0 else vp["reverse_thrust_coefficient"]
    thrust = vp["rho"] * (d_dia ** 4) * kt * n * abs(n)
    angles = [ctrl[2], ctrl[3]]
    ys = [-vp["propeller_separation"] / 2.0, vp["propeller_separation"] / 2.0]
    fx = fy = fn = 0.0
    for ang, y in zip(angles, ys):
        tx = thrust * math.cos(ang)
        ty = thrust * math.sin(ang)
        fx += tx
        fy += ty
        fn += vp["propeller_x"] * ty - y * tx

    M = [row[:] for row in vp["mass"]]
    mom = [M[i][0] * u + M[i][1] * v + M[i][2] * r for i in range(3)]
    tau = [
        fx - (-mom[1] * r),
        fy - (mom[0] * r),
        fn - (mom[1] * u - mom[0] * v),
    ]
    D = [row[:] for row in vp["linear"]]
    nu = [u, v, r]
    for i in range(3):
        D[i][i] += vp["quadratic"][i] * math.sqrt(nu[i] * nu[i] + 1e-10)
    s0 = s1 = s2 = 0.0
    for sx, sw in zip(vp["strip_x"], vp["strip_weight"]):
        loc = v + r * sx
        alpha = sw * math.sqrt(loc * loc + 1e-10)
        s0 += alpha
        s1 += alpha * sx
        s2 += alpha * sx * sx
    D[1][1] += s0
    D[1][2] += s1
    D[2][1] += s1
    D[2][2] += s2
    return D, M, mom, tau


def ref_ctrv(x0: list[float]) -> list[list[float]]:
    east, north, psi = x0[0], x0[1], x0[2]
    nu = [x0[3], x0[4], x0[5]]
    traj = []
    for _ in range(120):
        sc, cc = sinc_cosc(nu[2])
        du_b = sc * nu[0] - cc * nu[1]
        dv_b = cc * nu[0] + sc * nu[1]
        s0, c0 = math.sin(psi), math.cos(psi)
        east += du_b * s0 + dv_b * c0
        north += du_b * c0 - dv_b * s0
        psi += nu[2]
        traj.append([east, north, psi, nu[0], nu[1], nu[2]])
    return traj


def ref_physics(
    vp: dict,
    x0: list[float],
    d0: list[float],
    ctrl0: list[float],
    nu_kin: list[list[float]],
    cond_mode: bool,
    fc: list[list[float]] | None,
    d0_gate_logits: list[float],
    log_dtau_scale: list[float],
    d_tau: list[float],
    d_max: list[float],
    alpha_0: float,
    tau_blend: float,
    short_step_s: float,
    s_turn: float,
    tau_w: float,
    res_l_bias: float | None = None,
    gate_val: float = 0.0,
) -> list[list[float]]:
    sig_0 = sigmoid(s_turn / tau_w)
    def ph_residual(x: list[float]) -> list[float]:
        if res_l_bias is None:
            return [0.0, 0.0, 0.0]
        inv_s_nu = [0.125, 0.5, 1.0 / 0.22]
        p0 = 240000.0
        r_bound = 2.0
        q = [x[3] * inv_s_nu[0], x[4] * inv_s_nu[1], x[5] * inv_s_nu[2]]
        sqrt_gate = math.sqrt(max(0.0, gate_val))
        def softplus(v: float) -> float:
            if v > 20.0: return v
            if v < -20.0: return math.exp(v)
            return math.log1p(math.exp(v))
        d_l = r_bound * softplus(res_l_bias - 2.0) * sqrt_gate
        return [-p0 * (d_l * d_l * q[i]) * inv_s_nu[i] for i in range(3)]
    d_eff = [clamp(d0[i], -d_max[i], d_max[i]) * sigmoid(d0_gate_logits[i]) for i in range(3)]
    tau_eff = [d_tau[i] * math.exp(clamp(log_dtau_scale[i], -1.8, 0.8)) for i in range(3)]
    pos_e, pos_n, psi_pose = x0[0], x0[1], x0[2]
    x_cur = x0[:]
    nu_prev = x0[3:6]
    traj = []
    for sec in range(120):
        n_sub = int(round(1.0 / short_step_s)) if sec < 60 else 1
        dt = 1.0 / n_sub
        for sub in range(n_sub):
            t_mid = sec + (sub + 0.5) * dt
            if cond_mode and fc is not None:
                ctrl_eff = fc[sec][:]
            else:
                gc = sigmoid((s_turn - t_mid) / tau_w) / sig_0
                ctrl_eff = [ctrl0[0] * gc, ctrl0[1], ctrl0[2] * gc, ctrl0[3] * gc]
            d_s = [d_eff[i] * math.exp(-t_mid / tau_eff[i]) for i in range(3)]
            D, M, mom0, tau_b = compute_D_M_tau(vp, x_cur, ctrl_eff)
            res_f = ph_residual(x_cur)
            lhs = [[M[i][j] + dt * D[i][j] for j in range(3)] for i in range(3)]
            rhs = [mom0[i] + dt * (tau_b[i] + d_s[i] + res_f[i]) for i in range(3)]
            nu_next = solve_spd_3x3(lhs, rhs)
            nu_hat = nu_next[:]
            if len(nu_kin) > 0 and t_mid <= 60.0 and alpha_0 > 0.0:
                k_idx = max(0, min(len(nu_kin) - 1, int(round(t_mid / 0.2 - 0.5))))
                al = alpha_0 * math.exp(-((t_mid / tau_blend) ** 2))
                for i in range(3):
                    nu_hat[i] = al * nu_kin[k_idx][i] + (1.0 - al) * nu_next[i]
            pos_e, pos_n, psi_pose = se2_pose_step(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt)
            x_cur = [pos_e, pos_n, psi_pose, nu_hat[0], nu_hat[1], nu_hat[2]]
            nu_prev = nu_hat
        traj.append(x_cur[:])
    return traj


def extract_ood_features(x0: list[float], ctrl0: list[float], backtest_err: float, ar0_abs: float) -> list[float]:
    u, v, r = x0[3], x0[4], x0[5]
    spd = math.hypot(u, v)
    beta = math.atan2(v, max(abs(u), 0.5))
    az_m = 0.5 * (ctrl0[2] + ctrl0[3])
    az_diff = ctrl0[2] - ctrl0[3]
    bt = math.log1p(max(backtest_err, 0.0))
    return [u, v, r, spd, beta, u * abs(r), ctrl0[1], math.sin(az_m), math.cos(az_m), math.sin(az_diff), ar0_abs, bt]


def ood_eval(feats: list[float], ood_cfg: dict) -> tuple[float, float]:
    mean = ood_cfg["mean"]
    std = ood_cfg["std"]
    fs = [(feats[c] - mean[c]) / max(1e-6, std[c]) for c in range(12)]
    dists = []
    for row in ood_cfg["ref_bank"]:
        d = math.sqrt(sum((fs[c] - row[c]) ** 2 for c in range(12)))
        dists.append(d)
    dists.sort()
    dk = dists[min(len(dists) - 1, ood_cfg["k_nn"] - 1)]
    g = sigmoid((ood_cfg["d0"] - dk) / max(ood_cfg["temp"], 1e-4))
    if ood_cfg["min_gate"] > 0.0:
        g = ood_cfg["min_gate"] + (1.0 - ood_cfg["min_gate"]) * g
    return dk, g


def build_nrtw_tensors() -> dict[str, tuple[tuple[int, ...], list[float]]]:
    tensors: dict[str, tuple[tuple[int, ...], list[float]]] = {}

    def z(shape: tuple[int, ...]) -> list[float]:
        n = 1
        for d in shape:
            n *= d
        return [0.0] * n

    for br in ["fast", "maneuver", "momentum", "persistent"]:
        tensors[f"enc.{br}.conv.weight"] = ((12, 8, 3), z((12, 8, 3)))
        tensors[f"enc.{br}.conv.bias"] = ((12,), z((12,)))
        tensors[f"enc.{br}.gru.W"] = ((36, 12), z((36, 12)))
        tensors[f"enc.{br}.gru.R"] = ((36, 12), z((36, 12)))
        tensors[f"enc.{br}.gru.B"] = ((72,), z((72,)))
        tensors[f"enc.{br}.proj.weight"] = ((12, 24), z((12, 24)))
        tensors[f"enc.{br}.proj.bias"] = ((12,), z((12,)))
    tensors["enc.branch_gates.weight"] = ((4, 52), z((4, 52)))
    tensors["enc.branch_gates.bias"] = ((4,), z((4,)))
    tensors["enc.radar_proj.weight"] = ((8, 6), z((8, 6)))
    tensors["enc.radar_proj.bias"] = ((8,), z((8,)))
    tensors["enc.fusion.weight"] = ((16, 56), z((16, 56)))
    tensors["enc.fusion.bias"] = ((16,), z((16,)))
    tensors["enc.ctrl_relax.weight"] = ((2, 20), z((2, 20)))
    tensors["enc.ctrl_relax.bias"] = ((2,), [-0.3, -1.0])

    tensors["res.trunk.0.weight"] = ((56, 41), z((56, 41)))
    tensors["res.trunk.0.bias"] = ((56,), z((56,)))
    tensors["res.trunk.2.weight"] = ((56, 56), z((56, 56)))
    tensors["res.trunk.2.bias"] = ((56,), z((56,)))
    tensors["res.j_head.weight"] = ((3, 56), z((3, 56)))
    tensors["res.j_head.bias"] = ((3,), z((3,)))
    tensors["res.l_head.weight"] = ((6, 56), z((6, 56)))
    tensors["res.l_head.bias"] = ((6,), [-14.0, -14.0, -14.0, 0.0, 0.0, 0.0])
    tensors["res.g_act_head.weight"] = ((12, 56), z((12, 56)))
    tensors["res.g_act_head.bias"] = ((12,), z((12,)))
    tensors["res.env_head.weight"] = ((3, 23), z((3, 23)))
    tensors["res.env_head.bias"] = ((3,), z((3,)))

    # B3 passive gates: prioritize calibrated IMEX physics (slot 3) and CTRV (slot 1)
    tensors["b3.net.0.weight"] = ((32, 12), z((32, 12)))
    tensors["b3.net.0.bias"] = ((32,), z((32,)))
    tensors["b3.net.2.weight"] = ((32, 32), z((32, 32)))
    tensors["b3.net.2.bias"] = ((32,), z((32,)))
    tensors["b3.net.4.weight"] = ((24, 32), z((24, 32)))
    b3_b = [0.0] * 24
    for h in range(4):
        b3_b[h * 6 + 3] = 2.0  # Calibrated_Physics_IMEX
        b3_b[h * 6 + 1] = 0.5  # Kinematic_CTRV
    tensors["b3.net.4.bias"] = ((24,), b3_b)

    # Neutral smooth uncertainty schedule
    tensors["het.net.0.weight"] = ((40, 37), z((40, 37)))
    tensors["het.net.0.bias"] = ((40,), z((40,)))
    tensors["het.net.2.weight"] = ((20, 40), z((20, 40)))
    tensors["het.net.2.bias"] = ((20,), z((20,)))
    tensors["het.net.4.weight"] = ((8, 20), z((8, 20)))
    het_knots = [2.2, 7.5, 28.0, 95.0, 1.8, 5.5, 16.0, 48.0]
    tensors["het.net.4.bias"] = ((8,), [math.log(v) for v in het_knots])

    interp = [0.0] * (120 * 5)
    ks = [1.0, 15.0, 30.0, 60.0, 120.0]
    for s in range(120):
        t = float(s + 1)
        for i in range(4):
            upper = (t <= ks[i + 1]) if i == 3 else (t < ks[i + 1])
            if t >= ks[i] and upper:
                w = (t - ks[i]) / max(1e-6, ks[i + 1] - ks[i])
                interp[s * 5 + i] = 1.0 - w
                interp[s * 5 + i + 1] = w
                break
    tensors["het.interp_mat"] = ((120, 5), interp)

    # Zero-modulation E4 operational layer + quartic Bezier basis [180, 5]
    tensors["e4_op.net.0.weight"] = ((48, 117), z((48, 117)))
    tensors["e4_op.net.0.bias"] = ((48,), z((48,)))
    tensors["e4_op.net.2.weight"] = ((48, 48), z((48, 48)))
    tensors["e4_op.net.2.bias"] = ((48,), z((48,)))
    tensors["e4_op.net.4.weight"] = ((60, 48), z((60, 48)))
    tensors["e4_op.net.4.bias"] = ((60,), z((60,)))
    tensors["e4_op.norm_mu"] = ((117,), z((117,)))
    tensors["e4_op.norm_sd"] = ((117,), [1.0] * 117)
    basis = []
    for s in range(180):
        u = s / 179.0
        om = 1.0 - u
        basis.extend([
            om ** 4,
            4.0 * u * (om ** 3),
            6.0 * (u ** 2) * (om ** 2),
            4.0 * (u ** 3) * om,
            u ** 4,
        ])
    tensors["e4_op.basis_substeps"] = ((180, 5), basis)
    return tensors


def write_nrtw(path: pathlib.Path, tensors: dict[str, tuple[tuple[int, ...], list[float]]]) -> str:
    buf = bytearray()
    buf.extend(b"NRTW0001")
    buf.extend(struct.pack("<I", len(tensors)))
    for name, (shape, vals) in tensors.items():
        nb = name.encode("utf-8")
        dims4 = list(shape) + [1] * (4 - len(shape))
        buf.extend(struct.pack("<H", len(nb)))
        buf.extend(nb)
        buf.extend(struct.pack("<B", len(shape)))
        buf.extend(struct.pack("<4I", *dims4))
        buf.extend(struct.pack("<I", len(vals)))
        buf.extend(struct.pack(f"<{len(vals)}f", *vals))
    path.write_bytes(bytes(buf))
    return hashlib.sha256(bytes(buf)).hexdigest()


def blend_b3(trajs: list[list[list[float]]], b3_biases: list[float]) -> list[list[float]]:
    exps = [math.exp(b3_biases[i]) for i in range(6)]
    s = sum(exps)
    w = [e / s for e in exps]
    out = []
    for t in range(120):
        e = sum(w[m] * trajs[m][t][0] for m in range(6))
        n = sum(w[m] * trajs[m][t][1] for m in range(6))
        sp = sum(w[m] * math.sin(trajs[m][t][2]) for m in range(6))
        cp = sum(w[m] * math.cos(trajs[m][t][2]) for m in range(6))
        u = sum(w[m] * trajs[m][t][3] for m in range(6))
        v = sum(w[m] * trajs[m][t][4] for m in range(6))
        r = sum(w[m] * trajs[m][t][5] for m in range(6))
        out.append([e, n, math.atan2(sp, cp), u, v, r])
    return out


def eq_rps_for_speed(vp: dict, spd: float) -> float:
    drag = vp["linear"][0][0] * spd + vp["quadratic"][0] * spd * spd
    denom = 2.0 * vp["rho"] * (vp["propeller_diameter"] ** 4) * vp["thrust_coefficient"]
    return math.sqrt(max(0.0, drag / denom))


def main() -> None:
    models_dir = ROOT / "models"
    fixtures_dir = ROOT / "tests" / "parity" / "fixtures"
    models_dir.mkdir(parents=True, exist_ok=True)
    fixtures_dir.mkdir(parents=True, exist_ok=True)

    tensors = build_nrtw_tensors()
    nrtw_path = models_dir / "nereus_open_baseline.nrtw"
    nrtw_sha = write_nrtw(nrtw_path, tensors)

    # Synthetic OOD reference bank spanning normal patrol speeds/turns [0..8 m/s, -0.04..0.04 rad/s]
    ref_bank = []
    for u_val in [1.5, 4.0, 6.0, 7.5]:
        for r_val in [-0.03, 0.0, 0.03]:
            for az_val in [-0.20, 0.0, 0.20]:
                rps = eq_rps_for_speed(OPEN_PATROL_VESSEL, u_val)
                feats = extract_ood_features(
                    [0.0, 0.0, 0.0, u_val, -0.15 * u_val * r_val, r_val],
                    [0.0, rps, az_val, az_val],
                    0.5,
                    abs(r_val),
                )
                ref_bank.append([round(x, 6) for x in feats])

    ood_cfg = {
        "k_nn": 5,
        "min_gate": 0.0,
        "d0": 5.0,
        "temp": 1.0,
        "abstain_d": 9.0,
        "mean": [4.5, 0.0, 0.0, 4.5, 0.0, 0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 4.5), 0.0, 1.0, 0.0, 0.02, 0.4],
        "std": [2.5, 0.8, 0.04, 2.5, 0.25, 0.25, 6.0, 0.35, 0.2, 0.1, 0.04, 0.8],
        "ref_bank": [[(row[c] - m) / s for c, (m, s) in enumerate(zip([4.5, 0.0, 0.0, 4.5, 0.0, 0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 4.5), 0.0, 1.0, 0.0, 0.02, 0.4], [2.5, 0.8, 0.04, 2.5, 0.25, 0.25, 6.0, 0.35, 0.2, 0.1, 0.04, 0.8]))] for row in ref_bank],
    }

    a5_open = {
        "hydro_theta_25": [0.0] * 25,
        "d0_gate_logits": [-0.5, -0.5, -1.8],
        "log_dtau_scale": [-0.2, -0.2, -0.7],
        "d_tau": [35.0, 35.0, 12.0],
        "d_max": [250000.0, 800000.0, 12000000.0],
        "alpha_0": 0.85,
        "tau_blend_s": 6.0,
        "conditional_alpha_0": 0.25,
        "conditional_tau_blend_s": 2.0,
        "short_step_s": 0.5,
        "long_step_s": 1.0,
        "short_cutoff_s": 60,
        "nu_kin_step_s": 0.2,
        "picard_iters": 1,
        "ood_gate": ood_cfg,
    }

    open_cfg = {
        "schema_version": 2,
        "provenance": "Open synthetic NEREUS RT configuration (first-principles 52m vessel; zero restricted weights)",
        "weights_file": "nereus_open_baseline.nrtw",
        "weights_sha256": nrtw_sha,
        "best_theta": [0.0] * 25,
        "dynamics_open": OPEN_PATROL_VESSEL,
        "a5_open": a5_open,
        "phase_g": {
            "cleaveland_w_h_120": [1.0 + 0.015 * i for i in range(120)],
            "p3_target90_robust": {
                "q_base": 1.15,
                "ood_slope": 0.45,
                "bt_slope": 0.45,
                "max_mult": 2.0,
                "ref_backtest_err": 2.0,
                "abstain_dk_ratio": 1.5,
            },
            "reachable_bounds": {
                "u_max": 12.0,
                "a_max": 0.25,
                "drift_max": 1.5,
                "init_margin": 4.0,
                "stern_slack": 2.0,
            },
        },
    }
    cfg_path = models_dir / "open_runtime_config.json"
    cfg_bytes = (json.dumps(open_cfg, indent=2) + "\n").encode("utf-8")
    cfg_path.write_bytes(cfg_bytes)
    cfg_sha = hashlib.sha256(cfg_bytes).hexdigest()

    manifest = {
        "bundle": "nereus_open_baseline.nrtw",
        "sha256": nrtw_sha,
        "tensor_count": len(tensors),
        "runtime_config": "open_runtime_config.json",
        "runtime_config_sha256": cfg_sha,
        "provenance": "Open passive baseline weights and synthetic first-principles vessel configuration (no restricted thesis weights)",
        "license": "Project open-source candidate",
    }
    (models_dir / "open_baseline_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    # Build 8 independent FP64 mathematical verification vectors
    s_turn = 25.0 + 115.0 * sigmoid(-0.3)
    tau_w = 8.0 + 22.0 * sigmoid(-1.0)
    b3_biases = [0.0, 0.5, 0.0, 2.0, 0.0, 0.0]
    het_knots_lin = [2.2, 7.5, 28.0, 95.0, 1.8, 5.5, 16.0, 48.0]
    knots = [[0.0, 0.0] for _ in range(5)]
    for k in range(4):
        knots[k + 1][0] = het_knots_lin[k]
        knots[k + 1][1] = het_knots_lin[4 + k]
    knots[0][0] = 0.15 * knots[1][0] + 0.35
    knots[0][1] = 0.15 * knots[1][1] + 0.35
    het_im = tensors["het.interp_mat"][1]

    cases = [
        ("straight_cruise_6ms", [0.0, 0.0, 0.0, 6.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 6.0), 0.0, 0.0], [0.0, 0.0], 1.0, 0.0, 0.0),
        ("starboard_turn_20deg", [120.0, 450.0, 0.4, 5.8, -0.1, 0.015], [500.0, -300.0, 4000.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 5.8), 0.18, 0.18], [4.0, -2.0], 1.0, 0.6, 0.015),
        ("port_turn_mirror", [-120.0, 450.0, -0.4, 5.8, 0.1, -0.015], [500.0, 300.0, -4000.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 5.8), -0.18, -0.18], [-4.0, -2.0], 1.0, 0.6, 0.015),
        ("wind_valid_zero_mask", [10.0, 20.0, 1.2, 5.2, 0.02, -0.005], [0.0, 0.0, 0.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 5.2), -0.05, -0.05], [14.0, -9.0], 0.0, 0.4, 0.005),
        ("slow_harbor_3ms", [-50.0, 80.0, -1.5, 3.0, 0.0, 0.004], [-200.0, 100.0, -1500.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 3.0), 0.05, 0.05], [1.5, 1.0], 1.0, 0.3, 0.004),
        ("high_speed_75ms", [0.0, 1000.0, 2.8, 7.5, -0.03, 0.008], [1200.0, 400.0, 2000.0], [0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 7.5), 0.08, 0.08], [-3.0, 5.0], 1.0, 0.7, 0.008),
    ]

    vectors = []
    for name, x0, d0, ctrl0, wind_en, wind_valid, bt_err, ar0 in cases:
        s0, c0 = math.sin(x0[2]), math.cos(x0[2])
        ve0_fd = x0[3] * s0 + x0[4] * c0
        vn0_fd = x0[3] * c0 - x0[4] * s0
        nu_kin = [[x0[3], x0[4], x0[5]] for _ in range(300)]
        op_fc = [[0.0, eq_rps_for_speed(OPEN_PATROL_VESSEL, 5.5), 0.12 if sec < 45 else -0.06, 0.12 if sec < 45 else -0.06] for sec in range(120)]
        ood_f = extract_ood_features(x0, ctrl0, bt_err, ar0)
        dk, gate = ood_eval(ood_f, ood_cfg)

        ctrv_t = ref_ctrv(x0)
        cv_t = [[x0[0] + ve0_fd * (s + 1), x0[1] + vn0_fd * (s + 1), x0[2], x0[3], x0[4], 0.0] for s in range(120)]
        cacc_t = [[x0[0], x0[1], x0[2] + x0[5] * (s + 1), 0.0, 0.0, x0[5]] for s in range(120)]
        phys_t = ref_physics(OPEN_PATROL_VESSEL, x0, d0, ctrl0, nu_kin, False, None, [0.5, 0.0, -0.7], [0.0, 0.0, -0.3], [40.0, 40.0, 12.0], [250000.0, 800000.0, 12000000.0], 0.85, 6.0, 0.5, s_turn, tau_w)
        a5_rel = ref_physics(OPEN_PATROL_VESSEL, x0, d0, ctrl0, nu_kin, False, None, a5_open["d0_gate_logits"], a5_open["log_dtau_scale"], a5_open["d_tau"], a5_open["d_max"], a5_open["alpha_0"], a5_open["tau_blend_s"], 0.5, s_turn, tau_w, -14.0, gate)
        a5_cnd = ref_physics(OPEN_PATROL_VESSEL, x0, d0, ctrl0, nu_kin, True, op_fc, a5_open["d0_gate_logits"], a5_open["log_dtau_scale"], a5_open["d_tau"], a5_open["d_max"], a5_open["conditional_alpha_0"], a5_open["conditional_tau_blend_s"], 0.5, s_turn, tau_w, -14.0, gate)
        b3_t = blend_b3([cv_t, ctrv_t, cacc_t, phys_t, a5_rel, a5_rel], b3_biases)

        het_cov = []
        for s in range(120):
            sp = sum(het_im[s * 5 + k] * knots[k][0] for k in range(5))
            sa = sum(het_im[s * 5 + k] * knots[k][1] for k in range(5))
            vp_v, va_v = sp * sp, sa * sa
            psi_s = b3_t[s][2]
            ss, cc = math.sin(psi_s), math.cos(psi_s)
            cxx = va_v * ss * ss + vp_v * cc * cc
            cxy = (va_v - vp_v) * ss * cc
            cyy = va_v * cc * cc + vp_v * ss * ss
            het_cov.append([cxx, cxy, cxy, cyy])

        hist_row = [x0[3] / 10.0, x0[4] / 2.0, x0[5] / 0.1, ctrl0[1] / 45.0, math.sin(ctrl0[2]), math.cos(ctrl0[2]), math.sin(ctrl0[3]), math.cos(ctrl0[3]), 0.0, 0.0, wind_en[0] / 15.0, wind_en[1] / 15.0, 1.0]
        hist_seq = [hist_row[:] for _ in range(120)]
        ms_zero = [[0.0] * 8 for _ in range(24)]

        vectors.append({
            "name": name,
            "inputs": {
                "x0": x0,
                "d0": d0,
                "ctrl0": ctrl0,
                "wind_en": wind_en,
                "wind_valid": wind_valid,
                "backtest_err": bt_err,
                "ar0_abs": ar0,
                "ood_feats": ood_f,
                "ms_avail": [1.0, 1.0, 1.0, 1.0],
                "nu_kin": nu_kin,
                "ms_fast": ms_zero,
                "ms_maneuver": ms_zero,
                "ms_momentum": ms_zero,
                "ms_persistent": ms_zero,
                "hist_seq": hist_seq,
                "future_controls": op_fc,
                "operational_controls": op_fc,
            },
            "pt_reference": {
                "ood_dk": dk,
                "ood_gate": gate,
                "const_vel": cv_t,
                "const_accel": cacc_t,
                "ctrv": ctrv_t,
                "pure_physics_causal": phys_t,
                "a5_open_relax": a5_rel,
                "a5_open_cond": a5_cnd,
                "b3_open_blend": b3_t,
                "het_cov_open": het_cov,
            },
        })

    vec_path = fixtures_dir / "open_baseline_vectors.json"
    vec_path.write_text(json.dumps({"format": "nereus_open_parity_v1", "vectors": vectors}) + "\n", encoding="utf-8")
    print(f"Generated NRTW ({nrtw_sha[:12]}), config ({cfg_sha[:12]}), and {len(vectors)} FP64 parity vectors.")


if __name__ == "__main__":
    main()
