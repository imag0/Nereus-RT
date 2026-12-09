"""
PyTorch NEREUS N3 Open model definitions, differentiable SE(2) IMEX physics,
and exact NRTW0001 binary exporter matching src/inference/ph_neural_engine.cpp
and src/prediction/trajectory_engine.cpp.

All network components use exclusively operators already implemented natively
in C++20 inside NEREUS_RT_PUBLIC (Conv1d, GRU, Linear, tanh, sigmoid,
softplus, softmax, dilated causal Conv1d, kNN Euclidean gate, quartic Bezier).
"""

from __future__ import annotations

import hashlib
import math
import pathlib
import struct
from typing import Dict, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F


DEFAULT_OPEN_VESSEL = {
    "lbp": 52.0,
    "beam": 8.8,
    "rho": 1025.0,
    "propeller_diameter": 0.75,
    "wake_fraction": 0.25,
    "propeller_separation": 8.0,
    "propeller_x": -25.0,
    "thrust_coefficient": 3.2,
    "reverse_thrust_coefficient": 1.6,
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
}


def wrap_pi_torch(x: torch.Tensor) -> torch.Tensor:
    return torch.remainder(x + math.pi, 2.0 * math.pi) - math.pi


def solve_3x3_batch(A: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    """
    Exact vectorized port of solve_spd_3x3 (equilibrated cofactor inverse) for
    batched A: [B, 3, 3] and b: [B, 3], avoiding small-matrix CUDA kernel overhead.
    """
    s0 = torch.rsqrt(torch.clamp(A[:, 0, 0].abs(), min=1e-12))
    s1 = torch.rsqrt(torch.clamp(A[:, 1, 1].abs(), min=1e-12))
    s2 = torch.rsqrt(torch.clamp(A[:, 2, 2].abs(), min=1e-12))

    a00 = s0 * A[:, 0, 0] * s0
    a01 = s0 * A[:, 0, 1] * s1
    a02 = s0 * A[:, 0, 2] * s2
    a10 = s1 * A[:, 1, 0] * s0
    a11 = s1 * A[:, 1, 1] * s1
    a12 = s1 * A[:, 1, 2] * s2
    a20 = s2 * A[:, 2, 0] * s0
    a21 = s2 * A[:, 2, 1] * s1
    a22 = s2 * A[:, 2, 2] * s2

    b0 = s0 * b[:, 0]
    b1 = s1 * b[:, 1]
    b2 = s2 * b[:, 2]

    adj00 = a11 * a22 - a12 * a21
    adj10 = -(a10 * a22 - a12 * a20)
    adj20 = a10 * a21 - a11 * a20
    det = a00 * adj00 + a01 * adj10 + a02 * adj20
    det_safe = torch.where(det >= 0.0, torch.clamp(det, min=1e-18), torch.clamp(det, max=-1e-18))
    inv_det = 1.0 / det_safe

    adj01 = -(a01 * a22 - a02 * a21)
    adj02 = a01 * a12 - a02 * a11
    adj11 = a00 * a22 - a02 * a20
    adj12 = -(a00 * a12 - a02 * a10)
    adj21 = -(a00 * a21 - a01 * a20)
    adj22 = a00 * a11 - a01 * a10

    y0 = (adj00 * b0 + adj01 * b1 + adj02 * b2) * inv_det
    y1 = (adj10 * b0 + adj11 * b1 + adj12 * b2) * inv_det
    y2 = (adj20 * b0 + adj21 * b1 + adj22 * b2) * inv_det
    return torch.stack([y0 * s0, y1 * s1, y2 * s2], dim=-1)


def se2_pose_step_batch(
    pos_e: torch.Tensor,
    pos_n: torch.Tensor,
    psi: torch.Tensor,
    nu_prev: torch.Tensor,
    nu_next: torch.Tensor,
    dt: float,
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    uvr_b = 0.5 * (nu_prev + nu_next)
    u_b, v_b, r_b = uvr_b[:, 0], uvr_b[:, 1], uvr_b[:, 2]
    theta = r_b * dt
    small = theta.abs() < 1e-4
    t_safe = torch.where(small, torch.ones_like(theta), theta)
    t2 = theta * theta
    t4 = t2 * t2
    sinc = torch.where(small, 1.0 - t2 / 6.0 + t4 / 120.0, torch.sin(t_safe) / t_safe)
    cosc = torch.where(small, 0.5 * theta - (theta * t2) / 24.0 + (theta * t4) / 720.0, (1.0 - torch.cos(t_safe)) / t_safe)
    du_b = dt * (sinc * u_b - cosc * v_b)
    dv_b = dt * (cosc * u_b + sinc * v_b)
    s0 = torch.sin(psi)
    c0 = torch.cos(psi)
    return pos_e + du_b * s0 + dv_b * c0, pos_n + du_b * c0 - dv_b * s0, psi + theta


def compute_open_D_M_tau_batch(
    nu: torch.Tensor,      # [B, 3]
    ctrl: torch.Tensor,    # [B, 4]
    M_mat: torch.Tensor,   # [3, 3]
    L_mat: torch.Tensor,   # [3, 3]
    quad: torch.Tensor,    # [3]
    strip_x: torch.Tensor, # [8]
    strip_w: torch.Tensor, # [8]
    thrust_k: float,
    rev_k: float,
) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """
    Exact PyTorch equivalent of compute_baseline_D_M_tau for default_open_patrol()
    with zero best_theta (no ahead_thrust_polynomial). Returns D: [B,3,3], mom: [B,3], tau: [B,3].
    """
    B = nu.shape[0]
    u, v, r = nu[:, 0], nu[:, 1], nu[:, 2]
    n_rps, az_l, az_r = ctrl[:, 1], ctrl[:, 2], ctrl[:, 3]

    # Hull linear + quadratic + 8-strip cross-flow damping
    q_diag = quad.unsqueeze(0) * torch.sqrt(nu * nu + 1e-10)
    loc = v.unsqueeze(1) + r.unsqueeze(1) * strip_x.unsqueeze(0)  # [B, 8]
    alpha = strip_w.unsqueeze(0) * torch.sqrt(loc * loc + 1e-10)
    s0 = alpha.sum(dim=1)
    s1 = (alpha * strip_x.unsqueeze(0)).sum(dim=1)
    s2 = (alpha * (strip_x * strip_x).unsqueeze(0)).sum(dim=1)

    D = L_mat.unsqueeze(0).expand(B, 3, 3).clone()
    D[:, 0, 0] = D[:, 0, 0] + q_diag[:, 0]
    D[:, 1, 1] = D[:, 1, 1] + q_diag[:, 1] + s0
    D[:, 2, 2] = D[:, 2, 2] + q_diag[:, 2] + s2
    D[:, 1, 2] = D[:, 1, 2] + s1
    D[:, 2, 1] = D[:, 2, 1] + s1

    # Twin-azimuth pod thrust
    kt = torch.where(n_rps >= 0.0, thrust_k, rev_k)
    thrust = 1025.0 * (0.75 ** 4) * kt * n_rps * n_rps.abs()
    tx_l = thrust * torch.cos(az_l)
    ty_l = thrust * torch.sin(az_l)
    tx_r = thrust * torch.cos(az_r)
    ty_r = thrust * torch.sin(az_r)
    fx = tx_l + tx_r
    fy = ty_l + ty_r
    # propeller_x = -25.0, ys = [-4.0, +4.0]
    fn = -25.0 * (ty_l + ty_r) - (-4.0 * tx_l + 4.0 * tx_r)

    mom = torch.matmul(nu, M_mat.t())
    cor0 = -mom[:, 1] * r
    cor1 = mom[:, 0] * r
    cor2 = mom[:, 1] * u - mom[:, 0] * v
    tau = torch.stack([fx - cor0, fy - cor1, fn - cor2], dim=-1)
    return D, mom, tau


class MultiResBranch(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.conv = nn.Conv1d(8, 12, kernel_size=3, padding=1)
        self.gru = nn.GRU(12, 12, batch_first=True)
        self.proj = nn.Linear(24, 12)

    def forward(self, x_btc: torch.Tensor) -> torch.Tensor:
        # x_btc: [B, T, 8]
        h = torch.tanh(self.conv(x_btc.transpose(1, 2))).transpose(1, 2)  # [B, T, 12]
        out, _ = self.gru(h)
        h_last = out[:, -1, :]
        h_mean = out.mean(dim=1)
        pooled = torch.cat([h_last, h_mean], dim=-1)
        return torch.tanh(self.proj(pooled))


class A5Encoder(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.fast = MultiResBranch()
        self.maneuver = MultiResBranch()
        self.momentum = MultiResBranch()
        self.persistent = MultiResBranch()
        self.branch_gates = nn.Linear(52, 4)
        self.radar_proj = nn.Linear(6, 8)
        self.fusion = nn.Linear(56, 16)
        self.ctrl_relax = nn.Linear(20, 2)
        nn.init.zeros_(self.ctrl_relax.weight)
        with torch.no_grad():
            self.ctrl_relax.bias.copy_(torch.tensor([-0.3, -1.0]))

    def forward(
        self,
        ms_fast: torch.Tensor,
        ms_maneuver: torch.Tensor,
        ms_momentum: torch.Tensor,
        ms_persistent: torch.Tensor,
        ms_avail: torch.Tensor,
        ctrl0: torch.Tensor,
        r0: torch.Tensor,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        b0 = self.fast(ms_fast)
        b1 = self.maneuver(ms_maneuver)
        b2 = self.momentum(ms_momentum)
        b3 = self.persistent(ms_persistent)
        av = torch.clamp(ms_avail, 0.0, 1.0)
        b0 = b0 * av[:, 0:1]
        b1 = b1 * av[:, 1:2]
        b2 = b2 * av[:, 2:3]
        b3 = b3 * av[:, 3:4]

        gate_in = torch.cat([b0, b1, b2, b3, ms_avail], dim=-1)
        attn = F.softmax(self.branch_gates(gate_in), dim=-1)  # [B, 4]

        rad_zero = torch.zeros((ms_fast.shape[0], 6), device=ms_fast.device, dtype=ms_fast.dtype)
        rad_h = torch.tanh(self.radar_proj(rad_zero))
        fusion_in = torch.cat([
            b0 * (attn[:, 0:1] * 4.0),
            b1 * (attn[:, 1:2] * 4.0),
            b2 * (attn[:, 2:3] * 4.0),
            b3 * (attn[:, 3:4] * 4.0),
            rad_h,
        ], dim=-1)
        latent = torch.tanh(self.fusion(fusion_in))

        relax_in = torch.cat([
            latent,
            torch.sin(ctrl0[:, 2:3]),
            torch.sin(ctrl0[:, 3:4]),
            ctrl0[:, 0:1] / 0.6,
            r0.unsqueeze(-1) / 0.1,
        ], dim=-1)
        raw_rel = self.ctrl_relax(relax_in)
        s_turn = 25.0 + 115.0 * torch.sigmoid(raw_rel[:, 0])
        tau_w = 8.0 + 22.0 * torch.sigmoid(raw_rel[:, 1])
        return latent, s_turn, tau_w


class A5PHResidual(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.trunk = nn.Sequential(
            nn.Linear(41, 56),
            nn.Tanh(),
            nn.Linear(56, 56),
            nn.Tanh(),
        )
        self.j_head = nn.Linear(56, 3)
        self.l_head = nn.Linear(56, 6)
        self.g_act_head = nn.Linear(56, 12)
        self.env_head = nn.Linear(23, 3)

        # Conservative small-residual initialization around nominal IMEX physics
        for head in (self.j_head, self.g_act_head, self.env_head):
            nn.init.normal_(head.weight, mean=0.0, std=1e-3)
            nn.init.zeros_(head.bias)
        nn.init.normal_(self.l_head.weight, mean=0.0, std=1e-3)
        with torch.no_grad():
            self.l_head.bias.copy_(torch.tensor([-3.5, -3.5, -3.5, 0.0, 0.0, 0.0]))

    def forward(
        self,
        nu: torch.Tensor,         # [B, 3]
        psi: torch.Tensor,        # [B]
        ctrl_eff: torch.Tensor,   # [B, 4]
        d_s: torch.Tensor,        # [B, 3]
        wind_en: torch.Tensor,    # [B, 2]
        wind_valid: torch.Tensor, # [B]
        t_frac: float,
        latent: torch.Tensor,     # [B, 16]
        ood_gate: torch.Tensor | float = 1.0,
    ) -> torch.Tensor:
        u, v, r = nu[:, 0], nu[:, 1], nu[:, 2]
        delta, rps, az_l, az_r = ctrl_eff[:, 0], ctrl_eff[:, 1], ctrl_eff[:, 2], ctrl_eff[:, 3]
        az_m = 0.5 * (az_l + az_r)

        s_psi = torch.sin(psi)
        c_psi = torch.cos(psi)
        wb_u = (wind_en[:, 0] * s_psi + wind_en[:, 1] * c_psi) * (wind_valid / 15.0)
        wb_v = (wind_en[:, 0] * c_psi - wind_en[:, 1] * s_psi) * (wind_valid / 15.0)

        u_n = u / 8.0
        v_n = v / 2.0
        r_n = r / 0.22
        rps_n = rps / 45.0
        speed_n = torch.sqrt(u * u + v * v + 1e-8) / 10.0
        zeros = torch.zeros_like(u_n)
        t_vec = torch.full_like(u_n, float(t_frac))

        z = torch.cat([
            torch.stack([
                u_n, v_n, r_n,
                u_n * u_n.abs(), v_n * v_n.abs(), r_n * r_n.abs(),
                u_n * v_n, u_n * r_n, v_n * r_n,
                rps_n, torch.sin(az_l), torch.cos(az_l), torch.sin(az_r), torch.cos(az_r), delta / 0.6,
                wb_u, wb_v, wind_valid, t_vec, speed_n, zeros, zeros,
                d_s[:, 0] / 250000.0, d_s[:, 1] / 800000.0, d_s[:, 2] / 12000000.0,
            ], dim=-1),
            latent,
        ], dim=-1)

        act_basis = torch.stack([
            rps_n * rps_n.abs() * torch.cos(az_m),
            rps_n * rps_n.abs() * torch.sin(az_m),
            rps_n * torch.sin(az_l - az_r),
            speed_n * delta / 0.6,
        ], dim=-1)

        env_in = torch.cat([
            torch.stack([
                wb_u, wb_v, wind_valid,
                d_s[:, 0] / 250000.0, d_s[:, 1] / 800000.0, d_s[:, 2] / 12000000.0,
            ], dim=-1),
            latent,
            zeros.unsqueeze(-1),
        ], dim=-1)

        h1 = self.trunk(z)
        q0, q1, q2 = u_n, v_n, r_n
        if isinstance(ood_gate, torch.Tensor):
            gate_t = ood_gate.view(-1, 1)
            sqrt_gate_v = torch.sqrt(torch.clamp(ood_gate, min=0.0))
            gate_scalar = gate_t
            gate_1d = ood_gate
        else:
            gate_scalar = float(ood_gate)
            gate_1d = float(ood_gate)
            sqrt_gate_v = math.sqrt(max(0.0, float(ood_gate)))

        g_act_raw = torch.tanh(self.g_act_head(h1)).view(-1, 3, 4)
        act_scale = torch.tensor([35000.0, 150000.0, 2200000.0], device=z.device, dtype=z.dtype)
        tau_act = torch.bmm(g_act_raw, act_basis.unsqueeze(-1)).squeeze(-1) * act_scale.unsqueeze(0) * gate_scalar

        env_raw = torch.tanh(self.env_head(env_in))
        env_scale = torch.tensor([40000.0, 120000.0, 1800000.0], device=z.device, dtype=z.dtype)
        tau_env = env_raw * env_scale.unsqueeze(0) * (gate_scalar * wind_valid.unsqueeze(-1))

        j_raw = torch.tanh(self.j_head(h1)) * 1.5
        if isinstance(ood_gate, torch.Tensor):
            j_raw = j_raw * gate_scalar
        else:
            j_raw = j_raw * gate_1d
        ja, jb, jc = j_raw[:, 0], j_raw[:, 1], j_raw[:, 2]
        jq = torch.stack([
            ja * q1 + jb * q2,
            -ja * q0 + jc * q2,
            -jb * q0 - jc * q1,
        ], dim=-1)

        l_raw = self.l_head(h1)
        d0 = 2.0 * F.softplus(l_raw[:, 0] - 2.0) * sqrt_gate_v
        d1 = 2.0 * F.softplus(l_raw[:, 1] - 2.0) * sqrt_gate_v
        d2 = 2.0 * F.softplus(l_raw[:, 2] - 2.0) * sqrt_gate_v
        l10 = 2.0 * torch.tanh(l_raw[:, 3]) * sqrt_gate_v
        l20 = 2.0 * torch.tanh(l_raw[:, 4]) * sqrt_gate_v
        l21 = 2.0 * torch.tanh(l_raw[:, 5]) * sqrt_gate_v

        ltq0 = d0 * q0 + l10 * q1 + l20 * q2
        ltq1 = d1 * q1 + l21 * q2
        ltq2 = d2 * q2
        rq = torch.stack([
            d0 * ltq0,
            l10 * ltq0 + d1 * ltq1,
            l20 * ltq0 + l21 * ltq1 + d2 * ltq2,
        ], dim=-1)

        inv_s_nu = torch.tensor([1.0 / 8.0, 1.0 / 2.0, 1.0 / 0.22], device=z.device, dtype=z.dtype)
        tau_pass = 240000.0 * (jq - rq) * inv_s_nu.unsqueeze(0)
        return tau_pass + tau_act + tau_env


class C4TcnBlock(nn.Module):
    def __init__(self, dilation: int) -> None:
        super().__init__()
        self.dilation = dilation
        self.c1 = nn.Conv1d(48, 48, kernel_size=3, dilation=dilation)
        self.c2 = nn.Conv1d(48, 48, kernel_size=3, dilation=dilation)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        pad = 2 * self.dilation
        y = torch.tanh(self.c1(F.pad(x, (pad, 0))))
        z = torch.tanh(self.c2(F.pad(y, (pad, 0))))
        return x + 0.5 * z


class C4EventTcn(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.in_proj = nn.Linear(13, 48)
        self.blocks = nn.ModuleList([C4TcnBlock(d) for d in (1, 2, 4, 8, 16, 32)])
        self.prop = nn.Sequential(nn.Linear(149, 48), nn.Tanh(), nn.Linear(48, 120))
        self.az = nn.Sequential(nn.Linear(149, 96), nn.Tanh(), nn.Linear(96, 240))
        self.ev_trunk = nn.Linear(149, 48)
        self.ev_out = nn.Linear(48, 7)

        # Zero-init output heads so initial forecast matches ctrl0 smoothly
        nn.init.zeros_(self.prop[2].weight)
        nn.init.zeros_(self.prop[2].bias)
        nn.init.zeros_(self.az[2].weight)
        nn.init.zeros_(self.az[2].bias)

    def forward(
        self,
        hist_seq: torch.Tensor,  # [B, 120, 13]
        ctrl0: torch.Tensor,     # [B, 4]
    ) -> Tuple[torch.Tensor, torch.Tensor]:
        x = torch.tanh(self.in_proj(hist_seq)).transpose(1, 2)  # [B, 48, 120]
        for blk in self.blocks:
            x = blk(x)
        x_tc = x.transpose(1, 2)  # [B, 120, 48]

        masks = torch.clamp(hist_seq[:, :, 12], min=0.0).unsqueeze(-1)  # [B, 120, 1]
        h_last = x_tc[:, -1, :]
        mean_full = (x_tc * masks).sum(dim=1) / torch.clamp(masks.sum(dim=1), min=1.0)
        m_rec = masks[:, -45:, :]
        mean_rec = (x_tc[:, -45:, :] * m_rec).sum(dim=1) / torch.clamp(m_rec.sum(dim=1), min=1.0)

        c0_feat = torch.stack([
            ctrl0[:, 1] / 45.0,
            torch.sin(ctrl0[:, 2]),
            torch.cos(ctrl0[:, 2]),
            torch.sin(ctrl0[:, 3]),
            torch.cos(ctrl0[:, 3]),
        ], dim=-1)
        ctx = torch.cat([h_last, mean_rec, mean_full, c0_feat], dim=-1)  # [B, 149]

        prop_raw = torch.tanh(self.prop(ctx))            # [B, 120]
        az_raw = torch.tanh(self.az(ctx)).view(-1, 120, 2)  # [B, 120, 2]
        raw = torch.stack([
            22.0 * prop_raw,
            0.85 * az_raw[:, :, 0],
            0.85 * az_raw[:, :, 1],
        ], dim=-1)  # [B, 120, 3]

        max_step = torch.tensor([1.5, 0.14, 0.14], device=hist_seq.device, dtype=hist_seq.dtype)
        # Differentiable soft slew-limited cumulative integration matching C++ loop
        d0 = raw[:, 0, :]
        diffs = raw[:, 1:, :] - raw[:, :-1, :]
        inc = max_step.view(1, 1, 3) * torch.tanh(diffs / max_step.view(1, 1, 3))
        d_seq = torch.cat([d0.unsqueeze(1), d0.unsqueeze(1) + torch.cumsum(inc, dim=1)], dim=1)

        zero_rud = torch.zeros((hist_seq.shape[0], 120), device=hist_seq.device, dtype=hist_seq.dtype)
        fc_rps = torch.clamp(ctrl0[:, 1:2] + d_seq[:, :, 0], 0.0, 50.0)
        fc_azl = wrap_pi_torch(ctrl0[:, 2:3] + d_seq[:, :, 1])
        fc_azr = wrap_pi_torch(ctrl0[:, 3:4] + d_seq[:, :, 2])
        fc4 = torch.stack([zero_rud, fc_rps, fc_azl, fc_azr], dim=-1)

        eh = torch.tanh(self.ev_trunk(ctx))
        ev_raw = self.ev_out(eh)
        return fc4, ev_raw


class B3GatingNet(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(12, 32), nn.Tanh(),
            nn.Linear(32, 32), nn.Tanh(),
            nn.Linear(32, 24),
        )
        nn.init.normal_(self.net[4].weight, mean=0.0, std=1e-3)
        with torch.no_grad():
            b = torch.zeros(24)
            for h in range(4):
                b[h * 6 + 3] = 0.8   # PurePhysics T3 prior
                b[h * 6 + 4] = 0.6   # a5_relax
                b[h * 6 + 5] = 1.2   # a5_primary
            self.net[4].bias.copy_(b)

    def forward(self, g_feats: torch.Tensor) -> torch.Tensor:
        logits = self.net(g_feats).view(-1, 4, 6)
        return F.softmax(logits, dim=-1)


class HetCovNet(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(37, 40), nn.Tanh(),
            nn.Linear(40, 20), nn.Tanh(),
            nn.Linear(20, 8),
        )
        interp = torch.zeros(120, 5, dtype=torch.float32)
        ks = [1.0, 15.0, 30.0, 60.0, 120.0]
        for s in range(120):
            t = float(s + 1)
            for i in range(4):
                upper = (t <= ks[i + 1]) if i == 3 else (t < ks[i + 1])
                if t >= ks[i] and upper:
                    w = (t - ks[i]) / max(1e-6, ks[i + 1] - ks[i])
                    interp[s, i] = 1.0 - w
                    interp[s, i + 1] = w
                    break
        self.register_buffer("interp_mat", interp)
        nn.init.normal_(self.net[4].weight, mean=0.0, std=1e-3)
        with torch.no_grad():
            self.net[4].bias.copy_(torch.log(torch.tensor([3.0, 9.0, 25.0, 75.0, 2.5, 7.0, 18.0, 52.0])))

    def forward(
        self,
        het_feats: torch.Tensor,  # [B, 37]
        psi_hat: torch.Tensor,    # [B, 120]
    ) -> torch.Tensor:
        raw8 = torch.clamp(self.net(het_feats), -1.0, 6.4).view(-1, 2, 4)
        knots14 = torch.exp(raw8.transpose(1, 2))  # [B, 4, 2] -> (perp, along)
        knot0 = 0.15 * knots14[:, 0:1, :] + 0.35
        knots = torch.cat([knot0, knots14], dim=1)  # [B, 5, 2]
        sigs = torch.matmul(self.interp_mat.unsqueeze(0), knots)  # [B, 120, 2]
        vp = sigs[:, :, 0] ** 2
        va = sigs[:, :, 1] ** 2
        sp = torch.sin(psi_hat)
        cp = torch.cos(psi_hat)
        cee = va * sp * sp + vp * cp * cp
        cen = (va - vp) * sp * cp
        cnn = va * cp * cp + vp * sp * sp
        return torch.stack([cee, cen, cen, cnn], dim=-1)  # [B, 120, 4]


class N3SystemModel(nn.Module):
    """Differentiable N3 causal + A5 rollout wrapper matching C++ TrajectoryPredictor."""

    def __init__(self, a5_cfg: Dict[str, object] | None = None) -> None:
        super().__init__()
        self.enc = A5Encoder()
        self.res = A5PHResidual()
        self.c4 = C4EventTcn()
        self.b3 = B3GatingNet()
        self.het = HetCovNet()

        # Learnable physical dynamics scalars matching RuntimeModelConfig::a5_open
        cfg = a5_cfg or {}
        dg = cfg.get("d0_gate_logits", [-0.5, -0.5, -1.8])
        ld = cfg.get("log_dtau_scale", [-0.2, -0.2, -0.7])
        dtau = cfg.get("d_tau", [35.0, 35.0, 12.0])
        self.d0_gate_logits = nn.Parameter(torch.tensor(dg, dtype=torch.float32))
        self.log_dtau_scale = nn.Parameter(torch.tensor(ld, dtype=torch.float32))
        self.register_buffer("d_tau", torch.tensor(dtau, dtype=torch.float32))
        self.register_buffer("d_max", torch.tensor([250000.0, 800000.0, 12000000.0], dtype=torch.float32))

        self.register_buffer("M_mat", torch.tensor(DEFAULT_OPEN_VESSEL["mass"], dtype=torch.float32))
        self.register_buffer("L_mat", torch.tensor(DEFAULT_OPEN_VESSEL["linear"], dtype=torch.float32))
        self.register_buffer("quad", torch.tensor(DEFAULT_OPEN_VESSEL["quadratic"], dtype=torch.float32))
        self.register_buffer("strip_x", torch.tensor(DEFAULT_OPEN_VESSEL["strip_x"], dtype=torch.float32))
        self.register_buffer("strip_w", torch.tensor(DEFAULT_OPEN_VESSEL["strip_weight"], dtype=torch.float32))

    def rollout_a5(
        self,
        batch: Dict[str, torch.Tensor],
        future_ctrl: torch.Tensor | None = None,
        cond_mode: bool = False,
        horizon_s: int = 120,
        enc_out: Tuple[torch.Tensor, torch.Tensor, torch.Tensor] | None = None,
        alpha_0_causal: float = 0.85,
        tau_blend_causal: float = 6.0,
        alpha_0_cond: float = 0.25,
        tau_blend_cond: float = 2.0,
        ood_gate: torch.Tensor | float = 1.0,
    ) -> torch.Tensor:
        """
        Differentiable SE(2) IMEX rollout in relative (E - E0, N - N0, psi, u, v, r) coordinates.
        Matches TrajectoryPredictor::run_a5_hybrid_seed bit-for-bit up to float32 precision.
        """
        x0 = batch["x0"]
        d0 = batch["d0"]
        ctrl0 = batch["ctrl0"]
        wind_en = batch["wind_en"]
        wind_valid = batch["wind_valid"]
        nu_kin = batch["nu_kin"]  # [B, 300, 3]

        if enc_out is None:
            latent, s_turn, tau_w = self.enc(
                batch["ms_fast"], batch["ms_maneuver"], batch["ms_momentum"], batch["ms_persistent"],
                batch["ms_avail"], ctrl0, x0[:, 5]
            )
        else:
            latent, s_turn, tau_w = enc_out

        sig_0 = torch.sigmoid(s_turn / tau_w)
        dc = torch.clamp(d0, -self.d_max, self.d_max)
        d_eff = dc * torch.sigmoid(self.d0_gate_logits).unsqueeze(0)
        tau_eff = self.d_tau.unsqueeze(0) * torch.exp(torch.clamp(self.log_dtau_scale, -1.8, 0.8)).unsqueeze(0)

        blend_a0 = alpha_0_cond if cond_mode else alpha_0_causal
        blend_tau = tau_blend_cond if cond_mode else tau_blend_causal

        B = x0.shape[0]
        pos_e = torch.zeros(B, device=x0.device, dtype=x0.dtype)
        pos_n = torch.zeros(B, device=x0.device, dtype=x0.dtype)
        psi_pose = x0[:, 2]
        nu_prev = x0[:, 3:6]
        states = []

        for sec in range(horizon_s):
            n_sub = 2 if sec < 60 else 1
            dt = 1.0 / float(n_sub)
            for sub in range(n_sub):
                t_mid = float(sec) + (sub + 0.5) * dt
                if cond_mode and future_ctrl is not None:
                    ctrl_eff = future_ctrl[:, sec, :]
                else:
                    gc = (torch.sigmoid((s_turn - t_mid) / tau_w) / sig_0).unsqueeze(-1)
                    ctrl_eff = torch.cat([
                        ctrl0[:, 0:1] * gc,
                        ctrl0[:, 1:2],
                        ctrl0[:, 2:3] * gc,
                        ctrl0[:, 3:4] * gc,
                    ], dim=-1)

                d_s = d_eff * torch.exp(-t_mid / tau_eff)
                t_frac = min(1.0, t_mid / 120.0)
                D_phys, mom0, tau_base = compute_open_D_M_tau_batch(
                    nu_prev, ctrl_eff, self.M_mat, self.L_mat, self.quad,
                    self.strip_x, self.strip_w,
                    DEFAULT_OPEN_VESSEL["thrust_coefficient"],
                    DEFAULT_OPEN_VESSEL["reverse_thrust_coefficient"],
                )
                tau_res = self.res(
                    nu_prev, psi_pose, ctrl_eff, d_s, wind_en, wind_valid, t_frac, latent, ood_gate
                )
                lhs = self.M_mat.unsqueeze(0) + dt * D_phys
                rhs = mom0 + dt * (tau_base + d_s + tau_res)
                nu_next = solve_3x3_batch(lhs, rhs)
                if t_mid <= 60.0 and blend_a0 > 0.0:
                    k_idx = max(0, min(299, int(round(t_mid / 0.2 - 0.5))))
                    alpha = blend_a0 * math.exp(-((t_mid / blend_tau) ** 2))
                    nu_hat = alpha * nu_kin[:, k_idx, :] + (1.0 - alpha) * nu_next
                else:
                    nu_hat = nu_next
                pos_e, pos_n, psi_pose = se2_pose_step_batch(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt)
                nu_prev = nu_hat
            states.append(torch.stack([pos_e, pos_n, psi_pose, nu_prev[:, 0], nu_prev[:, 1], nu_prev[:, 2]], dim=-1))
        return torch.stack(states, dim=1)  # [B, H, 6]

    def rollout_a5_stacked(
        self,
        b_rep: Dict[str, torch.Tensor],
        future_ctrl: torch.Tensor,     # [K*B, H, 4]
        cond_mask: torch.Tensor,       # [K*B, 1] bool or 0/1
        blend_a0: torch.Tensor,        # [K*B]
        blend_tau: torch.Tensor,       # [K*B]
        horizon_s: int,
        enc_out: Tuple[torch.Tensor, torch.Tensor, torch.Tensor],
        ood_gate: float = 1.0,
    ) -> torch.Tensor:
        """Vectorized K-rollout fusion (e.g. cond + c4 + relax in 1 loop) eliminating Python dispatch overhead."""
        x0 = b_rep["x0"]
        d0 = b_rep["d0"]
        ctrl0 = b_rep["ctrl0"]
        wind_en = b_rep["wind_en"]
        wind_valid = b_rep["wind_valid"]
        nu_kin = b_rep["nu_kin"]
        latent, s_turn, tau_w = enc_out

        sig_0 = torch.sigmoid(s_turn / tau_w)
        dc = torch.clamp(d0, -self.d_max, self.d_max)
        d_eff = dc * torch.sigmoid(self.d0_gate_logits).unsqueeze(0)
        tau_eff = self.d_tau.unsqueeze(0) * torch.exp(torch.clamp(self.log_dtau_scale, -1.8, 0.8)).unsqueeze(0)

        B_tot = x0.shape[0]
        pos_e = torch.zeros(B_tot, device=x0.device, dtype=x0.dtype)
        pos_n = torch.zeros(B_tot, device=x0.device, dtype=x0.dtype)
        psi_pose = x0[:, 2]
        nu_prev = x0[:, 3:6]
        inv_tau2 = 1.0 / (blend_tau * blend_tau)
        cond_m = cond_mask.view(B_tot, 1) > 0.5
        states = []

        for sec in range(horizon_s):
            n_sub = 2 if sec < 60 else 1
            dt = 1.0 / float(n_sub)
            f_c_sec = future_ctrl[:, sec, :]
            for sub in range(n_sub):
                t_mid = float(sec) + (sub + 0.5) * dt
                gc = (torch.sigmoid((s_turn - t_mid) / tau_w) / sig_0).unsqueeze(-1)
                ctrl_rel = torch.cat([
                    ctrl0[:, 0:1] * gc,
                    ctrl0[:, 1:2],
                    ctrl0[:, 2:3] * gc,
                    ctrl0[:, 3:4] * gc,
                ], dim=-1)
                ctrl_eff = torch.where(cond_m, f_c_sec, ctrl_rel)

                d_s = d_eff * torch.exp(-t_mid / tau_eff)
                t_frac = min(1.0, t_mid / 120.0)
                D_phys, mom0, tau_base = compute_open_D_M_tau_batch(
                    nu_prev, ctrl_eff, self.M_mat, self.L_mat, self.quad,
                    self.strip_x, self.strip_w,
                    DEFAULT_OPEN_VESSEL["thrust_coefficient"],
                    DEFAULT_OPEN_VESSEL["reverse_thrust_coefficient"],
                )
                tau_res = self.res(
                    nu_prev, psi_pose, ctrl_eff, d_s, wind_en, wind_valid, t_frac, latent, ood_gate
                )
                lhs = self.M_mat.unsqueeze(0) + dt * D_phys
                rhs = mom0 + dt * (tau_base + d_s + tau_res)
                nu_next = solve_3x3_batch(lhs, rhs)
                if t_mid <= 60.0:
                    k_idx = max(0, min(299, int(round(t_mid / 0.2 - 0.5))))
                    alpha = (blend_a0 * torch.exp(-((t_mid * t_mid) * inv_tau2))).unsqueeze(-1)
                    nu_hat = alpha * nu_kin[:, k_idx, :] + (1.0 - alpha) * nu_next
                else:
                    nu_hat = nu_next
                pos_e, pos_n, psi_pose = se2_pose_step_batch(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt)
                nu_prev = nu_hat
            states.append(torch.stack([pos_e, pos_n, psi_pose, nu_prev[:, 0], nu_prev[:, 1], nu_prev[:, 2]], dim=-1))
        return torch.stack(states, dim=1)


def blend_b3_batch(stack_6: Tuple[torch.Tensor, ...], b3_weights: torch.Tensor) -> torch.Tensor:
    """
    Exact PyTorch equivalent of blend_b3 in src/prediction/trajectory_engine.cpp.
    stack_6: tuple of 6 tensors [B, 120, 6]; b3_weights: [B, 4, 6].
    """
    S = torch.stack(stack_6, dim=2)  # [B, 120, 6_models, 6_dims]
    # Build horizon interpolation weights across t = 1..120
    knots = [15.0, 30.0, 60.0, 120.0]
    w_t = torch.empty((b3_weights.shape[0], 120, 6), device=b3_weights.device, dtype=b3_weights.dtype)
    for t_idx in range(120):
        ts = float(t_idx + 1)
        if ts <= knots[0]:
            wt = b3_weights[:, 0, :]
        elif ts >= knots[3]:
            wt = b3_weights[:, 3, :]
        else:
            seg = 2 if ts > knots[2] else (1 if ts > knots[1] else 0)
            a = (ts - knots[seg]) / (knots[seg + 1] - knots[seg])
            wt = (1.0 - a) * b3_weights[:, seg, :] + a * b3_weights[:, seg + 1, :]
        w_t[:, t_idx, :] = wt
    w_norm = w_t / torch.clamp(w_t.sum(dim=-1, keepdim=True), min=1e-12)
    w_exp = w_norm.unsqueeze(-1)
    e = (w_exp[:, :, :, 0] * S[:, :, :, 0]).sum(dim=2)
    n = (w_exp[:, :, :, 0] * S[:, :, :, 1]).sum(dim=2)
    u = (w_exp[:, :, :, 0] * S[:, :, :, 3]).sum(dim=2)
    v = (w_exp[:, :, :, 0] * S[:, :, :, 4]).sum(dim=2)
    r = (w_exp[:, :, :, 0] * S[:, :, :, 5]).sum(dim=2)
    sp = (w_exp[:, :, :, 0] * torch.sin(S[:, :, :, 2])).sum(dim=2)
    cp = (w_exp[:, :, :, 0] * torch.cos(S[:, :, :, 2])).sum(dim=2)
    psi = torch.atan2(sp, cp)
    return torch.stack([e, n, psi, u, v, r], dim=-1)


def permute_pytorch_gru_to_onnx_order(t_3h: torch.Tensor, H: int = 12) -> np.ndarray:
    """Convert PyTorch nn.GRU gate order [r, z, n] -> C++ NRTW/ONNX gate order [z, r, n]."""
    arr = t_3h.detach().cpu().numpy().astype(np.float32)
    r = arr[0:H]
    z = arr[H:2 * H]
    n = arr[2 * H:3 * H]
    return np.concatenate([z, r, n], axis=0)


def extract_tensors_for_nrtw(model: N3SystemModel, include_c4: bool = True, include_zero_e4: bool = True) -> Dict[str, np.ndarray]:
    t: Dict[str, np.ndarray] = {}

    def put(name: str, tensor: torch.Tensor) -> None:
        t[name] = tensor.detach().cpu().numpy().astype(np.float32).copy()

    for br_name in ("fast", "maneuver", "momentum", "persistent"):
        br: MultiResBranch = getattr(model.enc, br_name)
        put(f"enc.{br_name}.conv.weight", br.conv.weight)
        put(f"enc.{br_name}.conv.bias", br.conv.bias)
        t[f"enc.{br_name}.gru.W"] = permute_pytorch_gru_to_onnx_order(br.gru.weight_ih_l0, 12)
        t[f"enc.{br_name}.gru.R"] = permute_pytorch_gru_to_onnx_order(br.gru.weight_hh_l0, 12)
        b_ih = permute_pytorch_gru_to_onnx_order(br.gru.bias_ih_l0, 12)
        b_hh = permute_pytorch_gru_to_onnx_order(br.gru.bias_hh_l0, 12)
        t[f"enc.{br_name}.gru.B"] = np.concatenate([b_ih, b_hh], axis=0)
        put(f"enc.{br_name}.proj.weight", br.proj.weight)
        put(f"enc.{br_name}.proj.bias", br.proj.bias)

    for nm in ("branch_gates", "radar_proj", "fusion", "ctrl_relax"):
        mod = getattr(model.enc, nm)
        put(f"enc.{nm}.weight", mod.weight)
        put(f"enc.{nm}.bias", mod.bias)

    put("res.trunk.0.weight", model.res.trunk[0].weight)
    put("res.trunk.0.bias", model.res.trunk[0].bias)
    put("res.trunk.2.weight", model.res.trunk[2].weight)
    put("res.trunk.2.bias", model.res.trunk[2].bias)
    put("res.j_head.weight", model.res.j_head.weight)
    put("res.j_head.bias", model.res.j_head.bias)
    put("res.l_head.weight", model.res.l_head.weight)
    put("res.l_head.bias", model.res.l_head.bias)
    put("res.g_act_head.weight", model.res.g_act_head.weight)
    put("res.g_act_head.bias", model.res.g_act_head.bias)
    put("res.env_head.weight", model.res.env_head.weight)
    put("res.env_head.bias", model.res.env_head.bias)

    put("b3.net.0.weight", model.b3.net[0].weight)
    put("b3.net.0.bias", model.b3.net[0].bias)
    put("b3.net.2.weight", model.b3.net[2].weight)
    put("b3.net.2.bias", model.b3.net[2].bias)
    put("b3.net.4.weight", model.b3.net[4].weight)
    put("b3.net.4.bias", model.b3.net[4].bias)

    put("het.net.0.weight", model.het.net[0].weight)
    put("het.net.0.bias", model.het.net[0].bias)
    put("het.net.2.weight", model.het.net[2].weight)
    put("het.net.2.bias", model.het.net[2].bias)
    put("het.net.4.weight", model.het.net[4].weight)
    put("het.net.4.bias", model.het.net[4].bias)
    put("het.interp_mat", model.het.interp_mat)

    if include_c4:
        put("c4_tcn.in_proj.weight", model.c4.in_proj.weight)
        put("c4_tcn.in_proj.bias", model.c4.in_proj.bias)
        for bi, blk in enumerate(model.c4.blocks):
            put(f"c4_tcn.b{bi}.c1.weight", blk.c1.weight)
            put(f"c4_tcn.b{bi}.c1.bias", blk.c1.bias)
            put(f"c4_tcn.b{bi}.c2.weight", blk.c2.weight)
            put(f"c4_tcn.b{bi}.c2.bias", blk.c2.bias)
        put("c4_tcn.prop.0.weight", model.c4.prop[0].weight)
        put("c4_tcn.prop.0.bias", model.c4.prop[0].bias)
        put("c4_tcn.prop.2.weight", model.c4.prop[2].weight)
        put("c4_tcn.prop.2.bias", model.c4.prop[2].bias)
        put("c4_tcn.az.0.weight", model.c4.az[0].weight)
        put("c4_tcn.az.0.bias", model.c4.az[0].bias)
        put("c4_tcn.az.2.weight", model.c4.az[2].weight)
        put("c4_tcn.az.2.bias", model.c4.az[2].bias)
        put("c4_tcn.ev_trunk.weight", model.c4.ev_trunk.weight)
        put("c4_tcn.ev_trunk.bias", model.c4.ev_trunk.bias)
        put("c4_tcn.ev_out.weight", model.c4.ev_out.weight)
        put("c4_tcn.ev_out.bias", model.c4.ev_out.bias)

    if include_zero_e4:
        # Neutral pass-through E4 so operational plan runs exact trained A5(fc_op) physics
        t["e4_op.net.0.weight"] = np.zeros((48, 117), dtype=np.float32)
        t["e4_op.net.0.bias"] = np.zeros((48,), dtype=np.float32)
        t["e4_op.net.2.weight"] = np.zeros((48, 48), dtype=np.float32)
        t["e4_op.net.2.bias"] = np.zeros((48,), dtype=np.float32)
        t["e4_op.net.4.weight"] = np.zeros((60, 48), dtype=np.float32)
        t["e4_op.net.4.bias"] = np.zeros((60,), dtype=np.float32)
        t["e4_op.norm_mu"] = np.zeros((117,), dtype=np.float32)
        t["e4_op.norm_sd"] = np.ones((117,), dtype=np.float32)
        basis = np.zeros((180, 5), dtype=np.float32)
        for s in range(180):
            u = s / 179.0
            om = 1.0 - u
            basis[s] = [om ** 4, 4.0 * u * (om ** 3), 6.0 * (u ** 2) * (om ** 2), 4.0 * (u ** 3) * om, u ** 4]
        t["e4_op.basis_substeps"] = basis
    return t


def write_nrtw_file(path: pathlib.Path, tensors: Dict[str, np.ndarray]) -> str:
    buf = bytearray()
    buf.extend(b"NRTW0001")
    buf.extend(struct.pack("<I", len(tensors)))
    for name, arr in tensors.items():
        arr_f = np.ascontiguousarray(arr, dtype=np.float32)
        nb = name.encode("utf-8")
        dims4 = list(arr_f.shape) + [1] * (4 - arr_f.ndim)
        flat = arr_f.ravel()
        buf.extend(struct.pack("<H", len(nb)))
        buf.extend(nb)
        buf.extend(struct.pack("<B", arr_f.ndim))
        buf.extend(struct.pack("<4I", *dims4))
        buf.extend(struct.pack("<I", int(flat.size)))
        buf.extend(flat.tobytes())
    raw = bytes(buf)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()
