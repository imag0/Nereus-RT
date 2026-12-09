"""
Standalone Mixed-Precision GPU Training, Calibration, Evaluation & NRTW Export
for NEREUS N3 Open.

Designed strictly for zero confidential thesis data usage:
- Operates solely on N3DS0001 binary shards from tools/training/n3_data_gen.cpp
- Trains independent PyTorch weights on CUDA (RTX 4070 bfloat16 AMP) or CPU
- Evaluates identical held-out metrics across CV, CTRV, Public T3, Open_Baseline,
  N3 Causal, and N3 Operational contracts at 15, 30, 60, and 120 seconds
- Supports checkpoint saving/resumption and NRTW0001 export
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import pathlib
import random
import time
from typing import Dict, List, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

from audit_dataset import load_shard
from n3_models import (
    DEFAULT_OPEN_VESSEL,
    N3SystemModel,
    blend_b3_batch,
    extract_tensors_for_nrtw,
    wrap_pi_torch,
    write_nrtw_file,
)


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def arr_to_tensors(arr: np.ndarray) -> Dict[str, torch.Tensor]:
    return {
        "x0": torch.from_numpy(arr["x0"].copy()),
        "x0_truth": torch.from_numpy(arr["x0_truth"].copy()),
        "d0": torch.from_numpy(arr["d0"].copy()),
        "ctrl0": torch.from_numpy(arr["ctrl0"].copy()),
        "wind_en": torch.from_numpy(arr["wind_en"].copy()),
        "wind_valid": torch.from_numpy(arr["wind_valid"].astype(np.float32).copy()),
        "gnss_outage_flag": torch.from_numpy(arr["gnss_outage_flag"].astype(np.int32).copy()),
        "is_calm_nominal": torch.from_numpy(arr["is_calm_nominal"].copy()),
        "vel_acc": torch.from_numpy(arr["vel_acc"].copy()),
        "backtest_err": torch.from_numpy(arr["backtest_err"].copy()),
        "ar0_abs": torch.from_numpy(arr["ar0_abs"].copy()),
        "ood_feats": torch.from_numpy(arr["ood_feats"].copy()),
        "ms_fast": torch.from_numpy(arr["ms_fast"].copy()),
        "ms_maneuver": torch.from_numpy(arr["ms_maneuver"].copy()),
        "ms_momentum": torch.from_numpy(arr["ms_momentum"].copy()),
        "ms_persistent": torch.from_numpy(arr["ms_persistent"].copy()),
        "ms_avail": torch.from_numpy(arr["ms_avail"].copy()),
        "nu_kin": torch.from_numpy(arr["nu_kin"].copy()),
        "hist_seq": torch.from_numpy(arr["hist_seq"].copy()),
        "gt_rel_traj": torch.from_numpy(arr["gt_rel_traj"].copy()),
        "gt_ctrl": torch.from_numpy(arr["gt_ctrl"].copy()),
        "gt_event": torch.from_numpy(arr["gt_event"].copy()),
        "maneuver_id": torch.from_numpy(arr["maneuver_id"].copy()),
        "is_nominal": torch.from_numpy(arr["is_nominal_vessel"].copy()),
        "hist_len_s": torch.from_numpy(arr["hist_len_s"].copy()),
        "base_cv": torch.from_numpy(arr["base_cv"].copy()),
        "base_ctrv": torch.from_numpy(arr["base_ctrv"].copy()),
        "base_cacc": torch.from_numpy(arr["base_cacc"].copy()),
        "base_t3_causal": torch.from_numpy(arr["base_t3_causal"].copy()),
        "base_t3_cond": torch.from_numpy(arr["base_t3_cond"].copy()),
        "base_open_b3": torch.from_numpy(arr["base_open_b3"].copy()),
    }


def make_loader(tdict: Dict[str, torch.Tensor], keys: List[str], batch_size: int, shuffle: bool) -> DataLoader:
    ds = TensorDataset(*[tdict[k] for k in keys])
    return DataLoader(ds, batch_size=batch_size, shuffle=shuffle, pin_memory=torch.cuda.is_available(), drop_last=False)


def mirror_c4_inputs(hist_seq: torch.Tensor, ctrl0: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
    """
    Port/starboard mirror transform:
      [u, v, r, rps, drps, sin_azl, cos_azl, sin_azr, cos_azr, d_az, wu, wv, m]
      -> negate v(1), r(2), d_az(9), wv(11), swap & negate (az_l <-> az_r).
    """
    hm = hist_seq.clone()
    hm[:, :, 1] = -hist_seq[:, :, 1]
    hm[:, :, 2] = -hist_seq[:, :, 2]
    hm[:, :, 5] = -hist_seq[:, :, 7]   # -sin(az_r) -> sin(az_l')
    hm[:, :, 6] = hist_seq[:, :, 8]    # cos(az_r) -> cos(az_l')
    hm[:, :, 7] = -hist_seq[:, :, 5]   # -sin(az_l) -> sin(az_r')
    hm[:, :, 8] = hist_seq[:, :, 6]    # cos(az_l) -> cos(az_r')
    hm[:, :, 9] = -hist_seq[:, :, 9]
    hm[:, :, 11] = -hist_seq[:, :, 11]

    cm = ctrl0.clone()
    cm[:, 0] = -ctrl0[:, 0]
    cm[:, 2] = -ctrl0[:, 3]
    cm[:, 3] = -ctrl0[:, 2]
    return hm, cm


def mirror_a5_batch(batch: Dict[str, torch.Tensor]) -> Dict[str, torch.Tensor]:
    """Mirror physical trajectory inputs across port/starboard axis cleanly."""
    hm, cm = mirror_c4_inputs(batch["hist_seq"], batch["ctrl0"])
    out = dict(batch)
    out["hist_seq"] = hm
    out["ctrl0"] = cm

    x0 = batch["x0"].clone()
    # Pose mirrored in heading psi -> -psi; body nu mirrored in v -> -v, r -> -r
    x0[:, 2] = -batch["x0"][:, 2]
    x0[:, 4] = -batch["x0"][:, 4]
    x0[:, 5] = -batch["x0"][:, 5]
    out["x0"] = x0

    d0 = batch["d0"].clone()
    d0[:, 1] = -batch["d0"][:, 1]
    d0[:, 2] = -batch["d0"][:, 2]
    out["d0"] = d0

    # Wind reflected across North axis: wind_e -> -wind_e, wind_n -> wind_n when psi -> -psi => wb_v -> -wb_v
    w = batch["wind_en"].clone()
    w[:, 0] = -batch["wind_en"][:, 0]
    out["wind_en"] = w

    nk = batch["nu_kin"].clone()
    nk[:, :, 1] = -batch["nu_kin"][:, :, 1]
    nk[:, :, 2] = -batch["nu_kin"][:, :, 2]
    out["nu_kin"] = nk

    for key in ("ms_fast", "ms_maneuver", "ms_momentum", "ms_persistent"):
        m = batch[key].clone()
        # [u, v, r, du, rps, sin_az, cos_az, rudder]
        m[:, :, 1] = -batch[key][:, :, 1]
        m[:, :, 2] = -batch[key][:, :, 2]
        m[:, :, 5] = -batch[key][:, :, 5]
        m[:, :, 7] = -batch[key][:, :, 7]
        out[key] = m
    return out


def trajectory_metrics(
    pred: np.ndarray,   # [N, 120, 6]
    gt: np.ndarray,     # [N, 120, 6]
    maneuver_id: np.ndarray,
    is_calm_nominal: np.ndarray | None = None,
    x0: np.ndarray | None = None,
    x0_truth: np.ndarray | None = None,
) -> Dict[str, float]:
    dpos = pred[:, :, :2] - gt[:, :, :2]
    dist = np.linalg.norm(dpos, axis=-1)  # [N, 120]

    # Tangent unit vector along true heading gt_psi for along-track / cross-track breakdown
    gt_psi = gt[:, :, 2]
    sin_p = np.sin(gt_psi)
    cos_p = np.cos(gt_psi)
    ate = np.abs(dpos[:, :, 0] * sin_p + dpos[:, :, 1] * cos_p)
    xte = np.abs(dpos[:, :, 0] * cos_p - dpos[:, :, 1] * sin_p)

    dpsi = np.abs(np.arctan2(np.sin(pred[:, :, 2] - gt_psi), np.cos(pred[:, :, 2] - gt_psi))) * (180.0 / math.pi)

    out: Dict[str, float] = {
        "ade_120_m": float(np.mean(dist)),
        "pos_rmse_120_m": float(np.sqrt(np.mean(dist * dist))),
        "ate_120_mean_m": float(np.mean(ate)),
        "xte_120_mean_m": float(np.mean(xte)),
        "hdg_mae_120_deg": float(np.mean(dpsi)),
        "fde120_p50_m": float(np.percentile(dist[:, 119], 50)),
        "fde120_p95_m": float(np.percentile(dist[:, 119], 95)),
        "fde120_p99_m": float(np.percentile(dist[:, 119], 99)),
        "fde120_max_m": float(np.max(dist[:, 119])),
    }
    for h in (15, 30, 60, 120):
        idx = h - 1
        out[f"fde_{h}s_m"] = float(np.mean(dist[:, idx]))
        out[f"hdg_{h}s_deg"] = float(np.mean(dpsi[:, idx]))
        out[f"xte_{h}s_m"] = float(np.mean(xte[:, idx]))

    sl_mask = (maneuver_id == 0)
    out["straight_drift_120_m"] = float(np.mean(xte[sl_mask, 119])) if np.any(sl_mask) else 0.0
    if is_calm_nominal is not None and np.any(sl_mask):
        calm_m = sl_mask & (is_calm_nominal > 0.5)
        dist_m = sl_mask & ~(is_calm_nominal > 0.5)
        out["disturbed_sl_xte120_m"] = float(np.mean(xte[dist_m, 119])) if np.any(dist_m) else 0.0
        out["calm_nominal_xte120_m"] = float(np.mean(xte[calm_m, 119])) if np.any(calm_m) else 0.0
        if np.any(calm_m) and x0 is not None and x0_truth is not None:
            sp_t = np.sin(x0_truth[calm_m, 2])
            cp_t = np.cos(x0_truth[calm_m, 2])
            gt_off = gt[calm_m, 119, :2] - (x0_truth[calm_m, :2] - x0[calm_m, :2])
            phys_xte = np.abs(gt_off[:, 0] * cp_t - gt_off[:, 1] * sp_t)
            sp_0 = np.sin(x0[calm_m, 2])
            cp_0 = np.cos(x0[calm_m, 2])
            eq_drift = np.abs(pred[calm_m, 119, 0] * cp_0 - pred[calm_m, 119, 1] * sp_0)
            out["calm_nominal_phys_disp_120_m"] = float(np.mean(phys_xte))
            out["calm_nominal_eq_drift_120_m"] = float(np.mean(eq_drift))
    return out


def compute_b3_features_torch(batch: Dict[str, torch.Tensor], d0_ref: float) -> torch.Tensor:
    x0 = batch["x0"]
    ctrl0 = batch["ctrl0"]
    speed = torch.hypot(x0[:, 3], x0[:, 4])
    az_m = 0.5 * (ctrl0[:, 2] + ctrl0[:, 3])
    ood_dk = batch.get("ood_dk", torch.zeros_like(speed))
    return torch.stack([
        speed / 8.0,
        x0[:, 4].abs() / 1.5,
        x0[:, 5].abs() / 0.05,
        batch["ar0_abs"] / 0.05,
        ctrl0[:, 1] / 45.0,
        torch.sin(az_m).abs(),
        torch.clamp(batch["backtest_err"] / 10.0, 0.0, 5.0),
        torch.clamp(ood_dk / max(1e-3, d0_ref), 0.0, 6.0),
        batch["wind_valid"],
        torch.full_like(speed, 180.0 / 300.0),
        torch.ones_like(speed),
        torch.zeros_like(speed),
    ], dim=-1)


def compute_het_features_torch(batch: Dict[str, torch.Tensor], fc4: torch.Tensor | None) -> torch.Tensor:
    seq_last = batch["hist_seq"][:, 119, :]  # [B, 13]
    ood_f = batch["ood_feats"]               # [B, 12]
    ctrl0 = batch["ctrl0"]
    if fc4 is None:
        zeros = torch.zeros((ctrl0.shape[0], 12), device=ctrl0.device, dtype=ctrl0.dtype)
        return torch.cat([seq_last, ood_f, zeros], dim=-1)
    h_idx = [14, 29, 59, 119]
    drps = torch.stack([(fc4[:, s, 1] - ctrl0[:, 1]) / 20.0 for s in h_idx], dim=-1)
    dazl = torch.stack([wrap_pi_torch(fc4[:, s, 2] - ctrl0[:, 2]) / 0.5 for s in h_idx], dim=-1)
    dazr = torch.stack([wrap_pi_torch(fc4[:, s, 3] - ctrl0[:, 3]) / 0.5 for s in h_idx], dim=-1)
    return torch.cat([seq_last, ood_f, drps, dazl, dazr], dim=-1)


def build_ood_bank_and_calibrate(
    model: N3SystemModel,
    t_train: Dict[str, torch.Tensor],
    t_cal: Dict[str, torch.Tensor],
    t_ood: Dict[str, torch.Tensor],
    n_ref: int = 384,
) -> Dict[str, object]:
    """Fit mean/std strictly on train, select furthest-point bank on train, calibrate d0/abstain on cal."""
    raw = t_train["ood_feats"].cpu().numpy()
    mean = np.mean(raw, axis=0)
    std = np.maximum(np.std(raw, axis=0), 1e-3)
    norm_train = (raw - mean) / std

    # Deterministic furthest-point + random cover for uniform operating-envelope support
    rng = np.random.default_rng(20261208)
    n_tr = norm_train.shape[0]
    k_pick = min(n_ref, n_tr)
    chosen = [int(np.argmin(np.linalg.norm(norm_train, axis=1)))]
    dmin = np.linalg.norm(norm_train - norm_train[chosen[0]], axis=1)
    for _ in range(1, k_pick):
        nxt = int(np.argmax(dmin))
        chosen.append(nxt)
        dnew = np.linalg.norm(norm_train - norm_train[nxt], axis=1)
        dmin = np.minimum(dmin, dnew)
    ref_bank = norm_train[chosen]

    def eval_dk(f_arr: np.ndarray, k_nn: int = 5) -> np.ndarray:
        fn = (f_arr - mean) / std
        dists = np.linalg.norm(fn[:, None, :] - ref_bank[None, :, :], axis=-1)
        part = np.partition(dists, k_nn - 1, axis=1)[:, k_nn - 1]
        return part

    dk_cal = eval_dk(t_cal["ood_feats"].cpu().numpy(), 5)
    dk_ood = eval_dk(t_ood["ood_feats"].cpu().numpy(), 5)
    # Strictly calibrate on cal quantiles without peeking at ood_test
    d50, d95, d99 = np.percentile(dk_cal, [50.0, 95.0, 99.0])
    d0 = float(max(d99 * 1.15, d95 * 1.45, 3.0))
    temp = float(max(0.35, 0.25 * (d0 - d50)))
    abstain_d = float(max(d0 * 1.45, d99 * 1.65))
    return {
        "k_nn": 5,
        "min_gate": 0.0,
        "d0": round(d0, 5),
        "temp": round(temp, 5),
        "abstain_d": round(abstain_d, 5),
        "mean": mean.tolist(),
        "std": std.tolist(),
        "ref_bank": [[round(float(v), 5) for v in row] for row in ref_bank],
        "diag": {
            "cal_dk_p50": float(d50),
            "cal_dk_p95": float(d95),
            "cal_dk_p99": float(d99),
            "ood_dk_p50": float(np.percentile(dk_ood, 50)),
            "ood_dk_p95": float(np.percentile(dk_ood, 95)),
        },
    }


def compute_ood_gate_from_dk(dk: torch.Tensor, ood_cfg: Dict[str, object] | None) -> torch.Tensor:
    if not ood_cfg:
        return torch.ones_like(dk)
    d0 = float(ood_cfg["d0"])
    temp = max(1e-4, float(ood_cfg["temp"]))
    min_g = float(ood_cfg.get("min_gate", 0.0))
    g = torch.sigmoid((d0 - dk) / temp)
    if min_g > 0.0:
        g = min_g + (1.0 - min_g) * g
    return g


@torch.no_grad()
def predict_all_candidates(
    model: N3SystemModel,
    tdict: Dict[str, torch.Tensor],
    device: torch.device,
    batch_size: int = 256,
    ood_cfg: Dict[str, object] | None = None,
) -> Dict[str, np.ndarray]:
    model.eval()
    keys = [
        "x0", "d0", "ctrl0", "wind_en", "wind_valid", "backtest_err", "ar0_abs",
        "ood_feats", "ms_fast", "ms_maneuver", "ms_momentum", "ms_persistent",
        "ms_avail", "nu_kin", "hist_seq", "gt_ctrl",
        "base_cv", "base_ctrv", "base_cacc", "base_t3_causal",
    ]
    if "ood_dk" in tdict:
        keys.append("ood_dk")
    loader = make_loader(tdict, keys, batch_size=batch_size, shuffle=False)

    d0_ref = float(ood_cfg["d0"]) if ood_cfg else 4.5
    preds = {k: [] for k in ("n3_c4_a5", "n3_a5_relax", "n3_causal_b3", "n3_cond_a5", "het_var_xy", "fc4", "ood_gate")}

    for tup in loader:
        b = {k: v.to(device) for k, v in zip(keys, tup)}
        og = compute_ood_gate_from_dk(b["ood_dk"], ood_cfg) if "ood_dk" in b else torch.ones_like(b["ar0_abs"])
        fc4, _ = model.c4(b["hist_seq"], b["ctrl0"])
        enc_out = model.enc(
            b["ms_fast"], b["ms_maneuver"], b["ms_momentum"], b["ms_persistent"],
            b["ms_avail"], b["ctrl0"], b["x0"][:, 5]
        )
        a5_relax = model.rollout_a5(b, future_ctrl=None, cond_mode=False, horizon_s=120, enc_out=enc_out, ood_gate=og)
        a5_c4 = model.rollout_a5(b, future_ctrl=fc4, cond_mode=True, horizon_s=120, enc_out=enc_out, ood_gate=og)
        a5_cond = model.rollout_a5(b, future_ctrl=b["gt_ctrl"], cond_mode=True, horizon_s=120, enc_out=enc_out, ood_gate=og)

        gf = compute_b3_features_torch(b, d0_ref=d0_ref)
        b3_w = model.b3(gf)
        n3_b3 = blend_b3_batch(
            (b["base_cv"], b["base_ctrv"], b["base_cacc"], b["base_t3_causal"], a5_relax, a5_c4),
            b3_w,
        )
        hf = compute_het_features_torch(b, fc4)
        cov = model.het(hf, a5_c4[:, :, 2])  # [B, 120, 4]

        preds["n3_c4_a5"].append(a5_c4.cpu().numpy())
        preds["n3_a5_relax"].append(a5_relax.cpu().numpy())
        preds["n3_causal_b3"].append(n3_b3.cpu().numpy())
        preds["n3_cond_a5"].append(a5_cond.cpu().numpy())
        preds["het_var_xy"].append(cov.cpu().numpy())
        preds["fc4"].append(fc4.cpu().numpy())
        preds["ood_gate"].append(og.cpu().numpy())

    return {k: np.concatenate(v, axis=0) for k, v in preds.items()}


def build_warmup_cosine_scheduler(
    optimizer: torch.optim.Optimizer,
    total_steps: int,
    warmup_frac: float = 0.08,
    min_lr_ratio: float = 0.03,
) -> torch.optim.lr_scheduler.LambdaLR:
    total_steps = max(1, total_steps)
    warmup_steps = max(1, int(round(total_steps * warmup_frac)))

    def lr_lambda(step: int) -> float:
        if step < warmup_steps:
            return float(step + 1) / float(warmup_steps)
        prog = float(step - warmup_steps) / float(max(1, total_steps - warmup_steps))
        prog = min(1.0, max(0.0, prog))
        cos_val = 0.5 * (1.0 + math.cos(math.pi * prog))
        return min_lr_ratio + (1.0 - min_lr_ratio) * cos_val

    return torch.optim.lr_scheduler.LambdaLR(optimizer, lr_lambda)


def a5_multistep_loss(
    model: N3SystemModel,
    b: Dict[str, torch.Tensor],
    fc4: torch.Tensor,
    hor: int,
) -> Tuple[torch.Tensor, torch.Tensor]:
    B = b["x0"].shape[0]
    dev = b["x0"].device
    dt = b["x0"].dtype
    enc_out = model.enc(
        b["ms_fast"], b["ms_maneuver"], b["ms_momentum"], b["ms_persistent"],
        b["ms_avail"], b["ctrl0"], b["x0"][:, 5]
    )
    # Fuse cond + c4 + relax into 1 vectorized 3*B rollout loop (huge speedup on CUDA kernel-launch bound ops)
    b_rep = {k: torch.cat([b[k], b[k], b[k]], dim=0) for k in ("x0", "d0", "ctrl0", "wind_en", "wind_valid", "nu_kin")}
    enc_rep = tuple(torch.cat([t, t, t], dim=0) for t in enc_out)
    zero_ctrl = torch.zeros_like(fc4[:, :hor, :])
    future_ctrl_3b = torch.cat([b["gt_ctrl"][:, :hor, :], fc4[:, :hor, :], zero_ctrl], dim=0)
    cond_mask_3b = torch.cat([
        torch.ones(B, device=dev, dtype=dt),
        torch.ones(B, device=dev, dtype=dt),
        torch.zeros(B, device=dev, dtype=dt),
    ], dim=0)
    blend_a0_3b = torch.cat([
        torch.full((2 * B,), 0.25, device=dev, dtype=dt),
        torch.full((B,), 0.85, device=dev, dtype=dt),
    ], dim=0)
    blend_tau_3b = torch.cat([
        torch.full((2 * B,), 2.0, device=dev, dtype=dt),
        torch.full((B,), 6.0, device=dev, dtype=dt),
    ], dim=0)

    traj_3b = model.rollout_a5_stacked(
        b_rep, future_ctrl_3b, cond_mask_3b, blend_a0_3b, blend_tau_3b, hor, enc_rep, ood_gate=1.0
    )
    traj_cond = traj_3b[:B]
    traj_c4 = traj_3b[B:2 * B]
    traj_rel = traj_3b[2 * B:, :min(60, hor), :]

    gt = b["gt_rel_traj"][:, :hor, :]

    def traj_loss(pred_t: torch.Tensor, target_t: torch.Tensor) -> torch.Tensor:
        t_steps = target_t.shape[1]
        d_en = torch.norm(pred_t[:, :, :2] - target_t[:, :, :2] + 1e-6, dim=-1)
        h_norm = torch.linspace(0.5, 1.5, t_steps, device=pred_t.device, dtype=pred_t.dtype).unsqueeze(0)
        h_w = (1.0 + 0.85 * torch.exp(-torch.arange(t_steps, device=pred_t.device, dtype=pred_t.dtype) / 25.0)).unsqueeze(0)
        l_pos = (F.smooth_l1_loss(d_en / (12.0 * h_norm), torch.zeros_like(d_en), beta=0.5, reduction="none") * h_w).mean()
        l_hdg = ((1.0 - torch.cos(pred_t[:, :, 2] - target_t[:, :, 2])) * h_w).mean()
        l_nu = F.smooth_l1_loss(
            (pred_t[:, :, 3:5] - target_t[:, :, 3:5]) / torch.tensor([1.5, 0.5], device=pred_t.device, dtype=pred_t.dtype),
            torch.zeros_like(pred_t[:, :, 3:5]),
        ).mean()
        return l_pos + 1.5 * l_hdg + 0.35 * l_nu

    # Equivariant port/starboard reflection symmetry at both t0 and mid-horizon state
    bm = mirror_a5_batch(b)
    lat_m, _, _ = model.enc(
        bm["ms_fast"], bm["ms_maneuver"], bm["ms_momentum"], bm["ms_persistent"],
        bm["ms_avail"], bm["ctrl0"], bm["x0"][:, 5]
    )
    f_o = model.res(b["x0"][:, 3:6], b["x0"][:, 2], b["ctrl0"], b["d0"], b["wind_en"], b["wind_valid"], 0.2, enc_out[0], 1.0)
    f_m = model.res(bm["x0"][:, 3:6], bm["x0"][:, 2], bm["ctrl0"], bm["d0"], bm["wind_en"], bm["wind_valid"], 0.2, lat_m, 1.0)
    idx_mid = min(29, hor - 1)
    nu_mid = traj_cond[:, idx_mid, 3:6].detach()
    psi_mid = traj_cond[:, idx_mid, 2].detach()
    nu_mid_m = torch.stack([nu_mid[:, 0], -nu_mid[:, 1], -nu_mid[:, 2]], dim=-1)
    c_mid = b["gt_ctrl"][:, idx_mid, :]
    c_mid_m = torch.stack([-c_mid[:, 0], c_mid[:, 1], -c_mid[:, 3], -c_mid[:, 2]], dim=-1)
    f2_o = model.res(nu_mid, psi_mid, c_mid, b["d0"], b["wind_en"], b["wind_valid"], 0.5, enc_out[0], 1.0)
    f2_m = model.res(nu_mid_m, -psi_mid, c_mid_m, bm["d0"], bm["wind_en"], bm["wind_valid"], 0.5, lat_m, 1.0)
    l_sym = 0.5 * (
        ((f_o[:, 0] - f_m[:, 0]).abs() / 5.0e4).mean() +
        ((f_o[:, 1] + f_m[:, 1]).abs() / 8.0e4).mean() +
        ((f_o[:, 2] + f_m[:, 2]).abs() / 6.0e5).mean() +
        ((f2_o[:, 0] - f2_m[:, 0]).abs() / 5.0e4).mean() +
        ((f2_o[:, 1] + f2_m[:, 1]).abs() / 8.0e4).mean() +
        ((f2_o[:, 2] + f2_m[:, 2]).abs() / 6.0e5).mean()
    )
    # Zero residual equilibrium strictly on calm nominal straight-line episodes (without fighting wind/wave runs)
    calm_w = b["is_calm_nominal"]
    l_eq = (calm_w * ((f_o[:, 0].abs() / 5.0e4) + (f_o[:, 1].abs() / 5.0e4) + (f_o[:, 2].abs() / 4.0e5))).mean()

    loss = (
        0.50 * traj_loss(traj_cond, gt) +
        0.45 * traj_loss(traj_c4, gt) +
        0.20 * traj_loss(traj_rel, gt[:, :min(60, hor), :]) +
        0.50 * l_sym +
        0.35 * l_eq
    )
    return loss, traj_c4


def benchmark_a5_throughput(
    model: N3SystemModel,
    t_train: Dict[str, torch.Tensor],
    a5_keys: List[str],
    device: torch.device,
    batch_sizes: List[int],
) -> None:
    print("\n=== END-TO-END MULTI-ROLLOUT (H=120) THROUGHPUT BENCHMARK ===")
    a5_params = list(model.enc.parameters()) + list(model.res.parameters()) + [model.d0_gate_logits, model.log_dtau_scale]
    for bs in batch_sizes:
        loader = make_loader(t_train, a5_keys, batch_size=bs, shuffle=False)
        opt = torch.optim.AdamW(a5_params, lr=1e-4)
        if torch.cuda.is_available():
            torch.cuda.reset_peak_memory_stats(device)
        it = iter(loader)
        timings = []
        model.train()
        model.c4.eval()
        for step in range(4):
            try:
                tup = next(it)
            except StopIteration:
                it = iter(loader)
                tup = next(it)
            b = {k: v.to(device, non_blocking=True) for k, v in zip(a5_keys, tup)}
            if len(b["x0"]) < bs // 2:
                continue
            with torch.no_grad():
                fc4, _ = model.c4(b["hist_seq"], b["ctrl0"])
            if torch.cuda.is_available():
                torch.cuda.synchronize(device)
            t0 = time.perf_counter()
            opt.zero_grad(set_to_none=True)
            loss, _ = a5_multistep_loss(model, b, fc4, hor=120)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(a5_params, 1.5)
            opt.step()
            if torch.cuda.is_available():
                torch.cuda.synchronize(device)
            dt = time.perf_counter() - t0
            if step >= 1:
                timings.append((len(b["x0"]), dt))
        tot_n = sum(n for n, _ in timings)
        tot_t = sum(t for _, t in timings)
        vram = float(torch.cuda.max_memory_allocated(device) / 1e6) if torch.cuda.is_available() else 0.0
        print(f"  [B={bs:4d}] {tot_n / max(1e-6, tot_t):7.1f} traj/s | {1000.0 * tot_t / max(1, len(timings)):6.1f} ms/step | peak_VRAM={vram:6.1f} MB")


def train_and_evaluate(args: argparse.Namespace) -> int:
    set_seed(args.seed)
    device = torch.device("cuda" if (torch.cuda.is_available() and not args.cpu) else "cpu")
    use_amp = (device.type == "cuda")
    is_griffith = (args.model_name.upper() == "GRIFFITH")
    print(f"Model={args.model_name} | Device={device}, amp_bfloat16={use_amp}, cpu_threads={torch.get_num_threads()}")

    data_dir = pathlib.Path(args.data_dir)
    out_dir = pathlib.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    t0_load = time.perf_counter()
    t_train = arr_to_tensors(load_shard(data_dir / "train.bin"))
    t_val = arr_to_tensors(load_shard(data_dir / "val.bin"))
    t_cal = arr_to_tensors(load_shard(data_dir / "cal.bin"))
    t_test = arr_to_tensors(load_shard(data_dir / "test.bin"))
    t_ood = arr_to_tensors(load_shard(data_dir / "ood_test.bin"))
    print(f"Loaded dataset shards into RAM in {time.perf_counter() - t0_load:.2f} s "
          f"[train={len(t_train['x0'])}, val={len(t_val['x0'])}, cal={len(t_cal['x0'])}, "
          f"test={len(t_test['x0'])}, ood={len(t_ood['x0'])}]")

    model = N3SystemModel().to(device)
    loaded_ckpt = None
    if args.resume_ckpt and pathlib.Path(args.resume_ckpt).exists():
        loaded_ckpt = torch.load(args.resume_ckpt, map_location=device, weights_only=False)
        model.load_state_dict(loaded_ckpt["model_state"])
        print(f"Resumed model state from {args.resume_ckpt}")
    param_cnt = sum(p.numel() for p in model.parameters())
    print(f"N3SystemModel total parameters: {param_cnt:,}")

    a5_keys = [
        "x0", "d0", "ctrl0", "wind_en", "wind_valid",
        "ms_fast", "ms_maneuver", "ms_momentum", "ms_persistent", "ms_avail",
        "nu_kin", "hist_seq", "gt_rel_traj", "gt_ctrl", "maneuver_id", "is_calm_nominal",
    ]

    if args.bench_only:
        benchmark_a5_throughput(model, t_train, a5_keys, device, args.a5_batch_candidates)
        return 0

    c4_elapsed = 0.0
    c4_sps = 0.0
    c4_history: List[Dict[str, object]] = []
    a5_elapsed = 0.0
    a5_sps = 0.0
    a5_history: List[Dict[str, object]] = []
    best_a5_val = 0.0

    if not args.eval_only:
        # ------------------------------------------------------------------
        # Phase B.1: Train Causal Steering TCN (C4) with Warmup + Mirror Symmetry
        # ------------------------------------------------------------------
        c4_keys = ["hist_seq", "ctrl0", "gt_ctrl", "gt_event", "maneuver_id", "is_calm_nominal"]
        c4_tr_loader = make_loader(t_train, c4_keys, batch_size=args.batch_size, shuffle=True)
        c4_val_loader = make_loader(t_val, c4_keys, batch_size=args.batch_size, shuffle=False)

        opt_c4 = torch.optim.AdamW(model.c4.parameters(), lr=args.c4_lr, weight_decay=1e-4)
        sched_c4 = build_warmup_cosine_scheduler(opt_c4, total_steps=args.c4_epochs * len(c4_tr_loader), warmup_frac=args.warmup_frac)
        t_c4_start = time.perf_counter()
        best_c4_val = 1e9
        best_c4_state = None

        h_weights = torch.exp(-torch.arange(120, device=device, dtype=torch.float32) / 65.0).view(1, 120)
        for ep in range(1, args.c4_epochs + 1):
            model.c4.train()
            tr_loss_acc = 0.0
            n_samp = 0
            for h_seq, ctrl0, gt_c, gt_ev, man_id, calm_flg in c4_tr_loader:
                h_seq = h_seq.to(device, non_blocking=True)
                ctrl0 = ctrl0.to(device, non_blocking=True)
                gt_c = gt_c.to(device, non_blocking=True)
                gt_ev = gt_ev.to(device, non_blocking=True)
                man_id = man_id.to(device, non_blocking=True)
                calm_flg = calm_flg.to(device, non_blocking=True)

                opt_c4.zero_grad(set_to_none=True)
                with torch.amp.autocast(device.type, dtype=torch.bfloat16, enabled=use_amp):
                    fc4, ev_raw = model.c4(h_seq, ctrl0)
                    hm, cm = mirror_c4_inputs(h_seq, ctrl0)
                    fc4_m, _ = model.c4(hm, cm)

                    l_rps = F.smooth_l1_loss((fc4[:, :, 1] - gt_c[:, :, 1]) / 10.0, torch.zeros_like(gt_c[:, :, 1]), reduction="none")
                    d_azl = wrap_pi_torch(fc4[:, :, 2] - gt_c[:, :, 2]) / 0.20
                    d_azr = wrap_pi_torch(fc4[:, :, 3] - gt_c[:, :, 3]) / 0.20
                    l_az = F.smooth_l1_loss(d_azl, torch.zeros_like(d_azl), reduction="none") + \
                           F.smooth_l1_loss(d_azr, torch.zeros_like(d_azr), reduction="none")
                    l_ctrl = ((l_rps + 1.5 * l_az) * h_weights).mean()

                    d_slew = (fc4[:, 1:, 2] - fc4[:, :-1, 2]).abs().mean()
                    sl = ((man_id == 0) & (calm_flg > 0.5)).float().unsqueeze(1)
                    l_sl = (sl * ((fc4[:, :, 2] - ctrl0[:, 2:3]).abs() + (fc4[:, :, 1] - ctrl0[:, 1:2]).abs() / 10.0)).mean()
                    l_sym = (wrap_pi_torch(fc4[:, :, 2] + fc4_m[:, :, 3]).abs() +
                             wrap_pi_torch(fc4[:, :, 3] + fc4_m[:, :, 2]).abs() +
                             (fc4[:, :, 1] - fc4_m[:, :, 1]).abs() / 15.0).mean()

                    l_ev = (
                        0.25 * F.binary_cross_entropy_with_logits(ev_raw[:, 0], gt_ev[:, 0]) +
                        0.15 * F.smooth_l1_loss(torch.sigmoid(ev_raw[:, 1]) * 120.0, gt_ev[:, 1]) / 60.0 +
                        0.15 * F.smooth_l1_loss(F.softplus(ev_raw[:, 2]), gt_ev[:, 2]) +
                        0.15 * F.smooth_l1_loss(torch.sigmoid(ev_raw[:, 3]), gt_ev[:, 3]) +
                        0.25 * F.cross_entropy(ev_raw[:, 4:7], gt_ev[:, 4].long())
                    )
                    loss = l_ctrl + 0.10 * d_slew + 0.25 * l_sl + 0.55 * l_sym + 0.10 * l_ev

                loss.backward()
                torch.nn.utils.clip_grad_norm_(model.c4.parameters(), 2.0)
                opt_c4.step()
                sched_c4.step()
                tr_loss_acc += float(loss.detach()) * len(h_seq)
                n_samp += len(h_seq)

            model.c4.eval()
            val_acc = 0.0
            vn = 0
            with torch.no_grad():
                for h_seq, ctrl0, gt_c, _, _, _ in c4_val_loader:
                    h_seq, ctrl0, gt_c = h_seq.to(device), ctrl0.to(device), gt_c.to(device)
                    fc4, _ = model.c4(h_seq, ctrl0)
                    vr = ((fc4[:, :, 1] - gt_c[:, :, 1]).abs() / 10.0).mean() + \
                         1.5 * (wrap_pi_torch(fc4[:, :, 2] - gt_c[:, :, 2]).abs() / 0.20).mean()
                    val_acc += float(vr) * len(h_seq)
                    vn += len(h_seq)
            val_score = val_acc / max(1, vn)
            if val_score < best_c4_val:
                best_c4_val = val_score
                best_c4_state = {k: v.detach().cpu().clone() for k, v in model.c4.state_dict().items()}
            c4_history.append({"epoch": ep, "train_loss": tr_loss_acc / max(1, n_samp), "val_ctrl_err": val_score})
            if ep == 1 or ep == args.c4_epochs or ep % max(1, args.c4_epochs // 5) == 0:
                print(f"  [C4 ep {ep:02d}/{args.c4_epochs}] lr={opt_c4.param_groups[0]['lr']:.2e} train_loss={c4_history[-1]['train_loss']:.4f}, val_ctrl_err={val_score:.4f}")

        c4_elapsed = time.perf_counter() - t_c4_start
        if best_c4_state is not None:
            model.c4.load_state_dict({k: v.to(device) for k, v in best_c4_state.items()})
        c4_sps = (len(t_train["x0"]) * args.c4_epochs) / max(1e-6, c4_elapsed)
        print(f"C4 finished in {c4_elapsed:.2f}s ({c4_sps:,.0f} samples/s), best val_ctrl_err={best_c4_val:.4f}")

        # ------------------------------------------------------------------
        # Phase B.2: Differentiable Physics-Informed Rollout Training (A5)
        # ------------------------------------------------------------------
        n_tr = len(t_train["x0"])
        n_va = len(t_val["x0"])
        gpu_tr = {k: t_train[k].to(device) for k in a5_keys}
        gpu_val = {k: t_val[k].to(device) for k in a5_keys}
        steps_per_ep = math.ceil(n_tr / args.a5_batch_size)

        a5_params = list(model.enc.parameters()) + list(model.res.parameters()) + [model.d0_gate_logits, model.log_dtau_scale]
        opt_a5 = torch.optim.AdamW(a5_params, lr=args.a5_lr, weight_decay=1e-4)
        sched_a5 = build_warmup_cosine_scheduler(opt_a5, total_steps=args.a5_epochs * steps_per_ep, warmup_frac=args.warmup_frac)

        t_a5_start = time.perf_counter()
        best_a5_val = 1e9
        best_a5_state = None

        for ep in range(1, args.a5_epochs + 1):
            if ep <= max(1, args.a5_epochs // 5):
                hor = 45
            elif ep <= max(2, (args.a5_epochs * 2) // 5):
                hor = 80
            else:
                hor = 120

            model.train()
            model.c4.eval()
            tr_loss_acc = 0.0
            n_samp = 0
            perm = torch.randperm(n_tr, device=device)
            for s0 in range(0, n_tr, args.a5_batch_size):
                idx = perm[s0:min(n_tr, s0 + args.a5_batch_size)]
                b = {k: gpu_tr[k].index_select(0, idx) for k in a5_keys}
                with torch.no_grad():
                    fc4, _ = model.c4(b["hist_seq"], b["ctrl0"])

                opt_a5.zero_grad(set_to_none=True)
                loss, _ = a5_multistep_loss(model, b, fc4, hor=hor)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(a5_params, 1.5)
                opt_a5.step()
                sched_a5.step()

                tr_loss_acc += float(loss.detach()) * len(idx)
                n_samp += len(idx)

            # Full 120s + 30s validation selection (fused 2-rollout stack, never touching test/ood_test)
            model.eval()
            val_c4_120 = 0.0
            val_cond_120 = 0.0
            val_c4_30 = 0.0
            val_cond_30 = 0.0
            vn = 0
            with torch.no_grad():
                for s0 in range(0, n_va, args.a5_batch_size):
                    s1 = min(n_va, s0 + args.a5_batch_size)
                    b = {k: gpu_val[k][s0:s1] for k in a5_keys}
                    Bn = s1 - s0
                    fc4, _ = model.c4(b["hist_seq"], b["ctrl0"])
                    enc_out = model.enc(
                        b["ms_fast"], b["ms_maneuver"], b["ms_momentum"], b["ms_persistent"],
                        b["ms_avail"], b["ctrl0"], b["x0"][:, 5]
                    )
                    b_rep = {k: torch.cat([b[k], b[k]], dim=0) for k in ("x0", "d0", "ctrl0", "wind_en", "wind_valid", "nu_kin")}
                    enc_rep = tuple(torch.cat([t, t], dim=0) for t in enc_out)
                    fc_rep = torch.cat([fc4, b["gt_ctrl"]], dim=0)
                    cm_rep = torch.ones(2 * Bn, device=device, dtype=b["x0"].dtype)
                    ba_rep = torch.full((2 * Bn,), 0.25, device=device, dtype=b["x0"].dtype)
                    bt_rep = torch.full((2 * Bn,), 2.0, device=device, dtype=b["x0"].dtype)
                    t_both = model.rollout_a5_stacked(b_rep, fc_rep, cm_rep, ba_rep, bt_rep, 120, enc_rep, ood_gate=1.0)
                    tc4, tcd = t_both[:Bn], t_both[Bn:]
                    gt = b["gt_rel_traj"]
                    val_c4_120 += float(torch.norm(tc4[:, 119, :2] - gt[:, 119, :2], dim=-1).sum())
                    val_cond_120 += float(torch.norm(tcd[:, 119, :2] - gt[:, 119, :2], dim=-1).sum())
                    val_c4_30 += float(torch.norm(tc4[:, 29, :2] - gt[:, 29, :2], dim=-1).sum())
                    val_cond_30 += float(torch.norm(tcd[:, 29, :2] - gt[:, 29, :2], dim=-1).sum())
                    vn += Bn
            val_score = (0.5 * (val_c4_120 + val_cond_120) + 0.5 * (val_c4_30 + val_cond_30)) / max(1, vn)
            if hor == 120 or best_a5_state is None:
                if val_score < best_a5_val or best_a5_state is None:
                    best_a5_val = val_score
                    best_a5_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
            a5_history.append({
                "epoch": ep, "horizon_s": hor,
                "lr": opt_a5.param_groups[0]["lr"],
                "train_loss": tr_loss_acc / max(1, n_samp),
                "val_c4_fde30_m": val_c4_30 / max(1, vn),
                "val_c4_fde120_m": val_c4_120 / max(1, vn),
                "val_cond_fde120_m": val_cond_120 / max(1, vn),
            })
            print(f"  [A5 ep {ep:02d}/{args.a5_epochs} H={hor:3d}] lr={opt_a5.param_groups[0]['lr']:.2e} "
                  f"loss={a5_history[-1]['train_loss']:.4f}, val_30={a5_history[-1]['val_c4_fde30_m']:.1f}m, "
                  f"val_c4_120={a5_history[-1]['val_c4_fde120_m']:.1f}m, "
                  f"val_cond_120={a5_history[-1]['val_cond_fde120_m']:.1f}m", flush=True)

        del gpu_tr, gpu_val
        if torch.cuda.is_available():
            torch.cuda.empty_cache()

        a5_elapsed = time.perf_counter() - t_a5_start
        if best_a5_state is not None:
            model.load_state_dict({k: v.to(device) for k, v in best_a5_state.items()})
        a5_sps = (len(t_train["x0"]) * args.a5_epochs) / max(1e-6, a5_elapsed)
        print(f"A5 finished in {a5_elapsed:.2f}s ({a5_sps:,.1f} traj/s), best val score={best_a5_val:.1f}")

    # ------------------------------------------------------------------
    # Phase B.3: Fit OOD Gate + Train B3 Blender + HetCov Uncertainty
    # ------------------------------------------------------------------
    if args.eval_only and loaded_ckpt is not None and "ood_cfg" in loaded_ckpt:
        ood_cfg = loaded_ckpt["ood_cfg"]
    else:
        ood_cfg = build_ood_bank_and_calibrate(model, t_train, t_cal, t_ood, n_ref=args.ood_ref_n)

    mean_t = np.array(ood_cfg["mean"], dtype=np.float32)
    std_t = np.array(ood_cfg["std"], dtype=np.float32)
    bank_t = np.array(ood_cfg["ref_bank"], dtype=np.float32)

    def add_dk(td: Dict[str, torch.Tensor]) -> Dict[str, torch.Tensor]:
        fn = (td["ood_feats"].numpy() - mean_t) / std_t
        dists = np.linalg.norm(fn[:, None, :] - bank_t[None, :, :], axis=-1)
        dk = np.partition(dists, 4, axis=1)[:, 4].astype(np.float32)
        out = dict(td)
        out["ood_dk"] = torch.from_numpy(dk)
        return out

    t_train = add_dk(t_train)
    t_val = add_dk(t_val)
    t_cal = add_dk(t_cal)
    t_test = add_dk(t_test)
    t_ood = add_dk(t_ood)

    if not args.eval_only or args.retrain_het_only:
        tr_cand = predict_all_candidates(model, t_train, device, batch_size=args.batch_size, ood_cfg=ood_cfg)
        va_cand = predict_all_candidates(model, t_val, device, batch_size=args.batch_size, ood_cfg=ood_cfg)

        b3_in_keys = ["x0", "ctrl0", "backtest_err", "ar0_abs", "ood_dk", "wind_valid", "ood_feats", "hist_seq",
                      "base_cv", "base_ctrv", "base_cacc", "base_t3_causal", "gt_rel_traj"]
        t_train["a5_relax"] = torch.from_numpy(tr_cand["n3_a5_relax"])
        t_train["a5_c4"] = torch.from_numpy(tr_cand["n3_c4_a5"])
        t_train["fc4"] = torch.from_numpy(tr_cand["fc4"])
        t_val["a5_relax"] = torch.from_numpy(va_cand["n3_a5_relax"])
        t_val["a5_c4"] = torch.from_numpy(va_cand["n3_c4_a5"])
        t_val["fc4"] = torch.from_numpy(va_cand["fc4"])

        b3_keys = b3_in_keys + ["a5_relax", "a5_c4", "fc4"]
        b3_tr_loader = make_loader(t_train, b3_keys, batch_size=args.batch_size, shuffle=True)
        b3_val_loader = make_loader(t_val, b3_keys, batch_size=args.batch_size, shuffle=False)
        if not args.retrain_het_only:
            opt_b3 = torch.optim.AdamW(list(model.b3.parameters()) + list(model.het.parameters()), lr=2.5e-3, weight_decay=1e-4)
        else:
            # Fine-tune HetCov alone cleanly using frozen B3 trajectory predictions
            for p in model.het.parameters():
                p.requires_grad_(True)
            opt_b3 = torch.optim.AdamW(list(model.het.parameters()), lr=4.0e-3, weight_decay=1e-4)
        sched_b3 = build_warmup_cosine_scheduler(opt_b3, total_steps=args.b3_epochs * len(b3_tr_loader), warmup_frac=0.08)

        best_b3_val = 1e9
        best_b3_state = None
        best_het_val = 1e9
        best_het_state = None
        w_h_b3 = (1.0 + 0.8 * torch.exp(-torch.arange(120, device=device, dtype=torch.float32) / 30.0)).unsqueeze(0)

        for ep in range(1, args.b3_epochs + 1):
            model.b3.eval() if args.retrain_het_only else model.b3.train()
            model.het.train()
            for tup in b3_tr_loader:
                b = {k: v.to(device) for k, v in zip(b3_keys, tup)}
                opt_b3.zero_grad(set_to_none=True)
                gf = compute_b3_features_torch(b, d0_ref=float(ood_cfg["d0"]))
                if args.retrain_het_only:
                    with torch.no_grad():
                        w = model.b3(gf)
                        blended = blend_b3_batch(
                            (b["base_cv"], b["base_ctrv"], b["base_cacc"], b["base_t3_causal"], b["a5_relax"], b["a5_c4"]),
                            w,
                        )
                    l_b3 = torch.tensor(0.0, device=device)
                else:
                    w = model.b3(gf)
                    blended = blend_b3_batch(
                        (b["base_cv"], b["base_ctrv"], b["base_cacc"], b["base_t3_causal"], b["a5_relax"], b["a5_c4"]),
                        w,
                    )
                gt = b["gt_rel_traj"]
                if not args.retrain_het_only:
                    d_en = torch.norm(blended[:, :, :2] - gt[:, :, :2] + 1e-6, dim=-1)
                    l_b3 = ((d_en / 20.0) * w_h_b3).mean() + (1.0 - torch.cos(blended[:, :, 2] - gt[:, :, 2])).mean()

                hf = compute_het_features_torch(b, b["fc4"])
                cov = model.het(hf, blended[:, :, 2].detach())
                diff = gt[:, :, :2] - blended[:, :, :2].detach()
                cee = torch.clamp(cov[:, :, 0], min=0.25)
                cnn = torch.clamp(cov[:, :, 3], min=0.25)
                cen = cov[:, :, 1]
                det = torch.clamp(cee * cnn - cen * cen, min=0.05)
                quad = (cnn * diff[:, :, 0] ** 2 - 2.0 * cen * diff[:, :, 0] * diff[:, :, 1] + cee * diff[:, :, 1] ** 2) / det
                # Unclamped heteroscedastic Gaussian NLL so large errors properly drive predicted sigma upward
                l_het = 0.5 * (torch.log(det) + quad).mean()

                loss = l_het if args.retrain_het_only else (l_b3 + 0.12 * l_het)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(list(model.het.parameters()) if args.retrain_het_only else (list(model.b3.parameters()) + list(model.het.parameters())), 2.0)
                opt_b3.step()
                sched_b3.step()

            model.b3.eval()
            model.het.eval()
            vb3, vhet, vn = 0.0, 0.0, 0
            with torch.no_grad():
                for tup in b3_val_loader:
                    b = {k: v.to(device) for k, v in zip(b3_keys, tup)}
                    gf = compute_b3_features_torch(b, d0_ref=float(ood_cfg["d0"]))
                    bl = blend_b3_batch((b["base_cv"], b["base_ctrv"], b["base_cacc"], b["base_t3_causal"], b["a5_relax"], b["a5_c4"]), model.b3(gf))
                    gt = b["gt_rel_traj"]
                    d_en = torch.norm(bl[:, :, :2] - gt[:, :, :2] + 1e-6, dim=-1)
                    vb3 += float((d_en.mean(dim=-1)).sum())
                    cov = model.het(compute_het_features_torch(b, b["fc4"]), bl[:, :, 2])
                    diff = gt[:, :, :2] - bl[:, :, :2]
                    cee = torch.clamp(cov[:, :, 0], min=0.25)
                    cnn = torch.clamp(cov[:, :, 3], min=0.25)
                    cen = cov[:, :, 1]
                    det = torch.clamp(cee * cnn - cen * cen, min=0.05)
                    quad = (cnn * diff[:, :, 0] ** 2 - 2.0 * cen * diff[:, :, 0] * diff[:, :, 1] + cee * diff[:, :, 1] ** 2) / det
                    vhet += float((0.5 * (torch.log(det) + quad).mean(dim=-1)).sum())
                    vn += len(gt)
            if not args.retrain_het_only and (vb3 / max(1, vn)) < best_b3_val:
                best_b3_val = vb3 / max(1, vn)
                best_b3_state = {k: v.detach().cpu().clone() for k, v in model.b3.state_dict().items()}
            if (vhet / max(1, vn)) < best_het_val:
                best_het_val = vhet / max(1, vn)
                best_het_state = {k: v.detach().cpu().clone() for k, v in model.het.state_dict().items()}
        if best_b3_state is not None and not args.retrain_het_only:
            model.b3.load_state_dict({k: v.to(device) for k, v in best_b3_state.items()})
        if best_het_state is not None:
            model.het.load_state_dict({k: v.to(device) for k, v in best_het_state.items()})
        print(f"B3+HetCov finished ({args.b3_epochs} epochs): val_ade={vb3 / max(1, vn):.2f}m, best val_nll={best_het_val:.3f}")

    # Evaluate Calibration conformal P3 scaling on t_cal & full metrics on val + test + ood
    model.eval()
    cal_cand = predict_all_candidates(model, t_cal, device, batch_size=args.batch_size, ood_cfg=ood_cfg)
    val_cand = predict_all_candidates(model, t_val, device, batch_size=args.batch_size, ood_cfg=ood_cfg)
    test_cand = predict_all_candidates(model, t_test, device, batch_size=args.batch_size, ood_cfg=ood_cfg) if args.eval_test else None
    ood_cand = predict_all_candidates(model, t_ood, device, batch_size=args.batch_size, ood_cfg=ood_cfg) if args.eval_test else None

    # Calibrate p3_q_base strictly on t_cal for 90% radial ellipse coverage at 15..120s
    if args.eval_only and not args.recal_q and loaded_ckpt is not None and "q_p3_cal" in loaded_ckpt:
        q_p3_cal = float(loaded_ckpt["q_p3_cal"])
    else:
        cal_diff = t_cal["gt_rel_traj"].numpy()[:, :, :2] - cal_cand["n3_causal_b3"][:, :, :2]
        cov_c = cal_cand["het_var_xy"]
        det_c = np.maximum(0.05, cov_c[:, :, 0] * cov_c[:, :, 3] - cov_c[:, :, 1] ** 2)
        mahal_r = np.sqrt(np.maximum(0.0, (
            cov_c[:, :, 3] * cal_diff[:, :, 0] ** 2 -
            2.0 * cov_c[:, :, 1] * cal_diff[:, :, 0] * cal_diff[:, :, 1] +
            cov_c[:, :, 0] * cal_diff[:, :, 1] ** 2
        ) / det_c))
        w_h = np.array([1.0 + 0.015 * i for i in range(120)], dtype=np.float32)
        q_p3_cal = float(np.clip(np.percentile(mahal_r / w_h[None, :], 90.0), 0.85, 8.0))
    w_h = np.array([1.0 + 0.015 * i for i in range(120)], dtype=np.float32)

    def build_eval_report(td: Dict[str, torch.Tensor], cand: Dict[str, np.ndarray]) -> Dict[str, object]:
        gt = td["gt_rel_traj"].numpy()
        man = td["maneuver_id"].numpy()
        calm = td["is_calm_nominal"].numpy()
        x0_np = td["x0"].numpy()
        x0t_np = td["x0_truth"].numpy()
        tbl = {
            "CV": trajectory_metrics(td["base_cv"].numpy(), gt, man, calm, x0_np, x0t_np),
            "CTRV": trajectory_metrics(td["base_ctrv"].numpy(), gt, man, calm, x0_np, x0t_np),
            "Public_T3_Causal": trajectory_metrics(td["base_t3_causal"].numpy(), gt, man, calm, x0_np, x0t_np),
            "Open_Baseline_PH_B3": trajectory_metrics(td["base_open_b3"].numpy(), gt, man, calm, x0_np, x0t_np),
            f"{args.model_name}_Causal_A5_C4": trajectory_metrics(cand["n3_c4_a5"], gt, man, calm, x0_np, x0t_np),
            f"{args.model_name}_Causal_B3": trajectory_metrics(cand["n3_causal_b3"], gt, man, calm, x0_np, x0t_np),
            "Public_T3_Operational": trajectory_metrics(td["base_t3_cond"].numpy(), gt, man, calm, x0_np, x0t_np),
            f"{args.model_name}_Operational_A5": trajectory_metrics(cand["n3_cond_a5"], gt, man, calm, x0_np, x0t_np),
        }

        b0 = {k: td[k][:min(128, len(gt))].to(device) for k in a5_keys}
        bm = mirror_a5_batch(b0)
        with torch.no_grad():
            fc_o, _ = model.c4(b0["hist_seq"], b0["ctrl0"])
            fc_m, _ = model.c4(bm["hist_seq"], bm["ctrl0"])
            eo = model.enc(b0["ms_fast"], b0["ms_maneuver"], b0["ms_momentum"], b0["ms_persistent"], b0["ms_avail"], b0["ctrl0"], b0["x0"][:, 5])
            em = model.enc(bm["ms_fast"], bm["ms_maneuver"], bm["ms_momentum"], bm["ms_persistent"], bm["ms_avail"], bm["ctrl0"], bm["x0"][:, 5])
            ro = model.res(b0["x0"][:, 3:6], b0["x0"][:, 2], b0["ctrl0"], b0["d0"], b0["wind_en"], b0["wind_valid"], 0.3, eo[0], 1.0)
            rm = model.res(bm["x0"][:, 3:6], bm["x0"][:, 2], bm["ctrl0"], bm["d0"], bm["wind_en"], bm["wind_valid"], 0.3, em[0], 1.0)
            sym_az_err = float(wrap_pi_torch(fc_o[:, :, 2] + fc_m[:, :, 3]).abs().mean())
            sym_yaw_err = float((ro[:, 2] + rm[:, 2]).abs().mean())

            b_nowind = dict(b0)
            b_nowind["wind_valid"] = torch.zeros_like(b0["wind_valid"])
            b_nowind["wind_en"] = torch.ones_like(b0["wind_en"]) * 20.0
            r_nw = model.res(b_nowind["x0"][:, 3:6], b_nowind["x0"][:, 2], b_nowind["ctrl0"], b_nowind["d0"], b_nowind["wind_en"], b_nowind["wind_valid"], 0.3, eo[0], 1.0)
            b_nw2 = dict(b_nowind)
            b_nw2["wind_en"] = torch.zeros_like(b0["wind_en"])
            r_nw2 = model.res(b_nw2["x0"][:, 3:6], b_nw2["x0"][:, 2], b_nw2["ctrl0"], b_nw2["d0"], b_nw2["wind_en"], b_nw2["wind_valid"], 0.3, eo[0], 1.0)
            wind_mask_leak = float((r_nw - r_nw2).abs().max())

        dk_arr = td["ood_dk"].numpy()
        og_arr = cand["ood_gate"]
        d_diff = gt[:, :, :2] - cand["n3_causal_b3"][:, :, :2]
        c_xy = cand["het_var_xy"]
        dt_c = np.maximum(0.05, c_xy[:, :, 0] * c_xy[:, :, 3] - c_xy[:, :, 1] ** 2)
        mr = np.sqrt(np.maximum(0.0, (
            c_xy[:, :, 3] * d_diff[:, :, 0] ** 2 -
            2.0 * c_xy[:, :, 1] * d_diff[:, :, 0] * d_diff[:, :, 1] +
            c_xy[:, :, 0] * d_diff[:, :, 1] ** 2
        ) / dt_c))
        cov90 = float(np.mean(mr <= (q_p3_cal * w_h[None, :])))

        # Stress slices: cold-start (<60s), GNSS outage, calm nominal OOD gate
        cs_m = td["hist_len_s"].numpy() < 60.0
        gn_m = td["gnss_outage_flag"].numpy() > 0
        cm_m = calm > 0.5
        slice_diag = {
            "cold_start_ade120_m": float(np.mean(np.linalg.norm(cand["n3_causal_b3"][cs_m, :, :2] - gt[cs_m, :, :2], axis=-1))) if np.any(cs_m) else 0.0,
            "cold_start_t3_ade120_m": float(np.mean(np.linalg.norm(td["base_t3_causal"].numpy()[cs_m, :, :2] - gt[cs_m, :, :2], axis=-1))) if np.any(cs_m) else 0.0,
            "gnss_outage_ade120_m": float(np.mean(np.linalg.norm(cand["n3_causal_b3"][gn_m, :, :2] - gt[gn_m, :, :2], axis=-1))) if np.any(gn_m) else 0.0,
            "gnss_outage_t3_ade120_m": float(np.mean(np.linalg.norm(td["base_t3_causal"].numpy()[gn_m, :, :2] - gt[gn_m, :, :2], axis=-1))) if np.any(gn_m) else 0.0,
            "calm_nominal_ood_gate_min": float(np.min(og_arr[cm_m])) if np.any(cm_m) else 1.0,
            "calm_nominal_ood_gate_mean": float(np.mean(og_arr[cm_m])) if np.any(cm_m) else 1.0,
        }
        return {
            "models": tbl,
            "slices": slice_diag,
            "diagnostics": {
                "c4_mirror_az_err_rad": sym_az_err,
                "a5_mirror_yaw_nm": sym_yaw_err,
                "wind_valid0_leak_max": wind_mask_leak,
                "ood_dk_mean": float(np.mean(dk_arr)),
                "ood_gate_mean": float(np.mean(og_arr)),
                "ood_abstain_frac": float(np.mean(dk_arr > float(ood_cfg["abstain_d"]))),
                "p3_cov90_actual": cov90,
            },
        }

    eval_val_rep = build_eval_report(t_val, val_cand)
    eval_cal_rep = build_eval_report(t_cal, cal_cand)
    eval_test_rep = build_eval_report(t_test, test_cand) if (args.eval_test and test_cand is not None) else None
    eval_ood_rep = build_eval_report(t_ood, ood_cand) if (args.eval_test and ood_cand is not None) else None

    if args.eval_test and args.eval_pilot_ckpt and pathlib.Path(args.eval_pilot_ckpt).exists():
        p_ck = torch.load(args.eval_pilot_ckpt, map_location=device, weights_only=False)
        p_model = N3SystemModel().to(device)
        p_model.load_state_dict(p_ck["model_state"])
        p_ood = p_ck["ood_cfg"]
        pm_t = np.array(p_ood["mean"], dtype=np.float32)
        ps_t = np.array(p_ood["std"], dtype=np.float32)
        pb_t = np.array(p_ood["ref_bank"], dtype=np.float32)

        def eval_pilot_split(td: Dict[str, torch.Tensor], rep_target: Dict[str, object]) -> None:
            fn = (td["ood_feats"].numpy() - pm_t) / ps_t
            dk = np.partition(np.linalg.norm(fn[:, None, :] - pb_t[None, :, :], axis=-1), 4, axis=1)[:, 4].astype(np.float32)
            td_p = dict(td)
            td_p["ood_dk"] = torch.from_numpy(dk)
            pc = predict_all_candidates(p_model, td_p, device, batch_size=args.batch_size, ood_cfg=p_ood)
            gt = td["gt_rel_traj"].numpy()
            man = td["maneuver_id"].numpy()
            calm = td["is_calm_nominal"].numpy()
            x0_np = td["x0"].numpy()
            x0t_np = td["x0_truth"].numpy()
            models_dict = rep_target["models"]  # type: ignore[index]
            models_dict["GRIFFITH_Pilot_Causal_B3"] = trajectory_metrics(pc["n3_causal_b3"], gt, man, calm, x0_np, x0t_np)
            models_dict["GRIFFITH_Pilot_Operational_A5"] = trajectory_metrics(pc["n3_cond_a5"], gt, man, calm, x0_np, x0t_np)

        if eval_test_rep is not None:
            eval_pilot_split(t_test, eval_test_rep)
        if eval_ood_rep is not None:
            eval_pilot_split(t_ood, eval_ood_rep)

    # Export NRTW0001 + matching runtime config + manifest JSON
    nrtw_name = "nereus_griffith.nrtw" if is_griffith else "nereus_n3_open.nrtw"
    cfg_name = "griffith_runtime_config.json" if is_griffith else "n3_runtime_config.json"
    rep_name = "griffith_training_report.json" if is_griffith else "training_report.json"
    ckpt_name = "griffith_checkpoint.pt" if is_griffith else "n3_checkpoint.pt"

    nrtw_path = out_dir / nrtw_name
    if not args.eval_only or args.retrain_het_only or not nrtw_path.exists():
        tensors = extract_tensors_for_nrtw(model, include_c4=True, include_zero_e4=True)
        nrtw_sha = write_nrtw_file(nrtw_path, tensors)
        tensor_cnt = len(tensors)
    else:
        nrtw_sha = hashlib.sha256(nrtw_path.read_bytes()).hexdigest()
        tensor_cnt = len(extract_tensors_for_nrtw(model, include_c4=True, include_zero_e4=True))

    with torch.no_grad():
        dg_out = [round(float(x), 5) for x in model.d0_gate_logits.cpu().tolist()]
        ld_out = [round(float(x), 5) for x in torch.clamp(model.log_dtau_scale, -1.8, 0.8).cpu().tolist()]

    rt_cfg = {
        "model_family": args.model_name,
        "model_version": "1.0.0",
        "bundle": nrtw_name,
        "bundle_sha256": nrtw_sha,
        "tensor_count": tensor_cnt,
        "dynamics_open": {
            **DEFAULT_OPEN_VESSEL,
            "ahead_thrust_polynomial": [],
            "propulsion": "twin_azimuth",
            "wind_is_apparent": False,
        },
        "best_theta": [0.0] * 25,
        "a5_open": {
            "hydro_theta_25": [0.0] * 25,
            "d0_gate_logits": dg_out,
            "log_dtau_scale": ld_out,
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
            "ood_gate": {k: v for k, v in ood_cfg.items() if k != "diag"},
        },
        "phase_g": {
            "cleaveland_w_h_120": [round(float(1.0 + 0.015 * i), 4) for i in range(120)],
            "p3_target90_robust": {
                "q_base": round(q_p3_cal, 4),
                "ood_slope": 0.45,
                "bt_slope": 0.45,
                "max_mult": 2.0,
                "ref_backtest_err": 2.5,
                "abstain_dk_ratio": float(ood_cfg["abstain_d"] / max(1e-6, float(ood_cfg["d0"]))),
            },
            "reachable_bounds": {
                "u_max": 12.0, "a_max": 0.25, "drift_max": 1.5, "init_margin": 4.0, "stern_slack": 2.0,
            },
        },
    }
    cfg_path = out_dir / cfg_name
    cfg_text = json.dumps(rt_cfg, indent=2)
    cfg_path.write_text(cfg_text, encoding="utf-8")
    cfg_sha = hashlib.sha256(cfg_text.encode("utf-8")).hexdigest()

    vram_mb = float(torch.cuda.max_memory_allocated() / 1e6) if torch.cuda.is_available() else 0.0
    report = {
        "model_name": args.model_name,
        "mode": "eval_only" if args.eval_only else ("pilot" if args.pilot else "full"),
        "device": str(device),
        "amp_bfloat16": use_amp,
        "param_count": param_cnt,
        "nrtw_bytes": nrtw_path.stat().st_size,
        "nrtw_sha256": nrtw_sha,
        "config_sha256": cfg_sha,
        "peak_gpu_vram_mb": vram_mb,
        "throughput": {
            "c4_train_windows": len(t_train["x0"]),
            "c4_epochs": args.c4_epochs,
            "c4_batch_size": args.batch_size,
            "c4_elapsed_s": round(c4_elapsed, 3),
            "c4_samples_per_s": round(c4_sps, 1),
            "a5_epochs": args.a5_epochs,
            "a5_batch_size": args.a5_batch_size,
            "a5_elapsed_s": round(a5_elapsed, 3),
            "a5_trajs_per_s": round(a5_sps, 1),
            "b3_epochs": args.b3_epochs,
        },
        "learned_scalars": {"d0_gate_logits": dg_out, "log_dtau_scale": ld_out, "q_base_cal": q_p3_cal},
        "ood_calibration": ood_cfg["diag"],
        "c4_history": c4_history,
        "a5_history": a5_history,
        "eval_val": eval_val_rep,
        "eval_cal": eval_cal_rep,
        "eval_test": eval_test_rep,
        "eval_ood_test": eval_ood_rep,
    }

    rep_path = out_dir / rep_name
    rep_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    manifest = {
        "model_name": args.model_name,
        "version": "1.0.0",
        "training_origin": "100% independent synthetic C++20 maritime SE(2) physics + DO-EKF simulator (tools/training/n3_data_gen.cpp)",
        "zero_proprietary_data": True,
        "bundle": nrtw_name,
        "bundle_sha256": nrtw_sha,
        "runtime_config": cfg_name,
        "config_sha256": cfg_sha,
        "param_count": param_cnt,
        "splits": {
            "train_windows": len(t_train["x0"]),
            "val_windows": len(t_val["x0"]),
            "cal_windows": len(t_cal["x0"]),
            "test_windows": len(t_test["x0"]),
            "ood_test_windows": len(t_ood["x0"]),
        },
        "ood_gate_cal": {k: v for k, v in ood_cfg.items() if k not in ("ref_bank", "diag")},
    }
    (out_dir / "griffith_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    if not args.eval_only or args.recal_q or args.retrain_het_only:
        ckpt_path = out_dir / ckpt_name
        torch.save({
            "model_state": model.state_dict(),
            "ood_cfg": ood_cfg,
            "q_p3_cal": q_p3_cal,
            "args": vars(args),
        }, ckpt_path)

    print(f"\nExported NRTW: {nrtw_path} ({nrtw_path.stat().st_size:,} B, sha={nrtw_sha[:12]})")
    print(f"Peak VRAM: {vram_mb:.1f} MB | Report: {rep_path}")
    print("\n=== VAL SUMMARY ===")
    for name, m in report["eval_val"]["models"].items():
        print(f"  {name:28s}: ADE={m['ade_120_m']:6.1f}m | 15s={m['fde_15s_m']:5.1f} | 30s={m['fde_30s_m']:5.1f} | "
              f"60s={m['fde_60s_m']:6.1f} | 120s={m['fde_120s_m']:6.1f} | P95={m['fde120_p95_m']:6.1f} | "
              f"Hdg={m['hdg_120s_deg']:5.2f}deg | SL={m['straight_drift_120_m']:4.1f}m")
    if eval_test_rep is not None:
        print("\n=== HELD-OUT TEST SUMMARY ===")
        for name, m in eval_test_rep["models"].items():
            print(f"  {name:30s}: ADE={m['ade_120_m']:6.1f}m | 15s={m['fde_15s_m']:5.1f} | 30s={m['fde_30s_m']:5.1f} | "
                  f"60s={m['fde_60s_m']:6.1f} | 120s={m['fde_120s_m']:6.1f} | P95={m['fde120_p95_m']:6.1f} | "
                  f"Hdg={m['hdg_120s_deg']:5.2f}deg | DistSL={m.get('disturbed_sl_xte120_m', 0.0):4.1f}m | "
                  f"CalmXTE={m.get('calm_nominal_xte120_m', 0.0):4.2f}m")
    if eval_ood_rep is not None:
        print("\n=== HELD-OUT OOD_TEST SUMMARY ===")
        for name, m in eval_ood_rep["models"].items():
            print(f"  {name:30s}: ADE={m['ade_120_m']:6.1f}m | 15s={m['fde_15s_m']:5.1f} | 30s={m['fde_30s_m']:5.1f} | "
                  f"60s={m['fde_60s_m']:6.1f} | 120s={m['fde_120s_m']:6.1f} | P95={m['fde120_p95_m']:6.1f} | "
                  f"Hdg={m['hdg_120s_deg']:5.2f}deg")
    return 0


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--model-name", default="GRIFFITH")
    ap.add_argument("--seed", type=int, default=20261209)
    ap.add_argument("--batch-size", type=int, default=512)
    ap.add_argument("--a5-batch-size", type=int, default=1024)
    ap.add_argument("--c4-epochs", type=int, default=40)
    ap.add_argument("--a5-epochs", type=int, default=32)
    ap.add_argument("--b3-epochs", type=int, default=45)
    ap.add_argument("--c4-lr", type=float, default=2.2e-3)
    ap.add_argument("--a5-lr", type=float, default=3.2e-3)
    ap.add_argument("--warmup-frac", type=float, default=0.08)
    ap.add_argument("--ood-ref-n", type=int, default=384)
    ap.add_argument("--pilot", action="store_true")
    ap.add_argument("--eval-test", action="store_true")
    ap.add_argument("--eval-only", action="store_true")
    ap.add_argument("--recal-q", action="store_true")
    ap.add_argument("--retrain-het-only", action="store_true")
    ap.add_argument("--eval-pilot-ckpt", default="")
    ap.add_argument("--bench-only", action="store_true")
    ap.add_argument("--a5-batch-candidates", type=int, nargs="+", default=[512, 1024])
    ap.add_argument("--resume-ckpt", default="")
    ap.add_argument("--cpu", action="store_true")
    return ap.parse_args()


if __name__ == "__main__":
    raise SystemExit(train_and_evaluate(parse_args()))
