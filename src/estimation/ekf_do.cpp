#include "nereus_rt/estimation.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace nereus_rt {
namespace {

bool invert_small(int m, const double A_in[3][3], double A_inv[3][3]) {
    if (m == 1) {
        if (std::abs(A_in[0][0]) < 1e-15) return false;
        A_inv[0][0] = 1.0 / A_in[0][0];
        return true;
    }
    if (m == 2) {
        double det = A_in[0][0] * A_in[1][1] - A_in[0][1] * A_in[1][0];
        if (std::abs(det) < 1e-15) return false;
        double id = 1.0 / det;
        A_inv[0][0] = A_in[1][1] * id;
        A_inv[0][1] = -A_in[0][1] * id;
        A_inv[1][0] = -A_in[1][0] * id;
        A_inv[1][1] = A_in[0][0] * id;
        return true;
    }
    if (m == 3) {
        double a00 = A_in[0][0], a01 = A_in[0][1], a02 = A_in[0][2];
        double a10 = A_in[1][0], a11 = A_in[1][1], a12 = A_in[1][2];
        double a20 = A_in[2][0], a21 = A_in[2][1], a22 = A_in[2][2];
        double c00 = a11 * a22 - a12 * a21;
        double c01 = -(a10 * a22 - a12 * a20);
        double c02 = a10 * a21 - a11 * a20;
        double det = a00 * c00 + a01 * c01 + a02 * c02;
        if (std::abs(det) < 1e-18) return false;
        double id = 1.0 / det;
        A_inv[0][0] = c00 * id;
        A_inv[0][1] = -(a01 * a22 - a02 * a21) * id;
        A_inv[0][2] = (a01 * a12 - a02 * a11) * id;
        A_inv[1][0] = c01 * id;
        A_inv[1][1] = (a00 * a22 - a02 * a20) * id;
        A_inv[1][2] = -(a00 * a12 - a02 * a10) * id;
        A_inv[2][0] = c02 * id;
        A_inv[2][1] = -(a00 * a21 - a01 * a20) * id;
        A_inv[2][2] = (a00 * a11 - a01 * a10) * id;
        return true;
    }
    return false;
}

bool channel_fresh(const SensorChannelObservation& obs, double now_s, double ttl_s, size_t dimensions) {
    if (!(obs.present && obs.valid && std::isfinite(obs.acquisition_s) && std::isfinite(obs.receipt_s) &&
          obs.acquisition_s <= obs.receipt_s && now_s >= obs.receipt_s &&
          now_s - obs.receipt_s <= ttl_s && now_s - obs.acquisition_s <= ttl_s * 2.0)) {
        return false;
    }
    for (size_t i = 0; i < dimensions; ++i) {
        if (!std::isfinite(obs.value[i]) || !std::isfinite(obs.variance[i]) || obs.variance[i] < 0.0) {
            return false;
        }
    }
    return true;
}

bool is_new_seq(ChannelTracker& ch, double acq_s, uint32_t seq) {
    if (!ch.seen) return true;
    if (acq_s > ch.last_acq_s + 1e-9) return true;
    if (std::abs(acq_s - ch.last_acq_s) <= 1e-9 && seq > ch.last_seq) return true;
    return false;
}

}  // namespace

DisturbanceObserverEKF::DisturbanceObserverEKF(const VesselParams& vp, const DisturbanceConfig& cfg)
    : vessel_(vp), cfg_(cfg), radar_assoc_(16.0, 0.25) {
    scale_[0] = 1.0; scale_[1] = 1.0; scale_[2] = 1.0;
    scale_[3] = 1.0; scale_[4] = 1.0; scale_[5] = 1.0;
    scale_[6] = cfg_.d_max[0];
    scale_[7] = cfg_.d_max[1];
    scale_[8] = cfg_.d_max[2];
    reset();
}

void DisturbanceObserverEKF::reset() {
    initialized_ = false;
    time_s_ = 0.0;
    x_.fill(0.0);
    std::memset(P_scaled_, 0, sizeof(P_scaled_));
    last_ctrl_ = {};
    pend_pos_ = {};
    pend_hdg_ = {};
    pend_rot_ = {};
    pend_bvel_ = {};
    pend_gvel_ = {};
    ch_pos_ = {};
    ch_hdg_ = {};
    ch_rot_ = {};
    ch_bvel_ = {};
    ch_gvel_ = {};
    ch_radar_ = {};
    health_ = {};
    gnss_nis_ewma_ = 2.0;
    last_gnss_accept_s_ = -1e12;
    last_radar_accept_s_ = -1e12;
    last_disagree_eval_s_ = -1e12;
    held_vel_disagreement_mps_ = 0.0;
    held_sensor_disagreement_ = 0;
}

void DisturbanceObserverEKF::enforce_symmetry(double M[kDim][kDim]) const {
    for (int i = 0; i < kDim; ++i) {
        if (!std::isfinite(M[i][i]) || M[i][i] < 1e-12) M[i][i] = 1e-12;
        for (int j = i + 1; j < kDim; ++j) {
            double v = 0.5 * (M[i][j] + M[j][i]);
            if (!std::isfinite(v)) v = 0.0;
            M[i][j] = v;
            M[j][i] = v;
        }
    }
}

void DisturbanceObserverEKF::initialize(const State9& x0, const double P0[kDim][kDim], double time_s) {
    x_ = x0;
    x_[2] = wrap_pi(x_[2]);
    for (int i = 0; i < kDim; ++i) {
        for (int j = 0; j < kDim; ++j) {
            P_scaled_[i][j] = P0[i][j] / (scale_[i] * scale_[j]);
        }
    }
    enforce_symmetry(P_scaled_);
    time_s_ = time_s;
    initialized_ = true;
}

void DisturbanceObserverEKF::get_covariance(double P_out[kDim][kDim]) const {
    for (int i = 0; i < kDim; ++i)
        for (int j = 0; j < kDim; ++j)
            P_out[i][j] = P_scaled_[i][j] * (scale_[i] * scale_[j]);
}

void DisturbanceObserverEKF::step_augmented(const double x_in[kDim], const Control4& ctrl, double dt, double x_out[kDim]) const {
    Vec3 d{
        clamp_val(x_in[6], -cfg_.d_max[0], cfg_.d_max[0]),
        clamp_val(x_in[7], -cfg_.d_max[1], cfg_.d_max[1]),
        clamp_val(x_in[8], -cfg_.d_max[2], cfg_.d_max[2]),
    };
    State6 x6{x_in[0], x_in[1], x_in[2], x_in[3], x_in[4], x_in[5]};
    State6 x6_n = base_imex_step(vessel_, x6, ctrl, dt, d);
    for (int i = 0; i < 6; ++i) x_out[i] = x6_n[i];
    x_out[2] = wrap_pi(x_out[2]);
    x_out[6] = d[0] * std::exp(-dt / cfg_.tau_filter_s[0]);
    x_out[7] = d[1] * std::exp(-dt / cfg_.tau_filter_s[1]);
    x_out[8] = d[2] * std::exp(-dt / cfg_.tau_filter_s[2]);
}

void DisturbanceObserverEKF::propagate(double target_time_s, const Control4& ctrl) {
    if (!initialized_ || target_time_s < time_s_) return;
    double total_dt = target_time_s - time_s_;
    if (total_dt <= 1e-12) {
        time_s_ = target_time_s;
        return;
    }
    if (total_dt > 60.0) total_dt = 60.0;

    double x_cur[kDim];
    for (int i = 0; i < kDim; ++i) x_cur[i] = x_[i];

    // Linearization anchor in dimensionless coordinates
    double x_lin_s[kDim];
    for (int i = 0; i < kDim; ++i) x_lin_s[i] = x_[i] / scale_[i];

    double t = 0.0;
    while (t < total_dt - 1e-12) {
        double dt = std::min(cfg_.step_s, total_dt - t);
        double x_next[kDim];
        step_augmented(x_cur, ctrl, dt, x_next);
        std::memcpy(x_cur, x_next, sizeof(x_cur));
        t += dt;
    }

    // Dimensionless scaled Jacobian F_s via central finite difference over up to 1s sub-blocks
    double rem = total_dt;
    while (rem > 1e-12) {
        double dt_jac = std::min(1.0, rem);
        double F_s[kDim][kDim]{};
        const double eps = 1e-5;
        for (int col = 0; col < kDim; ++col) {
            double xp[kDim], xm[kDim];
            double x_p_phys[kDim], x_m_phys[kDim];
            for (int r = 0; r < kDim; ++r) {
                double delta = (r == col) ? eps : 0.0;
                x_p_phys[r] = (x_lin_s[r] + delta) * scale_[r];
                x_m_phys[r] = (x_lin_s[r] - delta) * scale_[r];
            }
            step_augmented(x_p_phys, ctrl, dt_jac, xp);
            step_augmented(x_m_phys, ctrl, dt_jac, xm);
            for (int r = 0; r < kDim; ++r) {
                double diff = (r == 2) ? wrap_pi(xp[r] - xm[r]) : (xp[r] - xm[r]);
                F_s[r][col] = (diff / scale_[r]) / (2.0 * eps);
            }
        }

        // FP = F_s * P_scaled_
        double FP[kDim][kDim]{};
        for (int i = 0; i < kDim; ++i)
            for (int j = 0; j < kDim; ++j)
                for (int k = 0; k < kDim; ++k)
                    FP[i][j] += F_s[i][k] * P_scaled_[k][j];

        // P_new = FP * F_s^T + Q_scaled * dt_jac
        double q_diag[kDim] = {
            1e-4, 1e-4, 1e-7,
            (cfg_.q_velocity[0] * cfg_.q_velocity[0]),
            (cfg_.q_velocity[1] * cfg_.q_velocity[1]),
            (cfg_.q_velocity[2] * cfg_.q_velocity[2]),
            (cfg_.q_disturbance[0] * cfg_.q_disturbance[0]) / (scale_[6] * scale_[6]),
            (cfg_.q_disturbance[1] * cfg_.q_disturbance[1]) / (scale_[7] * scale_[7]),
            (cfg_.q_disturbance[2] * cfg_.q_disturbance[2]) / (scale_[8] * scale_[8]),
        };
        for (int i = 0; i < kDim; ++i) {
            for (int j = 0; j < kDim; ++j) {
                double s = (i == j) ? q_diag[i] * dt_jac : 0.0;
                for (int k = 0; k < kDim; ++k) s += FP[i][k] * F_s[j][k];
                P_scaled_[i][j] = s;
            }
        }
        enforce_symmetry(P_scaled_);
        rem -= dt_jac;
    }

    for (int i = 0; i < kDim; ++i) x_[i] = x_cur[i];
    time_s_ = target_time_s;
}

bool DisturbanceObserverEKF::try_bootstrap(double now_s) {
    bool has_pos = channel_fresh(pend_pos_, now_s, cfg_.ttl_s, 2);
    bool has_hdg = channel_fresh(pend_hdg_, now_s, cfg_.ttl_s, 1);
    bool has_bv = channel_fresh(pend_bvel_, now_s, cfg_.ttl_s, 2);
    bool has_gv = channel_fresh(pend_gvel_, now_s, cfg_.ttl_s, 2);
    if (!has_pos || !has_hdg || (!has_bv && !has_gv)) return false;

    double psi = pend_hdg_.value[0];
    double u = 0.0, v = 0.0;
    if (has_bv) {
        u = pend_bvel_.value[0];
        v = pend_bvel_.value[1];
    } else {
        auto vb = earth_to_body_vel({pend_gvel_.value[0], pend_gvel_.value[1]}, psi);
        u = vb[0];
        v = vb[1];
    }
    const bool has_rot = channel_fresh(pend_rot_, now_s, cfg_.ttl_s, 1);
    double r = has_rot ? pend_rot_.value[0] : 0.0;
    auto off = body_to_earth_vel({vessel_.sensor_forward, vessel_.sensor_starboard}, psi);
    State9 x0{
        pend_pos_.value[0] - off[0],
        pend_pos_.value[1] - off[1],
        wrap_pi(psi),
        u, v, r, 0.0, 0.0, 0.0
    };
    double P0[kDim][kDim]{};
    P0[0][0] = std::max(1.0, pend_pos_.variance[0]);
    P0[1][1] = std::max(1.0, pend_pos_.variance[1]);
    P0[2][2] = 0.02 * 0.02;
    P0[3][3] = 0.25 * 0.25;
    P0[4][4] = 0.25 * 0.25;
    P0[5][5] = 0.02 * 0.02;
    // Position variance scaled reasonably; DO initial variance matched to physical ocean loads
    P0[6][6] = std::pow(1.2e4, 2);
    P0[7][7] = std::pow(2.4e4, 2);
    P0[8][8] = std::pow(7.5e4, 2);
    initialize(x0, P0, now_s);
    last_gnss_accept_s_ = now_s;
    ch_pos_.seen = true; ch_pos_.last_acq_s = pend_pos_.acquisition_s; ch_pos_.last_seq = pend_pos_.sequence;
    ch_hdg_.seen = true; ch_hdg_.last_acq_s = pend_hdg_.acquisition_s; ch_hdg_.last_seq = pend_hdg_.sequence;
    if (has_bv) { ch_bvel_.seen = true; ch_bvel_.last_acq_s = pend_bvel_.acquisition_s; ch_bvel_.last_seq = pend_bvel_.sequence; }
    if (has_gv) { ch_gvel_.seen = true; ch_gvel_.last_acq_s = pend_gvel_.acquisition_s; ch_gvel_.last_seq = pend_gvel_.sequence; }
    if (has_rot) {
        ch_rot_.seen = true; ch_rot_.last_acq_s = pend_rot_.acquisition_s; ch_rot_.last_seq = pend_rot_.sequence;
    }
    return true;
}

bool DisturbanceObserverEKF::kalman_update(
    ChannelTracker& ch,
    int meas_dim,
    const double H[3][kDim],
    const double innov[3],
    const double R_diag[3],
    double chi2_gate,
    double acq_s,
    double receipt_s,
    const double raw_val[3],
    bool allow_recovery
) {
    (void)receipt_s;
    // Reliability-weighted R inflation when channel reliability degrades
    double rel_weight = std::max(0.05, ch.reliability);
    double H_s[3][kDim]{};
    for (int i = 0; i < meas_dim; ++i)
        for (int j = 0; j < kDim; ++j)
            H_s[i][j] = H[i][j] * scale_[j];

    double HP[3][kDim]{};
    for (int i = 0; i < meas_dim; ++i)
        for (int j = 0; j < kDim; ++j)
            for (int k = 0; k < kDim; ++k)
                HP[i][j] += H_s[i][k] * P_scaled_[k][j];

    double S[3][3]{};
    for (int i = 0; i < meas_dim; ++i) {
        for (int j = 0; j < meas_dim; ++j) {
            double v = (i == j) ? (R_diag[i] / rel_weight) : 0.0;
            for (int k = 0; k < kDim; ++k) v += HP[i][k] * H_s[j][k];
            S[i][j] = v;
        }
    }
    double S_inv[3][3]{};
    if (!invert_small(meas_dim, S, S_inv)) return false;

    double nis = 0.0;
    for (int i = 0; i < meas_dim; ++i)
        for (int j = 0; j < meas_dim; ++j)
            nis += innov[i] * S_inv[i][j] * innov[j];
    ch.last_nis = nis;

    if (&ch == &ch_pos_ || &ch == &ch_gvel_) {
        double dof = static_cast<double>(std::max(1, meas_dim));
        double nis_norm = std::min((nis / dof) * 2.0, 60.0);
        gnss_nis_ewma_ = 0.70 * gnss_nis_ewma_ + 0.30 * nis_norm;
    }

    if (nis > chi2_gate) {
        if (ch.consecutive_rejects < 3) {
            int idx = ch.consecutive_rejects;
            for (int c = 0; c < meas_dim; ++c) ch.rejected_vals[idx][c] = raw_val[c];
            ch.rejected_acq[idx] = acq_s;
        }
        ++ch.consecutive_rejects;
        ch.reliability = std::max(0.05, ch.reliability * 0.55);

        bool recover = false;
        if (allow_recovery && !health_.sensor_disagreement && ch.consecutive_rejects >= 3) {
            // Require 3 locally coherent rejected fixes AND agreement with log/gyro before regime reset
            double dt01 = ch.rejected_acq[1] - ch.rejected_acq[0];
            double dt12 = acq_s - ch.rejected_acq[1];
            if (dt01 > 0.0 && dt12 > 0.0 && dt01 < 5.0 && dt12 < 5.0) {
                double jump2 = 0.0;
                for (int c = 0; c < meas_dim; ++c) {
                    double dv = raw_val[c] - ch.rejected_vals[1][c];
                    jump2 += dv * dv;
                }
                if (jump2 < 2500.0) {
                    recover = true;
                    // Reset reliability for clean convergence so EKF does not chatter at 5% gain
                    ch.reliability = 0.70;
                    rel_weight = 0.70;
                    if (meas_dim >= 2 && (&ch == &ch_pos_)) {
                        P_scaled_[0][0] = std::max(P_scaled_[0][0], 16.0);
                        P_scaled_[1][1] = std::max(P_scaled_[1][1], 16.0);
                        for (int r = 0; r < kDim; ++r) {
                            P_scaled_[r][0] = (r == 0) ? P_scaled_[0][0] : 0.0;
                            P_scaled_[0][r] = (r == 0) ? P_scaled_[0][0] : 0.0;
                            P_scaled_[r][1] = (r == 1) ? P_scaled_[1][1] : 0.0;
                            P_scaled_[1][r] = (r == 1) ? P_scaled_[1][1] : 0.0;
                        }
                        // Recompute S, S_inv, HP for this recovery gain cleanly
                        for (int i = 0; i < meas_dim; ++i)
                            for (int j = 0; j < kDim; ++j) {
                                double s_hp = 0.0;
                                for (int k = 0; k < kDim; ++k) s_hp += H_s[i][k] * P_scaled_[k][j];
                                HP[i][j] = s_hp;
                            }
                        for (int i = 0; i < meas_dim; ++i)
                            for (int j = 0; j < meas_dim; ++j) {
                                double v = (i == j) ? (R_diag[i] / rel_weight) : 0.0;
                                for (int k = 0; k < kDim; ++k) v += HP[i][k] * H_s[j][k];
                                S[i][j] = v;
                            }
                        if (!invert_small(meas_dim, S, S_inv)) return false;
                    }
                }
            }
        }
        if (!recover) return false;
    }

    // Accepted update: K_s = P_scaled * H_s^T * S^-1  [9 x m]
    double K_s[kDim][3]{};
    for (int i = 0; i < kDim; ++i)
        for (int j = 0; j < meas_dim; ++j)
            for (int k = 0; k < meas_dim; ++k)
                K_s[i][j] += HP[k][i] * S_inv[k][j];

    for (int i = 0; i < kDim; ++i) {
        double dx_s = 0.0;
        for (int j = 0; j < meas_dim; ++j) dx_s += K_s[i][j] * innov[j];
        x_[i] += dx_s * scale_[i];
    }
    x_[2] = wrap_pi(x_[2]);
    for (int d = 0; d < 3; ++d) x_[6 + d] = clamp_val(x_[6 + d], -cfg_.d_max[d], cfg_.d_max[d]);

    // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T
    double IKH[kDim][kDim]{};
    for (int i = 0; i < kDim; ++i) {
        for (int j = 0; j < kDim; ++j) {
            double kh = 0.0;
            for (int k = 0; k < meas_dim; ++k) kh += K_s[i][k] * H_s[k][j];
            IKH[i][j] = ((i == j) ? 1.0 : 0.0) - kh;
        }
    }
    double tmp[kDim][kDim]{};
    for (int i = 0; i < kDim; ++i)
        for (int j = 0; j < kDim; ++j)
            for (int k = 0; k < kDim; ++k)
                tmp[i][j] += IKH[i][k] * P_scaled_[k][j];

    for (int i = 0; i < kDim; ++i) {
        for (int j = 0; j < kDim; ++j) {
            double v = 0.0;
            for (int k = 0; k < kDim; ++k) v += tmp[i][k] * IKH[j][k];
            for (int k = 0; k < meas_dim; ++k) v += K_s[i][k] * (R_diag[k] / rel_weight) * K_s[j][k];
            P_scaled_[i][j] = v;
        }
    }
    enforce_symmetry(P_scaled_);

    ch.consecutive_rejects = 0;
    ch.reliability = std::min(1.0, 0.75 * ch.reliability + 0.25);
    ch.stale = false;
    return true;
}

bool DisturbanceObserverEKF::observe_position(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s) {
    if (!channel_fresh(obs, receipt_now_s, cfg_.ttl_s, 2)) { ch_pos_.stale = true; return false; }
    if (!is_new_seq(ch_pos_, obs.acquisition_s, obs.sequence)) return false;
    if (!initialized_) { pend_pos_ = obs; return try_bootstrap(receipt_now_s); }
    if (obs.acquisition_s < time_s_) return false;

    propagate(obs.acquisition_s, ctrl);
    ch_pos_.seen = true; ch_pos_.last_acq_s = obs.acquisition_s; ch_pos_.last_seq = obs.sequence;

    double s = std::sin(x_[2]), c = std::cos(x_[2]);
    double pred_e = x_[0] + vessel_.sensor_forward * s + vessel_.sensor_starboard * c;
    double pred_n = x_[1] + vessel_.sensor_forward * c - vessel_.sensor_starboard * s;
    double H[3][kDim]{};
    H[0][0] = 1.0; H[1][1] = 1.0;
    H[0][2] = vessel_.sensor_forward * c - vessel_.sensor_starboard * s;
    H[1][2] = -vessel_.sensor_forward * s - vessel_.sensor_starboard * c;
    double innov[3] = {obs.value[0] - pred_e, obs.value[1] - pred_n, 0.0};
    double R_diag[3] = {std::max(0.04, obs.variance[0]), std::max(0.04, obs.variance[1]), 1.0};
    bool ok = kalman_update(ch_pos_, 2, H, innov, R_diag, 13.8155, obs.acquisition_s, receipt_now_s, obs.value, true);
    if (ok) last_gnss_accept_s_ = obs.acquisition_s;
    else ++health_.gnss_rejected_count;
    return ok;
}

bool DisturbanceObserverEKF::observe_heading(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s) {
    if (!channel_fresh(obs, receipt_now_s, cfg_.ttl_s, 1)) { ch_hdg_.stale = true; return false; }
    if (!is_new_seq(ch_hdg_, obs.acquisition_s, obs.sequence)) return false;
    if (!initialized_) { pend_hdg_ = obs; return try_bootstrap(receipt_now_s); }
    if (obs.acquisition_s < time_s_) return false;

    propagate(obs.acquisition_s, ctrl);
    ch_hdg_.seen = true; ch_hdg_.last_acq_s = obs.acquisition_s; ch_hdg_.last_seq = obs.sequence;
    double H[3][kDim]{};
    H[0][2] = 1.0;
    double innov[3] = {wrap_pi(obs.value[0] - x_[2]), 0.0, 0.0};
    double R_diag[3] = {std::max(1e-6, obs.variance[0]), 1.0, 1.0};
    return kalman_update(ch_hdg_, 1, H, innov, R_diag, 10.8276, obs.acquisition_s, receipt_now_s, obs.value, true);
}

bool DisturbanceObserverEKF::observe_rot(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s) {
    if (!channel_fresh(obs, receipt_now_s, cfg_.ttl_s, 1)) { ch_rot_.stale = true; return false; }
    if (!is_new_seq(ch_rot_, obs.acquisition_s, obs.sequence)) return false;
    if (!initialized_) { pend_rot_ = obs; return try_bootstrap(receipt_now_s); }
    if (obs.acquisition_s < time_s_) return false;

    propagate(obs.acquisition_s, ctrl);
    ch_rot_.seen = true; ch_rot_.last_acq_s = obs.acquisition_s; ch_rot_.last_seq = obs.sequence;
    double H[3][kDim]{};
    H[0][5] = 1.0;
    double innov[3] = {obs.value[0] - x_[5], 0.0, 0.0};
    double R_diag[3] = {std::max(1e-7, obs.variance[0]), 1.0, 1.0};
    return kalman_update(ch_rot_, 1, H, innov, R_diag, 10.8276, obs.acquisition_s, receipt_now_s, obs.value, true);
}

bool DisturbanceObserverEKF::observe_body_velocity(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s) {
    if (!channel_fresh(obs, receipt_now_s, cfg_.ttl_s, 2)) { ch_bvel_.stale = true; return false; }
    if (!is_new_seq(ch_bvel_, obs.acquisition_s, obs.sequence)) return false;
    if (!initialized_) { pend_bvel_ = obs; return try_bootstrap(receipt_now_s); }
    if (obs.acquisition_s < time_s_) return false;

    propagate(obs.acquisition_s, ctrl);
    ch_bvel_.seen = true; ch_bvel_.last_acq_s = obs.acquisition_s; ch_bvel_.last_seq = obs.sequence;
    double H[3][kDim]{};
    H[0][3] = 1.0; H[1][4] = 1.0;
    double innov[3] = {obs.value[0] - x_[3], obs.value[1] - x_[4], 0.0};
    double R_diag[3] = {std::max(1e-4, obs.variance[0]), std::max(1e-4, obs.variance[1]), 1.0};
    return kalman_update(ch_bvel_, 2, H, innov, R_diag, 13.8155, obs.acquisition_s, receipt_now_s, obs.value, true);
}

bool DisturbanceObserverEKF::observe_ground_velocity(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s) {
    if (!channel_fresh(obs, receipt_now_s, cfg_.ttl_s, 2)) { ch_gvel_.stale = true; return false; }
    if (!is_new_seq(ch_gvel_, obs.acquisition_s, obs.sequence)) return false;
    if (!initialized_) { pend_gvel_ = obs; return try_bootstrap(receipt_now_s); }
    if (obs.acquisition_s < time_s_) return false;

    propagate(obs.acquisition_s, ctrl);
    ch_gvel_.seen = true; ch_gvel_.last_acq_s = obs.acquisition_s; ch_gvel_.last_seq = obs.sequence;
    double psi = x_[2];
    double s = std::sin(psi), c = std::cos(psi);
    double bu = x_[3] - x_[5] * vessel_.sensor_starboard;
    double bv = x_[4] + x_[5] * vessel_.sensor_forward;
    double pe = bu * s + bv * c;
    double pn = bu * c - bv * s;

    double H[3][kDim]{};
    H[0][2] = bu * c - bv * s;
    H[1][2] = -bu * s - bv * c;
    H[0][3] = s; H[0][4] = c;
    H[1][3] = c; H[1][4] = -s;
    H[0][5] = -vessel_.sensor_starboard * s + vessel_.sensor_forward * c;
    H[1][5] = -vessel_.sensor_starboard * c - vessel_.sensor_forward * s;

    double innov[3] = {obs.value[0] - pe, obs.value[1] - pn, 0.0};
    double R_diag[3] = {std::max(1e-4, obs.variance[0]), std::max(1e-4, obs.variance[1]), 1.0};
    return kalman_update(ch_gvel_, 2, H, innov, R_diag, 13.8155, obs.acquisition_s, receipt_now_s, obs.value, true);
}

bool DisturbanceObserverEKF::observe_radar_landmark(const AssociatedLandmarkFix& fix, const Control4& ctrl) {
    if (!initialized_ || fix.timestamp_s < time_s_) return false;
    propagate(fix.timestamp_s, ctrl);
    double pred[2]{}, H3[2][3]{};
    radar_landmark_prediction_and_jacobian(
        x_[0], x_[1], x_[2],
        fix.landmark.east_m, fix.landmark.north_m,
        vessel_.sensor_forward, vessel_.sensor_starboard,
        pred, H3
    );
    double H[3][kDim]{};
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c)
            H[r][c] = H3[r][c];
    double innov[3] = {fix.range_m - pred[0], wrap_pi(fix.rel_bearing_rad - pred[1]), 0.0};
    double R_diag[3] = {fix.range_var_m2, fix.bearing_var_rad2, 1.0};
    double raw[3] = {fix.range_m, fix.rel_bearing_rad, 0.0};
    bool ok = kalman_update(ch_radar_, 2, H, innov, R_diag, 16.0, fix.timestamp_s, fix.timestamp_s, raw, false);
    if (ok) {
        ++health_.radar_fixes_accepted;
        last_radar_accept_s_ = fix.timestamp_s;
    }
    return ok;
}

EstimatedVesselState DisturbanceObserverEKF::process_snapshot(const TelemetrySnapshot& snap) {
    if (snap.reset_epoch != active_reset_epoch_) {
        reset();
        active_reset_epoch_ = snap.reset_epoch;
    }
    double now_s = snap.sim_time_s;
    last_ctrl_ = snap.actuators;

    // 1. Sensor disagreement detection between GNSS ground velocity and Speed-Log+Gyro (latched across 5Hz/50Hz inter-sample ticks)
    if (channel_fresh(snap.gnss_vel_earth, now_s, cfg_.ttl_s, 2) &&
        channel_fresh(snap.speed_log_body, now_s, cfg_.ttl_s, 2) &&
        channel_fresh(snap.gyro_heading, now_s, cfg_.ttl_s, 1)) {
        auto log_en = body_to_earth_vel(
            {snap.speed_log_body.value[0], snap.speed_log_body.value[1]},
            snap.gyro_heading.value[0]
        );
        double dv = std::hypot(snap.gnss_vel_earth.value[0] - log_en[0],
                               snap.gnss_vel_earth.value[1] - log_en[1]);
        held_vel_disagreement_mps_ = dv;
        held_sensor_disagreement_ = (dv > 1.8) ? 1 : 0;
        last_disagree_eval_s_ = now_s;
    } else if (!snap.gnss_pos.present && (now_s - last_disagree_eval_s_ > cfg_.ttl_s)) {
        held_vel_disagreement_mps_ = 0.0;
        held_sensor_disagreement_ = 0;
    }
    health_.vel_disagreement_mps = held_vel_disagreement_mps_;
    health_.sensor_disagreement = held_sensor_disagreement_;

    // 2. Process primary observations causally
    observe_heading(snap.gyro_heading, last_ctrl_, now_s);
    observe_rot(snap.gyro_rot, last_ctrl_, now_s);
    observe_body_velocity(snap.speed_log_body, last_ctrl_, now_s);
    bool gnss_pos_ok = observe_position(snap.gnss_pos, last_ctrl_, now_s);
    observe_ground_velocity(snap.gnss_vel_earth, last_ctrl_, now_s);

    // 3. Ensure propagation up to current epoch even if GNSS is absent
    if (initialized_ && now_s > time_s_) {
        propagate(now_s, last_ctrl_);
    }

    // 4. Radar coastal landmark fusion (vital during GNSS denial!)
    if (initialized_ && snap.radar_det_count > 0 && snap.landmark_count > 0) {
        double P_full[kDim][kDim];
        get_covariance(P_full);
        double P3[3][3]{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                P3[i][j] = P_full[i][j];

        AssociatedLandmarkFix matches[kMaxLandmarks];
        size_t n_m = radar_assoc_.associate(
            snap.radar_detections, snap.radar_det_count,
            snap.landmarks, snap.landmark_count,
            x_, P3, vessel_.sensor_forward, vessel_.sensor_starboard,
            matches, kMaxLandmarks
        );
        for (size_t i = 0; i < n_m; ++i) {
            observe_radar_landmark(matches[i], last_ctrl_);
        }
    }

    // 5. Summarize sensor availability vs reliability
    double gnss_age = now_s - last_gnss_accept_s_;
    bool gnss_active_spoof = (ch_pos_.consecutive_rejects > 0) || (ch_gvel_.consecutive_rejects > 0) ||
                             (health_.sensor_disagreement != 0);
    health_.gnss_corrupted_active = gnss_active_spoof ? 1 : 0;
    health_.gnss_available = ((gnss_age <= cfg_.ttl_s) && !gnss_active_spoof &&
                              (snap.gnss_pos.valid || gnss_age <= 1.2)) ? 1 : 0;
    health_.radar_available = ((snap.radar_det_count > 0) || ((now_s - last_radar_accept_s_) <= 2.0)) ? 1 : 0;
    health_.gnss_denied_mode = (gnss_age > cfg_.ttl_s) ? 1 : 0;
    health_.do_surge_saturated = (std::abs(x_[6]) >= 0.92 * cfg_.d_max[0]) ? 1 : 0;
    health_.do_sway_saturated = (std::abs(x_[7]) >= 0.92 * cfg_.d_max[1]) ? 1 : 0;
    health_.do_yaw_saturated = (std::abs(x_[8]) >= 0.92 * cfg_.d_max[2]) ? 1 : 0;
    health_.gnss_nis = ch_pos_.last_nis;
    health_.radar_nis = ch_radar_.last_nis;
    health_.gnss_reliability = health_.gnss_denied_mode ? 0.0 : ch_pos_.reliability;
    health_.radar_reliability = health_.radar_available ? ch_radar_.reliability : 0.0;
    health_.gyro_reliability = snap.gyro_heading.valid ? ch_hdg_.reliability : 0.0;
    health_.log_reliability = snap.speed_log_body.valid ? ch_bvel_.reliability : 0.0;

    EstimatedVesselState out;
    out.tick_seq = snap.tick_seq;
    out.monotonic_ns = snap.monotonic_ns;
    out.sim_time_s = now_s;
    out.initialized = initialized_ ? 1 : 0;
    out.darus_calibrated = snap.darus_calibrated;
    out.reset_epoch = snap.reset_epoch;
    out.state9 = x_;
    out.actuators = snap.actuators;
    out.wind_en = snap.wind_en;
    out.wind_valid = snap.wind_valid;

    double P_full[kDim][kDim]{};
    get_covariance(P_full);
    for (int i = 0; i < kDim; ++i) out.cov9_diag[i] = P_full[i][i];
    out.pos_cov_2x2[0] = P_full[0][0];
    out.pos_cov_2x2[1] = P_full[0][1];
    out.pos_cov_2x2[2] = P_full[1][0];
    out.pos_cov_2x2[3] = P_full[1][1];

    // Uncertainty inflation factor reflecting GNSS denial or sensor disagreement
    double pos_sigma = std::sqrt(std::max(0.1, 0.5 * (P_full[0][0] + P_full[1][1])));
    double scale_f = 1.0 + 0.12 * std::max(0.0, pos_sigma - 2.0);
    if (health_.gnss_denied_mode) scale_f = std::max(scale_f, 1.35);
    if (health_.sensor_disagreement) scale_f *= 1.25;
    out.uncertainty_scale = clamp_val(scale_f, 1.0, 4.0);
    out.health = health_;
    (void)gnss_pos_ok;
    return out;
}

void TargetTrackFilter::reset() {
    for (auto& s : slots_) s = TrackSlot{};
}

void TargetTrackFilter::smooth_targets(
    uint32_t reset_epoch,
    double sim_time_s,
    const TrafficVesselTelemetry* raw_targets,
    TrafficVesselTelemetry* out_targets,
    uint32_t count
) {
    if (reset_epoch != epoch_) {
        reset();
        epoch_ = reset_epoch;
    }
    uint32_t n = std::min<uint32_t>(count, kMaxVessels);
    // Expire stale track slots for despawned / departed vessels so ID-monotonic traffic recycles cleanly
    for (auto& sl : slots_) {
        if (sl.valid && (sim_time_s - sl.last_t) > 3.0) {
            sl = TrackSlot{};
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        const auto& raw = raw_targets[i];
        out_targets[i] = raw;
        if (!raw.active) continue;

        TrackSlot* sl_ptr = nullptr;
        TrackSlot* free_ptr = nullptr;
        TrackSlot* oldest_ptr = &slots_[0];
        for (auto& candidate : slots_) {
            if (candidate.valid && candidate.vessel_id == raw.vessel_id) {
                sl_ptr = &candidate;
                break;
            }
            if (!candidate.valid && !free_ptr) free_ptr = &candidate;
            if (candidate.last_t < oldest_ptr->last_t) oldest_ptr = &candidate;
        }
        TrackSlot& sl = sl_ptr ? *sl_ptr : (free_ptr ? *free_ptr : *oldest_ptr);
        double dt = sim_time_s - sl.last_t;
        double jump = std::hypot(raw.state[0] - sl.state[0], raw.state[1] - sl.state[1]);
        if (!sl.valid || sl.vessel_id != raw.vessel_id || dt <= 0.0 || dt > 5.0 || jump > 80.0) {
            sl.valid = true;
            sl.vessel_id = raw.vessel_id;
            sl.last_t = sim_time_s;
            sl.state = raw.state;
            auto vg = body_to_earth_vel({raw.state[3], raw.state[4]}, raw.state[2]);
            sl.ve = vg[0];
            sl.vn = vg[1];
            out_targets[i] = raw;
            continue;
        }

        // Alpha-beta tracking in East/North + circular heading filter
        double pred_e = sl.state[0] + sl.ve * dt;
        double pred_n = sl.state[1] + sl.vn * dt;
        double res_e = raw.state[0] - pred_e;
        double res_n = raw.state[1] - pred_n;

        const double alpha = 0.28;
        const double beta = 0.06;
        sl.state[0] = pred_e + alpha * res_e;
        sl.state[1] = pred_n + alpha * res_n;
        sl.ve += (beta / dt) * res_e;
        sl.vn += (beta / dt) * res_n;

        sl.state[2] = wrap_pi(sl.state[2] + 0.35 * wrap_pi(raw.state[2] - sl.state[2]));
        sl.state[3] = 0.70 * sl.state[3] + 0.30 * raw.state[3];
        sl.state[4] = 0.70 * sl.state[4] + 0.30 * raw.state[4];
        sl.state[5] = 0.75 * sl.state[5] + 0.25 * raw.state[5];
        sl.last_t = sim_time_s;

        // Blend filtered Earth velocity cleanly with body-rotated log/reported speed
        auto v_body = body_to_earth_vel({sl.state[3], sl.state[4]}, sl.state[2]);
        sl.ve = 0.5 * sl.ve + 0.5 * v_body[0];
        sl.vn = 0.5 * sl.vn + 0.5 * v_body[1];

        out_targets[i].state = sl.state;
        out_targets[i].sog_mps = std::hypot(sl.ve, sl.vn);
        out_targets[i].cog_rad = wrap_pi(std::atan2(sl.ve, sl.vn));
    }
}

}  // namespace nereus_rt
