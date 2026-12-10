#include "nereus_rt/prediction.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace nereus_rt {
namespace {

inline void copy_str_field(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, cap - 1);
    dst[cap - 1] = '\0';
}

inline double finite_or_zero(double x) {
    return std::isfinite(x) ? x : 0.0;
}

CausalSample interpolate_history(const CausalSample& older, const CausalSample& newer, double time_s) {
    if (time_s <= older.time_s) return older;
    if (time_s >= newer.time_s) return newer;
    const double alpha = (time_s - older.time_s) / (newer.time_s - older.time_s);
    CausalSample sample = older;
    sample.time_s = time_s;
    sample.east = std::lerp(older.east, newer.east, alpha);
    sample.north = std::lerp(older.north, newer.north, alpha);
    sample.psi = wrap_pi(older.psi + alpha * wrap_pi(newer.psi - older.psi));
    sample.u = std::lerp(older.u, newer.u, alpha);
    sample.v = std::lerp(older.v, newer.v, alpha);
    sample.r = std::lerp(older.r, newer.r, alpha);
    for (size_t i = 0; i < sample.ctrl.size(); ++i)
        sample.ctrl[i] = std::lerp(older.ctrl[i], newer.ctrl[i], alpha);
    sample.wind_valid = older.wind_valid && newer.wind_valid;
    for (size_t i = 0; i < sample.wind_en.size(); ++i)
        sample.wind_en[i] = std::lerp(older.wind_en[i], newer.wind_en[i], alpha);
    return sample;
}

Trajectory120 blend_b3(
    const std::array<const Trajectory120*, 6>& stack,
    const std::array<double, 24>& weights_4x6
) {
    Trajectory120 out{};
    const double horizons[4] = {15.0, 30.0, 60.0, 120.0};
    for (int t_idx = 0; t_idx < kHorizonSteps; ++t_idx) {
        double ts = static_cast<double>(t_idx + 1);
        double w[6]{};
        if (ts <= horizons[0]) {
            for (int k = 0; k < 6; ++k) w[k] = weights_4x6[0 * 6 + k];
        } else if (ts >= horizons[3]) {
            for (int k = 0; k < 6; ++k) w[k] = weights_4x6[3 * 6 + k];
        } else {
            int seg = 0;
            if (ts > horizons[2]) seg = 2;
            else if (ts > horizons[1]) seg = 1;
            double alpha = (ts - horizons[seg]) / (horizons[seg + 1] - horizons[seg]);
            for (int k = 0; k < 6; ++k) {
                w[k] = (1.0 - alpha) * weights_4x6[seg * 6 + k] + alpha * weights_4x6[(seg + 1) * 6 + k];
            }
        }
        double ws = 0.0;
        for (int k = 0; k < 6; ++k) ws += w[k];
        ws = std::max(1e-12, ws);
        double sp = 0.0, cp = 0.0;
        for (int k = 0; k < 6; ++k) {
            double wk = w[k] / ws;
            const double* r = &(*stack[k])[t_idx * 6];
            out[t_idx * 6 + 0] += wk * r[0];
            out[t_idx * 6 + 1] += wk * r[1];
            out[t_idx * 6 + 3] += wk * r[3];
            out[t_idx * 6 + 4] += wk * r[4];
            out[t_idx * 6 + 5] += wk * r[5];
            sp += wk * std::sin(r[2]);
            cp += wk * std::cos(r[2]);
        }
        out[t_idx * 6 + 2] = std::atan2(sp, cp);
    }
    return out;
}

}  // namespace

void CausalHistoryRing::clear() {
    head_ = 0;
    count_ = 0;
}

void CausalHistoryRing::push(const CausalSample& s) {
    if (count_ > 0) {
        const auto& prev = at(count_ - 1);
        if (s.time_s - prev.time_s < 0.90) {
            return;
        }
    }
    ring_[head_] = s;
    head_ = (head_ + 1) % kCapacity;
    if (count_ < kCapacity) ++count_;
}

const CausalSample& CausalHistoryRing::at(size_t chrono_idx) const {
    size_t start = (count_ < kCapacity) ? 0 : head_;
    return ring_[(start + chrono_idx) % kCapacity];
}

bool CausalHistoryRing::build_window(
    const VesselParams& vp,
    const Vec3& d0_ekf,
    NeuralInputWindow& win,
    const CausalSample* live_head
) const {
    // Require >= 3 causal 1Hz samples (~2s) before building 120s sequence tensors to avoid startup transient jumps.
    if (count_ < 3) return false;
    win = NeuralInputWindow{};
    const auto& ring_last = at(count_ - 1);
    const auto& eff_head = (live_head != nullptr) ? *live_head : ring_last;
    win.x0 = {eff_head.east, eff_head.north, eff_head.psi, eff_head.u, eff_head.v, eff_head.r};
    win.d0 = d0_ekf;
    win.ctrl0 = eff_head.ctrl;
    win.wind_en = eff_head.wind_en;
    win.wind_valid = eff_head.wind_valid ? 1.0 : 0.0;

    // Sample causal observations on the grid the TCN expects. The same grid
    // gives the derivative and backtest features a stable time basis.
    std::array<CausalSample, 120> samples;
    samples.back() = eff_head;
    size_t unread = count_;
    const CausalSample* newer = &eff_head;
    while (unread > 0 && at(unread - 1).time_s >= eff_head.time_s) --unread;
    for (int row = 118; row >= 0; --row) {
        const double time_s = eff_head.time_s - (119 - row);
        while (unread > 1 && at(unread - 1).time_s > time_s) newer = &at(--unread);
        samples[row] = unread > 0 ? interpolate_history(at(unread - 1), *newer, time_s) : eff_head;
    }

    win.ve0_fd = eff_head.east - samples[118].east;
    win.vn0_fd = eff_head.north - samples[118].north;
    const double history_s = eff_head.time_s - at(0).time_s;
    double fit[3][3]{}, heading_fit[3][3]{};
    Vec3 east{}, north{}, heading{};
    double sw = 0.0, st = 0.0, stt = 0.0, su = 0.0, sv = 0.0, stu = 0.0, stv = 0.0;
    double angle = 0.0, newer_heading = eff_head.psi;
    for (int lag = 0; lag <= 12; ++lag) {
        const auto& sample = samples[119 - lag];
        const double weight = clamp_val(history_s + 1.0 - lag, 0.0, 1.0);
        // The first partially supported row carries the oldest observed pose.
        // Fit it at its observation time, as the backtest does.
        const double t = sample.time_s - eff_head.time_s;
        const double basis[3] = {1.0, t, 0.5 * t * t};
        angle += wrap_pi(sample.psi - newer_heading);
        newer_heading = sample.psi;
        for (int i = 0; i < 3; ++i) {
            const double b = weight * basis[i];
            east[i] += b * (sample.east - eff_head.east);
            north[i] += b * (sample.north - eff_head.north);
            if (lag <= 10) heading[i] += b * angle;
            for (int j = 0; j < 3; ++j) {
                fit[i][j] += b * basis[j];
                if (lag <= 10) heading_fit[i][j] += b * basis[j];
            }
        }
        if (lag <= 10) {
            sw += weight;
            st += weight * t;
            stt += weight * t * t;
            su += weight * sample.u;
            sv += weight * sample.v;
            stu += weight * t * sample.u;
            stv += weight * t * sample.v;
        }
    }
    fit[0][0] += 1e-6;
    fit[1][1] += 1e-4;
    fit[2][2] += 1.0;
    heading_fit[2][2] += 1.0;
    const auto acc_e = solve_spd_3x3(fit, east);
    const auto acc_n = solve_spd_3x3(fit, north);
    win.ve0_acc = acc_e[1];
    win.vn0_acc = acc_n[1];
    win.ax0 = clamp_val(acc_e[2], -0.25, 0.25);
    win.ay0 = clamp_val(acc_n[2], -0.25, 0.25);
    win.ar0_abs = std::abs(solve_spd_3x3(heading_fit, heading)[2]);
    const double denom = std::max(1e-6, sw * stt - st * st);
    const double u_slope = (sw * stu - st * su) / denom;
    const double v_slope = (sw * stv - st * sv) / denom;
    win.nu_kin_steps = 300;
    double uk = eff_head.u, vk = eff_head.v, rk = eff_head.r;
    for (int k = 0; k < 300; ++k) {
        double tm = (k + 0.5) * 0.2;
        double em = std::exp(-tm / 30.0);
        uk += 0.2 * u_slope * em;
        vk += 0.2 * v_slope * em;
        win.nu_kin[k * 3 + 0] = uk;
        win.nu_kin[k * 3 + 1] = vk;
        win.nu_kin[k * 3 + 2] = rk;
    }

    // Grow backtest support with available time. The first partial interval
    // begins at the earliest known observation rather than a synthetic pose.
    const double span = std::min(10.0, history_s);
    const double confidence = clamp_val((span - 3.0) / 2.0, 0.0, 1.0);
    if (confidence > 0.0) {
        const size_t start_i = 119 - static_cast<size_t>(std::ceil(span));
        const auto& s0 = samples[start_i];
        State6 xb{s0.east, s0.north, s0.psi, s0.u, s0.v, s0.r};
        for (size_t k = start_i; k < samples.size() - 1; ++k) {
            const double dt = samples[k + 1].time_s - samples[k].time_s;
            if (dt > 1e-9) xb = base_imex_step(vp, xb, samples[k].ctrl, dt, d0_ekf);
        }
        win.backtest_err = confidence * std::hypot(xb[0] - eff_head.east, xb[1] - eff_head.north) * (10.0 / span);
    }

    win.ood_feats = extract_ood_state_features(win.x0, win.ctrl0, win.backtest_err, win.ar0_abs);

    // Multi-scale history bins (bounded stack array of last 1800)
    auto fill_branch = [&](int win_s, int bin_s, int n_steps, float* dst, int br_idx) {
        std::fill(dst, dst + n_steps * 8, 0.0f);
        int n_tail = std::min<int>(static_cast<int>(count_), win_s);
        size_t tail_start = count_ - static_cast<size_t>(n_tail);
        for (int k = 0; k < n_steps; ++k) {
            int end_off = (n_steps - 1 - k) * bin_s;
            int hi = n_tail - end_off;
            if (hi <= 0) continue;
            int lo = std::max(0, hi - bin_s);
            double acc[8]{};
            for (int m = lo; m < hi; ++m) {
                const auto& sm = at(tail_start + static_cast<size_t>(m));
                double az = 0.5 * (sm.ctrl[2] + sm.ctrl[3]);
                double du = 0.0;
                if (tail_start + m > 0) {
                    const auto& sprev = at(tail_start + m - 1);
                    double dt_step = std::max(0.25, sm.time_s - sprev.time_s);
                    du = (sm.u - sprev.u) / dt_step;
                }
                double row[8] = {
                    sm.u / 10.0, sm.v / 2.0, sm.r / 0.15, du / 0.5,
                    sm.ctrl[1] / 45.0, std::sin(az), std::cos(az), sm.ctrl[0] / 0.6
                };
                for (int c = 0; c < 8; ++c) acc[c] += clamp_val(finite_or_zero(row[c]), -10.0, 10.0);
            }
            double inv = 1.0 / static_cast<double>(hi - lo);
            for (int c = 0; c < 8; ++c) dst[k * 8 + c] = static_cast<float>(acc[c] * inv);
        }
        win.ms_avail[br_idx] = static_cast<float>(n_tail) / static_cast<float>(win_s);
    };

    fill_branch(10, 1, 10, win.ms_fast.data(), 0);
    fill_branch(60, 2, 30, win.ms_maneuver.data(), 1);
    fill_branch(300, 10, 30, win.ms_momentum.data(), 2);
    fill_branch(1800, 30, 60, win.ms_persistent.data(), 3);

    // Repeated earliest samples preserve the existing training-time cold padding.
    for (int j = 0; j < 120; ++j) {
        const CausalSample& s = samples[j];
        const CausalSample& sprev = (j > 0) ? samples[j - 1] : s;
        double d_rps = (j > 0) ? (s.ctrl[1] - sprev.ctrl[1]) : 0.0;
        double az_m = 0.5 * (s.ctrl[2] + s.ctrl[3]);
        double az_mp = 0.5 * (sprev.ctrl[2] + sprev.ctrl[3]);
        double d_az = (j > 0) ? wrap_pi(az_m - az_mp) : 0.0;
        double sp = std::sin(s.psi), cp = std::cos(s.psi);
        double wu = s.wind_valid ? (s.wind_en[0] * sp + s.wind_en[1] * cp) : 0.0;
        double wv = s.wind_valid ? (s.wind_en[0] * cp - s.wind_en[1] * sp) : 0.0;
        double hrow[12] = {
            s.u / 10.0, s.v / 2.0, s.r / 0.15,
            s.ctrl[1] / 45.0, d_rps / 10.0,
            std::sin(s.ctrl[2]), std::cos(s.ctrl[2]),
            std::sin(s.ctrl[3]), std::cos(s.ctrl[3]),
            d_az / 0.2,
            wu / 15.0, wv / 15.0
        };
        for (int c = 0; c < 12; ++c) {
            win.hist_seq[j * 13 + c] = static_cast<float>(clamp_val(finite_or_zero(hrow[c]), -10.0, 10.0));
        }
        win.hist_seq[j * 13 + 12] = 1.0f;
    }
    for (int c = 0; c < 13; ++c) win.hist_seq_last64[c] = static_cast<double>(win.hist_seq[119 * 13 + c]);
    return true;
}

Ellipse2D cov_to_ellipse(const double cov4[4], double q_scale) {
    double see = cov4[0];
    double sen = 0.5 * (cov4[1] + cov4[2]);
    double snn = cov4[3];
    double tr = see + snn;
    double df = see - snn;
    double rad = std::sqrt(std::max(0.0, df * df + 4.0 * sen * sen));
    double lam1 = std::max(0.0, 0.5 * (tr + rad));
    double lam2 = std::max(0.0, 0.5 * (tr - rad));
    double a = q_scale * std::sqrt(lam1);
    double b = q_scale * std::sqrt(lam2);
    double vx = 0.0, vy = 1.0;
    if (rad > 1e-12) {
        if (see >= snn) {
            vx = lam1 - snn;
            vy = sen;
        } else {
            vx = sen;
            vy = lam1 - see;
        }
    }
    double ang = std::atan2(vx, vy);
    return {a, b, ang, kPi * a * b};
}

void TrajectoryPredictor::configure(const RuntimeModelConfig& cfg, const PhNeuralEngine* neural) {
    cfg_ = cfg;
    neural_ = neural;
}

Trajectory120 TrajectoryPredictor::run_const_vel(const NeuralInputWindow& win) const {
    Trajectory120 out{};
    for (int s = 0; s < kHorizonSteps; ++s) {
        double t = static_cast<double>(s + 1);
        out[s * 6 + 0] = win.x0[0] + win.ve0_fd * t;
        out[s * 6 + 1] = win.x0[1] + win.vn0_fd * t;
        out[s * 6 + 2] = win.x0[2];
        out[s * 6 + 3] = win.x0[3];
        out[s * 6 + 4] = win.x0[4];
        out[s * 6 + 5] = 0.0;
    }
    return out;
}

Trajectory120 TrajectoryPredictor::run_ctrv(const NeuralInputWindow& win) const {
    Trajectory120 out{};
    double pe = win.x0[0], pn = win.x0[1], psi = win.x0[2];
    Vec3 nu{win.x0[3], win.x0[4], win.x0[5]};
    for (int s = 0; s < kHorizonSteps; ++s) {
        se2_pose_step(pe, pn, psi, nu, nu, 1.0, false);
        out[s * 6 + 0] = pe;
        out[s * 6 + 1] = pn;
        out[s * 6 + 2] = psi;
        out[s * 6 + 3] = nu[0];
        out[s * 6 + 4] = nu[1];
        out[s * 6 + 5] = nu[2];
    }
    return out;
}

Trajectory120 TrajectoryPredictor::run_const_accel(const NeuralInputWindow& win) const {
    Trajectory120 out{};
    for (int s = 0; s < kHorizonSteps; ++s) {
        double t = static_cast<double>(s + 1);
        double psi = win.x0[2] + win.x0[5] * t;
        double ve = win.ve0_acc + win.ax0 * t;
        double vn = win.vn0_acc + win.ay0 * t;
        double sf = std::sin(psi), cf = std::cos(psi);
        out[s * 6 + 0] = win.x0[0] + win.ve0_acc * t + 0.5 * win.ax0 * t * t;
        out[s * 6 + 1] = win.x0[1] + win.vn0_acc * t + 0.5 * win.ay0 * t * t;
        out[s * 6 + 2] = psi;
        out[s * 6 + 3] = ve * sf + vn * cf;
        out[s * 6 + 4] = ve * cf - vn * sf;
        out[s * 6 + 5] = win.x0[5];
    }
    return out;
}

Trajectory120 TrajectoryPredictor::run_pure_physics(
    const NeuralInputWindow& win,
    bool cond_mode,
    const Controls120* future_ctrl,
    double step_override_s
) const {
    const double d0_gate_logits[3] = {0.5, 0.0, -0.7};
    const double log_dtau_scale[3] = {0.0, 0.0, -0.3};
    const double d_tau[3] = {40.0, 40.0, 12.0};
    const double d_max[3] = {2.5e5, 8.0e5, 1.2e7};

    const double s_turn = 25.0 + 115.0 * sigmoid_val(-0.3);
    const double tau_w = 8.0 + 22.0 * sigmoid_val(-1.0);
    const double sig_0 = sigmoid_val(s_turn / tau_w);

    double d_eff[3], tau_eff[3];
    for (int i = 0; i < 3; ++i) {
        double dc = clamp_val(win.d0[i], -d_max[i], d_max[i]);
        d_eff[i] = dc * sigmoid_val(d0_gate_logits[i]);
        tau_eff[i] = d_tau[i] * std::exp(clamp_val(log_dtau_scale[i], -1.8, 0.8));
    }

    const Controls120* fc_ptr = future_ctrl ? future_ctrl : (win.has_future_controls ? &win.future_controls : nullptr);
    const double blend_a0 = cond_mode ? 0.25 : 0.85;
    const double blend_tau = cond_mode ? 2.0 : 6.0;
    const int n_kin = win.nu_kin_steps;

    double pos_e = win.x0[0], pos_n = win.x0[1], psi_pose = win.x0[2];
    State6 x_cur = win.x0;
    Vec3 nu_prev{win.x0[3], win.x0[4], win.x0[5]};
    Trajectory120 out{};

    if (step_override_s >= 2.0) {
        // Coarse physics mode: 2-second IMEX steps with linear 1 Hz interpolation
        for (int sec = 0; sec < kHorizonSteps; sec += 2) {
            double dt = 2.0;
            double t_mid = static_cast<double>(sec) + 1.0;
            Control4 ctrl_eff = win.ctrl0;
            if (!cond_mode) {
                double gc = sigmoid_val((s_turn - t_mid) / tau_w) / sig_0;
                ctrl_eff = {win.ctrl0[0] * gc, win.ctrl0[1], win.ctrl0[2] * gc, win.ctrl0[3] * gc};
            } else if (fc_ptr) {
                ctrl_eff = {(*fc_ptr)[sec * 4 + 0], (*fc_ptr)[sec * 4 + 1], (*fc_ptr)[sec * 4 + 2], (*fc_ptr)[sec * 4 + 3]};
            }
            double d_s[3];
            for (int i = 0; i < 3; ++i) d_s[i] = d_eff[i] * std::exp(-t_mid / tau_eff[i]);
            double D_phys[3][3], M[3][3];
            Vec3 mom0{}, tau_base{};
            compute_baseline_D_M_tau(cfg_.vessel, cfg_.best_theta_train41, x_cur, ctrl_eff, win.wind_en, win.wind_valid, D_phys, M, mom0, tau_base);
            double lhs[3][3];
            Vec3 rhs{};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) lhs[i][j] = M[i][j] + dt * D_phys[i][j];
                rhs[i] = mom0[i] + dt * (tau_base[i] + d_s[i]);
            }
            auto nu_next = solve_spd_3x3(lhs, rhs);
            State6 x_prev_s = x_cur;
            se2_pose_step(pos_e, pos_n, psi_pose, nu_prev, nu_next, dt, true);
            x_cur = {pos_e, pos_n, psi_pose, nu_next[0], nu_next[1], nu_next[2]};
            nu_prev = nu_next;
            for (int c = 0; c < 6; ++c) {
                out[sec * 6 + c] = 0.5 * (x_prev_s[c] + x_cur[c]);
                if (sec + 1 < kHorizonSteps) out[(sec + 1) * 6 + c] = x_cur[c];
            }
        }
        return out;
    }

    for (int sec = 0; sec < kHorizonSteps; ++sec) {
        int n_sub = (sec < 60) ? 2 : 1;
        double dt = 1.0 / static_cast<double>(n_sub);
        for (int sub = 0; sub < n_sub; ++sub) {
            double t_mid = static_cast<double>(sec) + (sub + 0.5) * dt;
            Control4 ctrl_eff{};
            if (cond_mode && fc_ptr != nullptr) {
                ctrl_eff = {(*fc_ptr)[sec * 4 + 0], (*fc_ptr)[sec * 4 + 1], (*fc_ptr)[sec * 4 + 2], (*fc_ptr)[sec * 4 + 3]};
            } else {
                double gc = sigmoid_val((s_turn - t_mid) / tau_w) / sig_0;
                ctrl_eff = {win.ctrl0[0] * gc, win.ctrl0[1], win.ctrl0[2] * gc, win.ctrl0[3] * gc};
            }
            double d_s[3];
            for (int i = 0; i < 3; ++i) d_s[i] = d_eff[i] * std::exp(-t_mid / tau_eff[i]);

            double D_phys[3][3], M[3][3];
            Vec3 mom0{}, tau_base{};
            compute_baseline_D_M_tau(cfg_.vessel, cfg_.best_theta_train41, x_cur, ctrl_eff, win.wind_en, win.wind_valid, D_phys, M, mom0, tau_base);

            double lhs[3][3];
            Vec3 rhs{};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) lhs[i][j] = M[i][j] + dt * D_phys[i][j];
                rhs[i] = mom0[i] + dt * (tau_base[i] + d_s[i]);
            }
            auto nu_next = solve_spd_3x3(lhs, rhs);
            auto nu_hat = nu_next;
            if (n_kin > 0 && t_mid <= 60.0 && blend_a0 > 0.0) {
                int k_idx = static_cast<int>(std::llround(t_mid / 0.2 - 0.5));
                k_idx = std::max(0, std::min(n_kin - 1, k_idx));
                double alpha = blend_a0 * std::exp(-std::pow(t_mid / blend_tau, 2.0));
                for (int i = 0; i < 3; ++i) {
                    nu_hat[i] = alpha * win.nu_kin[static_cast<size_t>(k_idx) * 3 + i] + (1.0 - alpha) * nu_next[i];
                }
            }
            se2_pose_step(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt, true);
            x_cur = {pos_e, pos_n, psi_pose, nu_hat[0], nu_hat[1], nu_hat[2]};
            nu_prev = nu_hat;
        }
        for (int c = 0; c < 6; ++c) out[sec * 6 + c] = x_cur[c];
    }
    return out;
}

Trajectory120 TrajectoryPredictor::run_a5_hybrid_seed(
    int seed_idx,
    const NeuralInputWindow& win,
    bool cond_mode,
    const Controls120* future_ctrl,
    double& out_ood_dk,
    double& out_ood_gate,
    bool& out_ood_abstain,
    const EncoderOutput* precomputed_enc
) const {
    if (!neural_ || !neural_->is_ready()) {
        out_ood_dk = 0.0;
        out_ood_gate = 0.0;
        out_ood_abstain = false;
        return run_pure_physics(win, cond_mode, future_ctrl);
    }

    neural_->ood_gate().evaluate(win.ood_feats, out_ood_gate, out_ood_dk, out_ood_abstain);
    int s_use = (seed_idx >= 0 && seed_idx < 3) ? seed_idx : 0;
    EncoderOutput enc = precomputed_enc ? *precomputed_enc : neural_->run_encoder_seed(s_use, win);
    double sig_0 = sigmoid_val(enc.s_turn / enc.tau_w);

    const auto& dp = cfg_.a5_seeds[static_cast<size_t>(s_use)];
    double d_eff[3], tau_eff[3];
    for (int i = 0; i < 3; ++i) {
        double dc = clamp_val(win.d0[i], -dp.d_max[i], dp.d_max[i]);
        d_eff[i] = dc * sigmoid_val(dp.d0_gate_logits[i]);
        tau_eff[i] = dp.d_tau[i] * std::exp(clamp_val(dp.log_dtau_scale[i], -1.8, 0.8));
    }

    const Controls120* fc_ptr = future_ctrl ? future_ctrl : (win.has_future_controls ? &win.future_controls : nullptr);
    const double blend_a0 = cond_mode ? dp.conditional_alpha_0 : dp.alpha_0;
    const double blend_tau = cond_mode ? dp.conditional_tau_blend_s : dp.tau_blend_s;
    const int n_kin = win.nu_kin_steps;

    double pos_e = win.x0[0], pos_n = win.x0[1], psi_pose = win.x0[2];
    State6 x_cur = win.x0;
    Vec3 nu_prev{win.x0[3], win.x0[4], win.x0[5]};
    Trajectory120 out{};

    for (int sec = 0; sec < kHorizonSteps; ++sec) {
        double dt_cfg = (sec < dp.short_cutoff_s) ? dp.short_step_s : dp.long_step_s;
        int n_sub = (dt_cfg <= 1.0) ? std::max(1, static_cast<int>(std::llround(1.0 / dt_cfg))) : 1;
        double dt = 1.0 / static_cast<double>(n_sub);

        for (int sub = 0; sub < n_sub; ++sub) {
            double t_mid = static_cast<double>(sec) + (sub + 0.5) * dt;
            Control4 ctrl_eff{};
            if (cond_mode && fc_ptr != nullptr) {
                ctrl_eff = {(*fc_ptr)[sec * 4 + 0], (*fc_ptr)[sec * 4 + 1], (*fc_ptr)[sec * 4 + 2], (*fc_ptr)[sec * 4 + 3]};
            } else {
                double gc = sigmoid_val((enc.s_turn - t_mid) / enc.tau_w) / sig_0;
                ctrl_eff = {win.ctrl0[0] * gc, win.ctrl0[1], win.ctrl0[2] * gc, win.ctrl0[3] * gc};
            }
            Vec3 d_s{};
            for (int i = 0; i < 3; ++i) d_s[i] = d_eff[i] * std::exp(-t_mid / tau_eff[i]);
            double t_frac = std::min(1.0, t_mid / 120.0);

            double D_phys[3][3], M[3][3];
            Vec3 mom0{}, tau_base{};
            compute_baseline_D_M_tau(cfg_.vessel, dp.hydro_theta, x_cur, ctrl_eff, win.wind_en, win.wind_valid, D_phys, M, mom0, tau_base);

            Vec3 nu_cur{x_cur[3], x_cur[4], x_cur[5]};
            auto res_f = neural_->run_residual_seed(
                s_use, nu_cur, x_cur[2], ctrl_eff, d_s, win.wind_en, win.wind_valid, t_frac, enc.latent, out_ood_gate
            );

            double lhs[3][3];
            Vec3 rhs{};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) lhs[i][j] = M[i][j] + dt * D_phys[i][j];
                rhs[i] = mom0[i] + dt * (tau_base[i] + d_s[i] + res_f.total_explicit_force[i]);
            }
            auto nu_next = solve_spd_3x3(lhs, rhs);
            auto nu_hat = nu_next;
            if (n_kin > 0 && t_mid <= 60.0 && blend_a0 > 0.0) {
                int k_idx = static_cast<int>(std::llround(t_mid / dp.nu_kin_step_s - 0.5));
                k_idx = std::max(0, std::min(n_kin - 1, k_idx));
                double alpha = blend_a0 * std::exp(-std::pow(t_mid / blend_tau, 2.0));
                for (int i = 0; i < 3; ++i) {
                    nu_hat[i] = alpha * win.nu_kin[static_cast<size_t>(k_idx) * 3 + i] + (1.0 - alpha) * nu_next[i];
                }
            }
            se2_pose_step(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt, true);
            x_cur = {pos_e, pos_n, psi_pose, nu_hat[0], nu_hat[1], nu_hat[2]};
            nu_prev = nu_hat;
        }
        for (int c = 0; c < 6; ++c) out[sec * 6 + c] = x_cur[c];
    }
    return out;
}

Trajectory120 TrajectoryPredictor::run_c4_ens3_hybrid(
    const NeuralInputWindow& win,
    const Controls120& fc_c4,
    bool single_seed_fast,
    double& out_ood_dk,
    double& out_ood_gate,
    bool& out_ood_abstain,
    bool& out_ens3_used,
    const EncoderOutput* seed_zero_encoder
) const {
    if (single_seed_fast || !neural_ || !neural_->ens3_available()) {
        out_ens3_used = false;
        return run_a5_hybrid_seed(0, win, true, &fc_c4, out_ood_dk, out_ood_gate, out_ood_abstain, seed_zero_encoder);
    }
    out_ens3_used = true;
    std::array<Trajectory120, 3> seeds_out{};
    double dk = 0.0, gt = 1.0;
    bool abs_f = false;
    for (int s = 0; s < 3; ++s) {
        double dk_s = 0.0, gt_s = 1.0;
        bool abs_s = false;
        seeds_out[static_cast<size_t>(s)] = run_a5_hybrid_seed(
            s, win, true, &fc_c4, dk_s, gt_s, abs_s, s == 0 ? seed_zero_encoder : nullptr);
        if (s == 0) {
            dk = dk_s;
            gt = gt_s;
            abs_f = abs_s;
        }
    }
    out_ood_dk = dk;
    out_ood_gate = gt;
    out_ood_abstain = abs_f;

    Trajectory120 mean_out{};
    for (int t = 0; t < kHorizonSteps; ++t) {
        double sp = 0.0, cp = 0.0;
        for (int s = 0; s < 3; ++s) {
            const double* r = &seeds_out[static_cast<size_t>(s)][t * 6];
            mean_out[t * 6 + 0] += r[0] / 3.0;
            mean_out[t * 6 + 1] += r[1] / 3.0;
            mean_out[t * 6 + 3] += r[3] / 3.0;
            mean_out[t * 6 + 4] += r[4] / 3.0;
            mean_out[t * 6 + 5] += r[5] / 3.0;
            sp += std::sin(r[2]) / 3.0;
            cp += std::cos(r[2]) / 3.0;
        }
        mean_out[t * 6 + 2] = std::atan2(sp, cp);
    }
    return mean_out;
}

Trajectory120 TrajectoryPredictor::run_e4_e1_operational(
    const NeuralInputWindow& win,
    const Controls120& fc_op,
    double& out_ood_dk,
    double& out_ood_gate,
    bool& out_ood_abstain,
    const EncoderOutput* seed_zero_encoder
) const {
    if (!neural_ || !neural_->is_ready() || !neural_->e4_op_available()) {
        return run_a5_hybrid_seed(0, win, true, &fc_op, out_ood_dk, out_ood_gate, out_ood_abstain, seed_zero_encoder);
    }

    const EncoderOutput enc = seed_zero_encoder ? *seed_zero_encoder : neural_->run_encoder_seed(0, win);
    Trajectory120 base_op = run_a5_hybrid_seed(0, win, true, &fc_op, out_ood_dk, out_ood_gate, out_ood_abstain, &enc);

    std::array<double, 180 * 12> z_sub{};
    if (!neural_->run_e4_op_modulations(win, base_op, fc_op, z_sub)) {
        return base_op;
    }

    const auto& dp = cfg_.a5_seeds[0];
    double d_eff[3], tau_eff[3];
    for (int i = 0; i < 3; ++i) {
        double dc = clamp_val(win.d0[i], -dp.d_max[i], dp.d_max[i]);
        d_eff[i] = dc * sigmoid_val(dp.d0_gate_logits[i]);
        tau_eff[i] = dp.d_tau[i] * std::exp(clamp_val(dp.log_dtau_scale[i], -1.8, 0.8));
    }

    constexpr double inv_s_nu[3] = {1.0 / 8.0, 1.0 / 2.0, 1.0 / 0.22};
    constexpr double p0_w = 240000.0;
    constexpr double dist_sc[3] = {35000.0, 100000.0, 1500000.0};

    const int n_kin = win.nu_kin_steps;
    double pos_e = win.x0[0], pos_n = win.x0[1], psi_pose = win.x0[2];
    State6 x_cur = win.x0;
    Vec3 nu_prev{win.x0[3], win.x0[4], win.x0[5]};
    Trajectory120 out{};

    int sub_idx = 0;
    for (int sec = 0; sec < kHorizonSteps; ++sec) {
        double dt_cfg = (sec < dp.short_cutoff_s) ? dp.short_step_s : dp.long_step_s;
        int n_sub = (dt_cfg <= 1.0) ? std::max(1, static_cast<int>(std::llround(1.0 / dt_cfg))) : 1;
        double dt = 1.0 / static_cast<double>(n_sub);
        Control4 ctrl_eff{fc_op[sec * 4 + 0], fc_op[sec * 4 + 1], fc_op[sec * 4 + 2], fc_op[sec * 4 + 3]};

        for (int sub = 0; sub < n_sub; ++sub) {
            double t_mid = static_cast<double>(sec) + (sub + 0.5) * dt;
            double t_frac = std::min(1.0, t_mid / 120.0);
            const double* z = &z_sub[static_cast<size_t>(std::min(sub_idx, 179)) * 12];

            Vec3 d_s{}, d_scale{};
            for (int i = 0; i < 3; ++i) {
                d_s[i] = d_eff[i] * std::exp(-t_mid / tau_eff[i]);
                d_scale[i] = std::exp(0.83 * std::tanh(z[i]));
            }

            double D_phys[3][3], M[3][3];
            Vec3 mom0{}, tau_base{};
            compute_baseline_D_M_tau(cfg_.vessel, dp.hydro_theta, x_cur, ctrl_eff, win.wind_en, win.wind_valid, D_phys, M, mom0, tau_base, &d_scale);

            Vec3 nu_cur{x_cur[3], x_cur[4], x_cur[5]};
            auto res_f = neural_->run_residual_seed(
                0, nu_cur, x_cur[2], ctrl_eff, d_s, win.wind_en, win.wind_valid, t_frac, enc.latent, out_ood_gate
            );

            double q[3] = {nu_cur[0] * inv_s_nu[0], nu_cur[1] * inv_s_nu[1], nu_cur[2] * inv_s_nu[2]};
            double ja = 1.25 * std::tanh(z[3]);
            double jb = 1.25 * std::tanh(z[4]);
            double jc = 1.25 * std::tanh(z[5]);
            double jq_q[3] = {
                ja * q[1] + jb * q[2],
                -ja * q[0] + jc * q[2],
                -jb * q[0] - jc * q[1],
            };

            double lhs[3][3];
            Vec3 rhs{};
            for (int i = 0; i < 3; ++i) {
                double tau_e4_pass = p0_w * jq_q[i] * inv_s_nu[i];
                double tau_dist = dist_sc[i] * std::tanh(z[9 + i]);
                double tau_tot = tau_base[i] + d_s[i] + res_f.total_explicit_force[i] + tau_e4_pass + tau_dist;
                for (int j = 0; j < 3; ++j) lhs[i][j] = M[i][j] + dt * D_phys[i][j];
                rhs[i] = mom0[i] + dt * tau_tot;
            }
            auto nu_next = solve_spd_3x3(lhs, rhs);
            auto nu_hat = nu_next;
            if (n_kin > 0 && t_mid <= 60.0 && dp.conditional_alpha_0 > 0.0) {
                int k_idx = static_cast<int>(std::llround(t_mid / dp.nu_kin_step_s - 0.5));
                k_idx = std::max(0, std::min(n_kin - 1, k_idx));
                double alpha = dp.conditional_alpha_0 * std::exp(-std::pow(t_mid / dp.conditional_tau_blend_s, 2.0));
                for (int i = 0; i < 3; ++i) {
                    nu_hat[i] = alpha * win.nu_kin[static_cast<size_t>(k_idx) * 3 + i] + (1.0 - alpha) * nu_next[i];
                }
            }
            se2_pose_step(pos_e, pos_n, psi_pose, nu_prev, nu_hat, dt, true);
            x_cur = {pos_e, pos_n, psi_pose, nu_hat[0], nu_hat[1], nu_hat[2]};
            nu_prev = nu_hat;
            ++sub_idx;
        }
        for (int c = 0; c < 6; ++c) out[sec * 6 + c] = x_cur[c];
    }
    return out;
}

void TrajectoryPredictor::populate_uncertainty(
    const NeuralInputWindow& win,
    const Trajectory120& traj,
    double uncertainty_scale,
    double ood_dk,
    bool use_hetcov,
    VesselPredictionResult& out,
    const Controls120* pred_ctrl4
) const {
    Cov2x2_120 cov{};
    if (use_hetcov && neural_ && neural_->is_ready()) {
        std::array<double, kHorizonSteps> psi_hat{};
        for (int s = 0; s < kHorizonSteps; ++s) psi_hat[s] = traj[s * 6 + 2];
        auto hf = build_hetero_features(win.hist_seq_last64, win.ood_feats, win.ctrl0, pred_ctrl4);
        cov = neural_->run_het_cov(hf, psi_hat);
    } else {
        for (int s = 0; s < kHorizonSteps; ++s) {
            double v = std::pow(2.5 + 0.85 * (s + 1), 2);
            cov[s * 4 + 0] = v;
            cov[s * 4 + 3] = v;
        }
    }

    double u2 = uncertainty_scale * uncertainty_scale;
    const double d0_ref = std::max(1e-6, cfg_.a5_params.ood_gate.d0);
    double dk_n = ood_dk / d0_ref;
    double bt_n = win.backtest_err / std::max(1e-6, cfg_.phase_g.p3_ref_bt);
    double reg_m = 1.0 + cfg_.phase_g.p3_ood_slope * std::max(0.0, dk_n - 1.0)
                       + cfg_.phase_g.p3_bt_slope * std::max(0.0, bt_n - 1.25);
    double q_p3 = clamp_val(
        cfg_.phase_g.p3_q_base * std::max(1.0, std::min(cfg_.phase_g.p3_max_mult, reg_m)),
        cfg_.phase_g.p3_q_base * 0.80,
        cfg_.phase_g.p3_q_base * cfg_.phase_g.p3_max_mult
    );

    for (int s = 0; s < kHorizonSteps; ++s) {
        for (int k = 0; k < 4; ++k) out.cov_xy[s * 4 + k] = cov[s * 4 + k] * u2;
        out.p3_radii[s] = q_p3 * cfg_.phase_g.cleaveland_w_h[s];
        out.ellipses_p3[s] = cov_to_ellipse(&out.cov_xy[s * 4], out.p3_radii[s]);
    }
}

VesselPredictionResult TrajectoryPredictor::assemble_from_components(
    const EstimatedVesselState& est,
    const NeuralInputWindow& win,
    const Trajectory120& cv,
    const Trajectory120& ctrv,
    const Trajectory120& cacc,
    const Trajectory120& phys,
    const Trajectory120& a5_relax_traj,
    const Trajectory120& a5_primary_traj,
    const std::array<double, 24>& b3_weights,
    const Cov2x2_120* precomputed_het_cov,
    double ood_dk,
    double ood_gate,
    bool ood_abstain,
    uint32_t extra_validity_bits,
    const Controls120* c4_fc4,
    const C4EventIntent* steering_intent,
    const char* executed_model_name
) const {
    VesselPredictionResult res;
    res.vessel_id = 0;
    res.is_ownship = 1;
    res.valid = est.initialized;
    res.risk_tier = RiskTier::CRITICAL;
    res.validity_bits = extra_validity_bits;
    const bool has_griffith_cfg = (std::strncmp(executed_model_name, "GRIFFITH_", 9) == 0);
    const bool has_v4_cfg = (std::strncmp(executed_model_name, "V4_", 3) == 0);
    copy_str_field(
        res.configured_model, sizeof(res.configured_model),
        has_griffith_cfg ? "GRIFFITH_1.0" : (has_v4_cfg ? "V4_B3_Causal_Full_C4_TCN_Ens3" : "Open_Baseline_PH_B3")
    );
    copy_str_field(res.requested_model, sizeof(res.requested_model), executed_model_name);
    if (steering_intent) res.steering_intent = *steering_intent;
    if (!est.initialized) {
        res.validity_bits |= ValidityBit::STALE_OUTPUT;
        copy_str_field(res.executed_model, sizeof(res.executed_model), "NONE_UNINITIALIZED");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "NONE");
        copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "WARMUP_UNINITIALIZED");
        return res;
    }

    if (est.health.gnss_denied_mode) res.validity_bits |= ValidityBit::GNSS_UNAVAILABLE;
    if (est.health.gnss_corrupted_active) res.validity_bits |= ValidityBit::GNSS_CORRUPTED_REJECTED;
    if (!est.health.radar_available) res.validity_bits |= ValidityBit::RADAR_UNAVAILABLE;
    if (est.health.sensor_disagreement) res.validity_bits |= ValidityBit::SENSOR_DISAGREEMENT;
    if (!est.darus_calibrated) res.validity_bits |= ValidityBit::UNCALIBRATED_VESSEL;

    res.ood_dk = ood_dk;
    res.ood_gate = ood_gate;
    res.neural_gate_weight = ood_gate;
    res.ood_abstain = ood_abstain ? 1 : 0;
    if (ood_abstain) res.validity_bits |= ValidityBit::OOD_ABSTAIN_ACTIVE;
    for (int i = 0; i < 24; ++i) res.b3_weights[i] = b3_weights[i];

    double sh[5]{};
    for (int h = 0; h < 4; ++h) {
        sh[0] += 0.25 * b3_weights[h * 6 + 0];
        sh[1] += 0.25 * b3_weights[h * 6 + 1];
        sh[2] += 0.25 * b3_weights[h * 6 + 2];
        sh[3] += 0.25 * b3_weights[h * 6 + 3];
        sh[4] += 0.25 * (b3_weights[h * 6 + 4] + b3_weights[h * 6 + 5]);
    }
    for (int i = 0; i < 5; ++i) res.b3_model_shares[i] = sh[i];
    double eff_ph_share = sh[4] * std::min(1.0, ood_gate / 0.15);

    double unc_scale = est.uncertainty_scale * (ood_abstain ? 1.25 : 1.0);
    if (res.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) unc_scale *= 1.15;

    auto set_deg_reason = [&]() {
        if (res.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "NEURAL_IPC_DOWN");
        } else if (ood_abstain || ood_gate < 0.05) {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "OOD_ABSTAIN_ACTIVE");
        } else if (est.health.gnss_denied_mode) {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "GNSS_DENIED_DR");
        } else if (est.health.gnss_corrupted_active || est.health.sensor_disagreement) {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "GNSS_QUARANTINED");
        } else if (!est.darus_calibrated) {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "UNCALIBRATED_VESSEL");
        } else {
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "NONE");
        }
    };
    set_deg_reason();

    if (ood_abstain || ood_gate < 0.05) {
        res.trajectory = phys;
        res.tier_used = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        res.dominant_contributor = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        res.neural_gate_weight = 0.0;
        copy_str_field(res.executed_model, sizeof(res.executed_model),
                       has_griffith_cfg ? "GRIFFITH_OOD_Abstain_Physics" : "V4_OOD_Abstain_Physics");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Calibrated_Physics_IMEX");
        copy_str_field(res.fallback_model, sizeof(res.fallback_model), "Calibrated_Physics_IMEX");
        populate_uncertainty(win, res.trajectory, unc_scale, ood_dk, false, res, c4_fc4);
    } else {
        res.trajectory = blend_b3({&cv, &ctrv, &cacc, &phys, &a5_relax_traj, &a5_primary_traj}, b3_weights);
        res.tier_used = PredictionTier::TIER4_HYBRID_PH_V3;
        copy_str_field(res.executed_model, sizeof(res.executed_model), executed_model_name);
        copy_str_field(res.fallback_model, sizeof(res.fallback_model), "none");
        if (eff_ph_share >= std::max({sh[0], sh[1], sh[2], sh[3]})) {
            res.dominant_contributor = PredictionTier::TIER4_HYBRID_PH_V3;
            copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), executed_model_name);
        } else if (sh[3] >= std::max({sh[0], sh[1], sh[2]})) {
            res.dominant_contributor = PredictionTier::TIER3_CALIBRATED_PHYSICS;
            copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Calibrated_Physics_IMEX");
        } else if (sh[1] >= sh[0]) {
            res.dominant_contributor = PredictionTier::TIER1_KINEMATIC_CTRV;
            copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Kinematic_CTRV");
        } else {
            res.dominant_contributor = PredictionTier::TIER0_KINEMATIC_CV;
            copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Kinematic_CV");
        }

        if (precomputed_het_cov != nullptr) {
            double u2 = unc_scale * unc_scale;
            const double d0_ref = std::max(1e-6, cfg_.a5_params.ood_gate.d0);
            double dk_n = ood_dk / d0_ref;
            double bt_n = win.backtest_err / std::max(1e-6, cfg_.phase_g.p3_ref_bt);
            double reg_m = 1.0 + cfg_.phase_g.p3_ood_slope * std::max(0.0, dk_n - 1.0)
                               + cfg_.phase_g.p3_bt_slope * std::max(0.0, bt_n - 1.25);
            double q_p3 = clamp_val(
                cfg_.phase_g.p3_q_base * std::max(1.0, std::min(cfg_.phase_g.p3_max_mult, reg_m)),
                cfg_.phase_g.p3_q_base * 0.80,
                cfg_.phase_g.p3_q_base * cfg_.phase_g.p3_max_mult
            );
            for (int s = 0; s < kHorizonSteps; ++s) {
                for (int k = 0; k < 4; ++k) res.cov_xy[s * 4 + k] = (*precomputed_het_cov)[s * 4 + k] * u2;
                res.p3_radii[s] = q_p3 * cfg_.phase_g.cleaveland_w_h[s];
                res.ellipses_p3[s] = cov_to_ellipse(&res.cov_xy[s * 4], res.p3_radii[s]);
            }
        } else {
            populate_uncertainty(win, res.trajectory, unc_scale, ood_dk, true, res, c4_fc4);
        }
    }
    return res;
}

VesselPredictionResult TrajectoryPredictor::predict_ownship(
    const EstimatedVesselState& est,
    const NeuralInputWindow& win,
    PredictionTier requested_tier,
    bool neural_available,
    uint32_t extra_validity_bits,
    const EncoderOutput* precomputed_enc
) const {
    VesselPredictionResult res;
    res.vessel_id = 0;
    res.is_ownship = 1;
    res.valid = est.initialized;
    res.risk_tier = RiskTier::CRITICAL;
    res.validity_bits = extra_validity_bits;
    const bool has_c4_ready = (neural_ != nullptr && neural_->c4_available());
    copy_str_field(
        res.configured_model, sizeof(res.configured_model),
        has_c4_ready ? "GRIFFITH_1.0" : ((neural_ != nullptr && neural_->is_ready()) ? "Open_Baseline_PH_B3" : "Calibrated_Physics_IMEX")
    );
    if (!est.initialized) {
        res.validity_bits |= ValidityBit::STALE_OUTPUT;
        copy_str_field(res.requested_model, sizeof(res.requested_model), "NONE");
        copy_str_field(res.executed_model, sizeof(res.executed_model), "NONE_UNINITIALIZED");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "NONE");
        copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "WARMUP_UNINITIALIZED");
        return res;
    }

    if (est.health.gnss_denied_mode) res.validity_bits |= ValidityBit::GNSS_UNAVAILABLE;
    if (est.health.gnss_corrupted_active) res.validity_bits |= ValidityBit::GNSS_CORRUPTED_REJECTED;
    if (!est.health.radar_available) res.validity_bits |= ValidityBit::RADAR_UNAVAILABLE;
    if (est.health.sensor_disagreement) res.validity_bits |= ValidityBit::SENSOR_DISAGREEMENT;
    if (!est.darus_calibrated) res.validity_bits |= ValidityBit::UNCALIBRATED_VESSEL;

    // Determine effective tier with automatic safety fallback
    PredictionTier eff_tier = requested_tier;
    if (!est.darus_calibrated && static_cast<int>(eff_tier) > static_cast<int>(PredictionTier::TIER2_COARSE_PHYSICS_MMG)) {
        eff_tier = PredictionTier::TIER1_KINEMATIC_CTRV;
    }
    if (eff_tier == PredictionTier::TIER4_HYBRID_PH_V3 && (!neural_available || !neural_ || !neural_->is_ready())) {
        eff_tier = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        res.validity_bits |= ValidityBit::NEURAL_SERVICE_DOWN;
    }

    double unc_scale = est.uncertainty_scale;
    if (res.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) {
        unc_scale *= 1.15;
    }

    if (eff_tier == PredictionTier::TIER4_HYBRID_PH_V3) {
        auto cv = run_const_vel(win);
        auto ctrv = run_ctrv(win);
        auto cacc = run_const_accel(win);
        auto phys = run_pure_physics(win, false, nullptr);
        double ood_dk = 0.0, ood_gate = 1.0;
        bool ood_abs = false, ens3_used = false;
        Controls120 c4_fc4{};
        C4EventIntent ev_intent{};
        bool has_c4 = neural_->run_c4_steering(win, c4_fc4, ev_intent);
        auto a5_relax = run_a5_hybrid_seed(0, win, false, nullptr, ood_dk, ood_gate, ood_abs, precomputed_enc);
        Trajectory120 a5_primary = has_c4
            ? run_c4_ens3_hybrid(win, c4_fc4, false, ood_dk, ood_gate, ood_abs, ens3_used)
            : a5_relax;
        auto gf = extract_causal_gating_features(
            win.x0, win.ctrl0, win.backtest_err, win.ar0_abs,
            ood_dk, cfg_.a5_params.ood_gate.d0, win.wind_valid, 180.0,
            est.darus_calibrated != 0, false
        );
        auto b3w = neural_->run_b3_gating(gf, false);
        const char* exec_name = has_c4
            ? (ens3_used ? "GRIFFITH_B3_Causal_Ens3" : "GRIFFITH_B3_Causal_C4_TCN")
            : "Open_Baseline_PH_B3";
        return assemble_from_components(
            est, win, cv, ctrv, cacc, phys, a5_relax, a5_primary, b3w, nullptr,
            ood_dk, ood_gate, ood_abs, res.validity_bits, has_c4 ? &c4_fc4 : nullptr,
            has_c4 ? &ev_intent : nullptr, exec_name
        );
    } else if (eff_tier == PredictionTier::TIER3_CALIBRATED_PHYSICS) {
        res.trajectory = run_pure_physics(win, false, nullptr);
        res.tier_used = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        res.dominant_contributor = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        res.b3_model_shares[3] = 1.0;
        copy_str_field(res.requested_model, sizeof(res.requested_model), "Calibrated_Physics_IMEX");
        copy_str_field(res.executed_model, sizeof(res.executed_model), "Calibrated_Physics_IMEX");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Calibrated_Physics_IMEX");
        if (res.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) {
            copy_str_field(res.fallback_model, sizeof(res.fallback_model), "Calibrated_Physics_IMEX");
            copy_str_field(res.degradation_reason, sizeof(res.degradation_reason), "NEURAL_IPC_DOWN");
        }
        populate_uncertainty(win, res.trajectory, unc_scale, 0.0, false, res);
    } else if (eff_tier == PredictionTier::TIER2_COARSE_PHYSICS_MMG) {
        res.trajectory = run_pure_physics(win, false, nullptr, 2.0);
        res.tier_used = PredictionTier::TIER2_COARSE_PHYSICS_MMG;
        res.dominant_contributor = PredictionTier::TIER2_COARSE_PHYSICS_MMG;
        res.b3_model_shares[3] = 1.0;
        copy_str_field(res.requested_model, sizeof(res.requested_model), "Coarse_Physics_MMG");
        copy_str_field(res.executed_model, sizeof(res.executed_model), "Coarse_Physics_MMG");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Coarse_Physics_MMG");
        populate_uncertainty(win, res.trajectory, unc_scale * 1.1, 0.0, false, res);
    } else if (eff_tier == PredictionTier::TIER1_KINEMATIC_CTRV) {
        res.trajectory = run_ctrv(win);
        res.tier_used = PredictionTier::TIER1_KINEMATIC_CTRV;
        res.dominant_contributor = PredictionTier::TIER1_KINEMATIC_CTRV;
        res.b3_model_shares[1] = 1.0;
        copy_str_field(res.requested_model, sizeof(res.requested_model), "Kinematic_CTRV");
        copy_str_field(res.executed_model, sizeof(res.executed_model), "Kinematic_CTRV");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Kinematic_CTRV");
        copy_str_field(res.degradation_reason, sizeof(res.degradation_reason),
                       est.darus_calibrated ? "WARMUP_RING_BUFFER" : "UNCALIBRATED_VESSEL");
        populate_uncertainty(win, res.trajectory, unc_scale * 1.2, 0.0, false, res);
    } else {
        res.trajectory = run_const_vel(win);
        res.tier_used = PredictionTier::TIER0_KINEMATIC_CV;
        res.dominant_contributor = PredictionTier::TIER0_KINEMATIC_CV;
        res.b3_model_shares[0] = 1.0;
        copy_str_field(res.requested_model, sizeof(res.requested_model), "Kinematic_CV");
        copy_str_field(res.executed_model, sizeof(res.executed_model), "Kinematic_CV");
        copy_str_field(res.actual_contributing_model, sizeof(res.actual_contributing_model), "Kinematic_CV");
        populate_uncertainty(win, res.trajectory, unc_scale * 1.3, 0.0, false, res);
    }
    return res;
}

VesselPredictionResult TrajectoryPredictor::predict_target(
    const TrafficVesselTelemetry& tgt,
    PredictionTier tier,
    RiskTier risk_tier,
    double issued_sim_time_s,
    uint64_t prediction_seq,
    double eval_cadence_hz
) const {
    VesselPredictionResult res;
    res.vessel_id = tgt.vessel_id;
    res.is_ownship = 0;
    res.is_shifted_cache = 0;
    res.valid = tgt.active;
    res.risk_tier = risk_tier;
    res.tier_used = tier;
    res.dominant_contributor = tier;
    res.issued_sim_time_s = (issued_sim_time_s > 0.0) ? issued_sim_time_s : tgt.timestamp_s;
    res.prediction_seq = prediction_seq;
    res.freshness_age_s = 0.0;
    res.eval_cadence_hz = eval_cadence_hz;
    if (!tgt.active) return res;

    // Suppress sub-noise yaw flicker so long-horizon target tracks don't amplify sensor jitter into wild circles
    double r_eff = (std::abs(tgt.state[5]) < 0.0022) ? 0.0 : tgt.state[5];
    if (tier == PredictionTier::TIER2_COARSE_PHYSICS_MMG || tier == PredictionTier::TIER3_CALIBRATED_PHYSICS || tier == PredictionTier::TIER4_HYBRID_PH_V3) {
        State6 x = tgt.state;
        x[5] = r_eff;
        double rps = std::max(0.5, tgt.state[3] * 0.45);
        double rud0 = clamp_val(-r_eff * 2.2, -0.26, 0.26);
        double dt = (tier == PredictionTier::TIER2_COARSE_PHYSICS_MMG) ? 1.0 : 0.5;
        int n_sub = (dt <= 0.5) ? 2 : 1;
        for (int s = 0; s < kHorizonSteps; ++s) {
            double rud = rud0 * std::exp(-static_cast<double>(s) / 45.0);
            for (int k = 0; k < n_sub; ++k) {
                x = mmg_rk4_step(mmg_traffic_, x, rud, rps, dt);
            }
            for (int c = 0; c < 6; ++c) res.trajectory[s * 6 + c] = x[c];
        }
    } else if (tier == PredictionTier::TIER1_KINEMATIC_CTRV) {
        double pe = tgt.state[0], pn = tgt.state[1], psi = tgt.state[2];
        Vec3 nu{tgt.state[3], tgt.state[4], r_eff};
        for (int s = 0; s < kHorizonSteps; ++s) {
            nu[2] = r_eff * std::exp(-static_cast<double>(s) / 60.0);
            se2_pose_step(pe, pn, psi, nu, nu, 1.0, false);
            res.trajectory[s * 6 + 0] = pe;
            res.trajectory[s * 6 + 1] = pn;
            res.trajectory[s * 6 + 2] = psi;
            res.trajectory[s * 6 + 3] = nu[0];
            res.trajectory[s * 6 + 4] = nu[1];
            res.trajectory[s * 6 + 5] = nu[2];
        }
    } else {
        auto v_en = body_to_earth_vel({tgt.state[3], tgt.state[4]}, tgt.state[2]);
        for (int s = 0; s < kHorizonSteps; ++s) {
            double t = static_cast<double>(s + 1);
            res.trajectory[s * 6 + 0] = tgt.state[0] + v_en[0] * t;
            res.trajectory[s * 6 + 1] = tgt.state[1] + v_en[1] * t;
            res.trajectory[s * 6 + 2] = tgt.state[2];
            res.trajectory[s * 6 + 3] = tgt.state[3];
            res.trajectory[s * 6 + 4] = tgt.state[4];
            res.trajectory[s * 6 + 5] = 0.0;
        }
    }

    for (int s = 0; s < kHorizonSteps; ++s) {
        double sig = tgt.pos_std_m + 0.55 * (s + 1);
        double var = sig * sig;
        res.cov_xy[s * 4 + 0] = var;
        res.cov_xy[s * 4 + 3] = var;
        res.p3_radii[s] = 1.8;
        res.ellipses_p3[s] = {1.8 * sig, 1.8 * sig, 0.0, kPi * 3.24 * var};
    }
    return res;
}

VesselPredictionResult TrajectoryPredictor::advance_cached_prediction(
    const VesselPredictionResult& prev_pred,
    const TrafficVesselTelemetry& cur_tgt,
    double cur_sim_time_s,
    RiskTier effective_risk,
    PredictionTier active_tier,
    double eval_cadence_hz
) {
    VesselPredictionResult out = prev_pred;
    out.is_shifted_cache = 1;
    out.risk_tier = effective_risk;
    out.tier_used = active_tier;
    out.eval_cadence_hz = eval_cadence_hz;
    out.freshness_age_s = std::max(0.0, cur_sim_time_s - prev_pred.issued_sim_time_s);
    if (!prev_pred.valid || !cur_tgt.active) return out;

    // Interpolate and time-shift cached trajectory forward by elapsed seconds so root never lags behind vessel hull
    double shift = out.freshness_age_s;
    int s_lo = std::min(kHorizonSteps - 2, std::max(0, static_cast<int>(std::floor(shift))));
    double frac = clamp_val(shift - static_cast<double>(s_lo), 0.0, 1.0);
    double pred_root_e = prev_pred.trajectory[s_lo * 6 + 0] * (1.0 - frac) +
                         prev_pred.trajectory[(s_lo + 1) * 6 + 0] * frac;
    double pred_root_n = prev_pred.trajectory[s_lo * 6 + 1] * (1.0 - frac) +
                         prev_pred.trajectory[(s_lo + 1) * 6 + 1] * frac;
    double de_corr = cur_tgt.state[0] - pred_root_e;
    double dn_corr = cur_tgt.state[1] - pred_root_n;

    for (int s = 0; s < kHorizonSteps; ++s) {
        double src_t = static_cast<double>(s) + shift;
        if (src_t < static_cast<double>(kHorizonSteps - 1)) {
            int i0 = std::max(0, static_cast<int>(std::floor(src_t)));
            int i1 = std::min(kHorizonSteps - 1, i0 + 1);
            double a = src_t - static_cast<double>(i0);
            for (int c = 0; c < 6; ++c) {
                if (c == 2) {
                    out.trajectory[s * 6 + 2] = wrap_pi(prev_pred.trajectory[i0 * 6 + 2] +
                        wrap_pi(prev_pred.trajectory[i1 * 6 + 2] - prev_pred.trajectory[i0 * 6 + 2]) * a);
                } else {
                    out.trajectory[s * 6 + c] = prev_pred.trajectory[i0 * 6 + c] * (1.0 - a) +
                                                prev_pred.trajectory[i1 * 6 + c] * a;
                }
            }
            // Pin root cleanly while blending smoothly back to cached full trajectory
            double w_pin = std::exp(-static_cast<double>(s + 1) / 8.0);
            out.trajectory[s * 6 + 0] += de_corr * w_pin;
            out.trajectory[s * 6 + 1] += dn_corr * w_pin;
        } else {
            // Tail beyond shifted horizon extrapolates cleanly at final predicted velocity
            double ref_e = out.trajectory[(s > 0 ? s - 1 : 0) * 6 + 0];
            double ref_n = out.trajectory[(s > 0 ? s - 1 : 0) * 6 + 1];
            double ref_psi = prev_pred.trajectory[(kHorizonSteps - 1) * 6 + 2];
            double ref_u = prev_pred.trajectory[(kHorizonSteps - 1) * 6 + 3];
            double ref_v = prev_pred.trajectory[(kHorizonSteps - 1) * 6 + 4];
            auto ven = body_to_earth_vel({ref_u, ref_v}, ref_psi);
            out.trajectory[s * 6 + 0] = ref_e + ven[0];
            out.trajectory[s * 6 + 1] = ref_n + ven[1];
            out.trajectory[s * 6 + 2] = ref_psi;
            out.trajectory[s * 6 + 3] = ref_u;
            out.trajectory[s * 6 + 4] = ref_v;
            out.trajectory[s * 6 + 5] = 0.0;
        }
    }
    return out;
}

double TrajectoryPredictor::trajectory_continuity_rmse_m(
    const VesselPredictionResult& prev_pred,
    double dt_elapsed_s,
    const VesselPredictionResult& cur_pred
) {
    if (!prev_pred.valid || !cur_pred.valid) return 0.0;
    double sq_sum = 0.0;
    int cnt = 0;
    // Compare prev_pred evaluated at (t + dt_elapsed) vs cur_pred evaluated at t
    for (int t_cur = 2; t_cur < 100; t_cur += 4) {
        double t_prev = static_cast<double>(t_cur) + dt_elapsed_s;
        int i0 = static_cast<int>(std::floor(t_prev));
        int i1 = i0 + 1;
        if (i0 < 0 || i1 >= kHorizonSteps) continue;
        double a = t_prev - static_cast<double>(i0);
        double pe = prev_pred.trajectory[i0 * 6 + 0] * (1.0 - a) + prev_pred.trajectory[i1 * 6 + 0] * a;
        double pn = prev_pred.trajectory[i0 * 6 + 1] * (1.0 - a) + prev_pred.trajectory[i1 * 6 + 1] * a;
        double ce = cur_pred.trajectory[t_cur * 6 + 0];
        double cn = cur_pred.trajectory[t_cur * 6 + 1];
        double d2 = (pe - ce) * (pe - ce) + (pn - cn) * (pn - cn);
        sq_sum += d2;
        ++cnt;
    }
    return (cnt > 0) ? std::sqrt(sq_sum / static_cast<double>(cnt)) : 0.0;
}

}  // namespace nereus_rt
