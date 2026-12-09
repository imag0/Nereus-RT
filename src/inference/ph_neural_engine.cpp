#include "nereus_rt/inference.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace nereus_rt {
namespace {

inline float fast_tanhf(float x) {
    return std::tanh(x);
}

inline float fast_sigmoidf(float x) {
    if (x >= 0.0f) {
        float e = std::exp(-x);
        return 1.0f / (1.0f + e);
    }
    float e = std::exp(x);
    return e / (1.0f + e);
}

inline float softplusf_stable(float x) {
    if (x > 20.0f) return x;
    if (x < -20.0f) return std::exp(x);
    return std::log1p(std::exp(x));
}

inline void linear_forward(
    const float* x,
    int in_dim,
    const TensorView& W,  // [out_dim, in_dim]
    const TensorView& b,  // [out_dim]
    float* out,
    int out_dim,
    bool apply_tanh = false
) {
    for (int o = 0; o < out_dim; ++o) {
        const float* w_row = W.data + static_cast<size_t>(o) * in_dim;
        float acc = b.data[o];
        for (int i = 0; i < in_dim; ++i) {
            acc += w_row[i] * x[i];
        }
        out[o] = apply_tanh ? fast_tanhf(acc) : acc;
    }
}

void softmax_inplace(float* x, int n) {
    float mx = x[0];
    for (int i = 1; i < n; ++i) mx = std::max(mx, x[i]);
    float sum = 0.0f;
    for (int i = 0; i < n; ++i) {
        x[i] = std::exp(x[i] - mx);
        sum += x[i];
    }
    float inv = 1.0f / std::max(1e-12f, sum);
    for (int i = 0; i < n; ++i) x[i] *= inv;
}

}  // namespace

bool PhNeuralEngine::initialize(const std::string& nrtw_path, const RuntimeModelConfig& cfg) {
    ood_gate_.configure(cfg.a5_params.ood_gate);
    if (!weights_.load_from_file(nrtw_path)) {
        ready_ = false;
        return false;
    }

    auto load_a5_seed = [&](A5SeedViews& sv, const std::string& p) -> bool {
        if (!weights_.has(p + "enc.fast.conv.weight")) return false;
        const char* br_names[4] = {"fast", "maneuver", "momentum", "persistent"};
        for (int i = 0; i < 4; ++i) {
            std::string bp = p + "enc." + br_names[i];
            sv.branches[i].conv_w = weights_.get(bp + ".conv.weight");
            sv.branches[i].conv_b = weights_.get(bp + ".conv.bias");
            sv.branches[i].gru_w = weights_.get(bp + ".gru.W");
            sv.branches[i].gru_r = weights_.get(bp + ".gru.R");
            sv.branches[i].gru_b = weights_.get(bp + ".gru.B");
            sv.branches[i].proj_w = weights_.get(bp + ".proj.weight");
            sv.branches[i].proj_b = weights_.get(bp + ".proj.bias");
        }
        sv.br_gates_w = weights_.get(p + "enc.branch_gates.weight");
        sv.br_gates_b = weights_.get(p + "enc.branch_gates.bias");
        sv.rad_proj_w = weights_.get(p + "enc.radar_proj.weight");
        sv.rad_proj_b = weights_.get(p + "enc.radar_proj.bias");
        sv.fusion_w = weights_.get(p + "enc.fusion.weight");
        sv.fusion_b = weights_.get(p + "enc.fusion.bias");
        sv.ctrl_relax_w = weights_.get(p + "enc.ctrl_relax.weight");
        sv.ctrl_relax_b = weights_.get(p + "enc.ctrl_relax.bias");

        sv.res_t0_w = weights_.get(p + "res.trunk.0.weight");
        sv.res_t0_b = weights_.get(p + "res.trunk.0.bias");
        sv.res_t2_w = weights_.get(p + "res.trunk.2.weight");
        sv.res_t2_b = weights_.get(p + "res.trunk.2.bias");
        sv.res_j_w = weights_.get(p + "res.j_head.weight");
        sv.res_j_b = weights_.get(p + "res.j_head.bias");
        sv.res_l_w = weights_.get(p + "res.l_head.weight");
        sv.res_l_b = weights_.get(p + "res.l_head.bias");
        sv.res_g_w = weights_.get(p + "res.g_act_head.weight");
        sv.res_g_b = weights_.get(p + "res.g_act_head.bias");
        sv.res_e_w = weights_.get(p + "res.env_head.weight");
        sv.res_e_b = weights_.get(p + "res.env_head.bias");
        return true;
    };

    const char* seed_prefixes[3] = {"", "a5_s42.", "a5_s101."};
    for (int s = 0; s < 3; ++s) {
        seed_ready_[s] = load_a5_seed(seeds_[s], seed_prefixes[s]);
    }
    if (!seed_ready_[0]) {
        ready_ = false;
        return false;
    }

    b3_0_w_ = weights_.get("b3.net.0.weight");
    b3_0_b_ = weights_.get("b3.net.0.bias");
    b3_2_w_ = weights_.get("b3.net.2.weight");
    b3_2_b_ = weights_.get("b3.net.2.bias");
    b3_4_w_ = weights_.get("b3.net.4.weight");
    b3_4_b_ = weights_.get("b3.net.4.bias");

    b3_op_ready_ = weights_.has("b3_op.net.0.weight");
    if (b3_op_ready_) {
        b3_op_0_w_ = weights_.get("b3_op.net.0.weight");
        b3_op_0_b_ = weights_.get("b3_op.net.0.bias");
        b3_op_2_w_ = weights_.get("b3_op.net.2.weight");
        b3_op_2_b_ = weights_.get("b3_op.net.2.bias");
        b3_op_4_w_ = weights_.get("b3_op.net.4.weight");
        b3_op_4_b_ = weights_.get("b3_op.net.4.bias");
    }

    het_0_w_ = weights_.get("het.net.0.weight");
    het_0_b_ = weights_.get("het.net.0.bias");
    het_2_w_ = weights_.get("het.net.2.weight");
    het_2_b_ = weights_.get("het.net.2.bias");
    het_4_w_ = weights_.get("het.net.4.weight");
    het_4_b_ = weights_.get("het.net.4.bias");
    het_interp_ = weights_.get("het.interp_mat");

    c4_ready_ = weights_.has("c4_tcn.in_proj.weight");
    if (c4_ready_) {
        c4_in_w_ = weights_.get("c4_tcn.in_proj.weight");
        c4_in_b_ = weights_.get("c4_tcn.in_proj.bias");
        auto pack_k = [](const TensorView& W, std::array<float, 3 * 48 * 48>& dst) {
            for (int tap = 0; tap < 3; ++tap) {
                for (int o = 0; o < 48; ++o) {
                    for (int ic = 0; ic < 48; ++ic) {
                        dst[(tap * 48 + o) * 48 + ic] = W.data[(o * 48 + ic) * 3 + tap];
                    }
                }
            }
        };
        for (int b = 0; b < 6; ++b) {
            std::string bp = "c4_tcn.b" + std::to_string(b);
            c4_blocks_[b].c1_w = weights_.get(bp + ".c1.weight");
            c4_blocks_[b].c1_b = weights_.get(bp + ".c1.bias");
            c4_blocks_[b].c2_w = weights_.get(bp + ".c2.weight");
            c4_blocks_[b].c2_b = weights_.get(bp + ".c2.bias");
            pack_k(c4_blocks_[b].c1_w, c4_blocks_[b].c1_k);
            pack_k(c4_blocks_[b].c2_w, c4_blocks_[b].c2_k);
        }
        c4_prop0_w_ = weights_.get("c4_tcn.prop.0.weight");
        c4_prop0_b_ = weights_.get("c4_tcn.prop.0.bias");
        c4_prop2_w_ = weights_.get("c4_tcn.prop.2.weight");
        c4_prop2_b_ = weights_.get("c4_tcn.prop.2.bias");
        c4_az0_w_ = weights_.get("c4_tcn.az.0.weight");
        c4_az0_b_ = weights_.get("c4_tcn.az.0.bias");
        c4_az2_w_ = weights_.get("c4_tcn.az.2.weight");
        c4_az2_b_ = weights_.get("c4_tcn.az.2.bias");
        c4_evt_w_ = weights_.get("c4_tcn.ev_trunk.weight");
        c4_evt_b_ = weights_.get("c4_tcn.ev_trunk.bias");
        c4_evo_w_ = weights_.get("c4_tcn.ev_out.weight");
        c4_evo_b_ = weights_.get("c4_tcn.ev_out.bias");
    }

    e4_ready_ = weights_.has("e4_op.net.0.weight");
    if (e4_ready_) {
        e4_0_w_ = weights_.get("e4_op.net.0.weight");
        e4_0_b_ = weights_.get("e4_op.net.0.bias");
        e4_2_w_ = weights_.get("e4_op.net.2.weight");
        e4_2_b_ = weights_.get("e4_op.net.2.bias");
        e4_4_w_ = weights_.get("e4_op.net.4.weight");
        e4_4_b_ = weights_.get("e4_op.net.4.bias");
        e4_mu_ = weights_.get("e4_op.norm_mu");
        e4_sd_ = weights_.get("e4_op.norm_sd");
        e4_basis_ = weights_.get("e4_op.basis_substeps");
    }

    ready_ = true;
    return true;
}

void PhNeuralEngine::run_branch(const A5SeedViews& sv, int br_idx, const float* in_tc, int T, float out12[12]) const {
    const auto& br = sv.branches[br_idx];
    constexpr int C_in = 8;
    constexpr int H = 12;

    // 1. Conv1d(in=8, out=12, kernel=3, padding=1) + tanh
    // PyTorch conv weight shape: [out_ch=12, in_ch=8, k=3], input is [T, 8]
    for (int t = 0; t < T; ++t) {
        for (int o = 0; o < H; ++o) {
            float acc = br.conv_b.data[o];
            for (int c = 0; c < C_in; ++c) {
                const float* wk = br.conv_w.data + (o * C_in + c) * 3;
                float x_m1 = (t > 0) ? in_tc[(t - 1) * C_in + c] : 0.0f;
                float x_0 = in_tc[t * C_in + c];
                float x_p1 = (t + 1 < T) ? in_tc[(t + 1) * C_in + c] : 0.0f;
                acc += wk[0] * x_m1 + wk[1] * x_0 + wk[2] * x_p1;
            }
            conv_buf_[t * H + o] = fast_tanhf(acc);
        }
    }

    // 2. GRU(in=12, hidden=12, linear_before_reset=1), ONNX gate order [z, r, n]
    float h_prev[H]{};
    float h_cur[H]{};
    float mean_out[H]{};
    const float* W = br.gru_w.data;  // [36, 12]
    const float* R = br.gru_r.data;  // [36, 12]
    const float* B = br.gru_b.data;  // [72]: b_i[0..35], b_h[36..71]

    for (int t = 0; t < T; ++t) {
        const float* x_t = &conv_buf_[t * H];
        float wx[3 * H]{};
        float rh[3 * H]{};
        for (int g = 0; g < 3 * H; ++g) {
            float sx = B[g];
            float sr = B[3 * H + g];
            const float* wg = W + g * H;
            const float* rg = R + g * H;
            for (int i = 0; i < H; ++i) {
                sx += wg[i] * x_t[i];
                sr += rg[i] * h_prev[i];
            }
            wx[g] = sx;
            rh[g] = sr;
        }
        for (int i = 0; i < H; ++i) {
            float z = fast_sigmoidf(wx[i] + rh[i]);
            float r = fast_sigmoidf(wx[H + i] + rh[H + i]);
            float n = fast_tanhf(wx[2 * H + i] + r * rh[2 * H + i]);
            float h_next = (1.0f - z) * n + z * h_prev[i];
            h_cur[i] = h_next;
            mean_out[i] += h_next;
        }
        std::memcpy(h_prev, h_cur, sizeof(h_prev));
    }

    float inv_t = 1.0f / static_cast<float>(T);
    float pooled[24];
    for (int i = 0; i < H; ++i) {
        pooled[i] = h_cur[i];
        pooled[H + i] = mean_out[i] * inv_t;
    }

    linear_forward(pooled, 24, br.proj_w, br.proj_b, out12, H, true);
}

EncoderOutput PhNeuralEngine::run_encoder_seed(int seed_idx, const NeuralInputWindow& win) const {
    EncoderOutput out;
    if (!ready_ || seed_idx < 0 || seed_idx >= 3 || !seed_ready_[seed_idx]) return out;
    const auto& sv = seeds_[seed_idx];

    float br_feats[4][12]{};
    run_branch(sv, 0, win.ms_fast.data(), 10, br_feats[0]);
    run_branch(sv, 1, win.ms_maneuver.data(), 30, br_feats[1]);
    run_branch(sv, 2, win.ms_momentum.data(), 30, br_feats[2]);
    run_branch(sv, 3, win.ms_persistent.data(), 60, br_feats[3]);

    float gate_in[52]{};
    for (int b = 0; b < 4; ++b) {
        float av = std::max(0.0f, std::min(1.0f, win.ms_avail[b]));
        for (int i = 0; i < 12; ++i) {
            br_feats[b][i] *= av;
            gate_in[b * 12 + i] = br_feats[b][i];
        }
        gate_in[48 + b] = win.ms_avail[b];
    }

    float attn[4]{};
    linear_forward(gate_in, 52, sv.br_gates_w, sv.br_gates_b, attn, 4, false);
    softmax_inplace(attn, 4);

    float fusion_in[56]{};
    for (int b = 0; b < 4; ++b) {
        out.branch_attn[b] = static_cast<double>(attn[b]);
        float w = attn[b] * 4.0f;
        for (int i = 0; i < 12; ++i) {
            fusion_in[b * 12 + i] = br_feats[b][i] * w;
        }
    }

    float rad_zero[6]{};
    float rad_h[8]{};
    linear_forward(rad_zero, 6, sv.rad_proj_w, sv.rad_proj_b, rad_h, 8, true);
    for (int i = 0; i < 8; ++i) fusion_in[48 + i] = rad_h[i];

    linear_forward(fusion_in, 56, sv.fusion_w, sv.fusion_b, out.latent.data(), 16, true);

    float relax_in[20]{};
    for (int i = 0; i < 16; ++i) relax_in[i] = out.latent[i];
    relax_in[16] = static_cast<float>(std::sin(win.ctrl0[2]));
    relax_in[17] = static_cast<float>(std::sin(win.ctrl0[3]));
    relax_in[18] = static_cast<float>(win.ctrl0[0] / 0.6);
    relax_in[19] = static_cast<float>(win.x0[5] / 0.1);

    float raw_rel[2]{};
    linear_forward(relax_in, 20, sv.ctrl_relax_w, sv.ctrl_relax_b, raw_rel, 2, false);
    out.s_turn = 25.0 + 115.0 * sigmoid_val(static_cast<double>(raw_rel[0]));
    out.tau_w = 8.0 + 22.0 * sigmoid_val(static_cast<double>(raw_rel[1]));
    return out;
}

ResidualForceOutput PhNeuralEngine::run_residual_seed(
    int seed_idx,
    const Vec3& nu,
    double psi,
    const Control4& ctrl_eff,
    const Vec3& d_s,
    const Vec2& wind_en,
    double wind_valid,
    double t_frac,
    const std::array<float, 16>& latent,
    double ood_gate
) const {
    ResidualForceOutput out;
    if (!ready_ || seed_idx < 0 || seed_idx >= 3 || !seed_ready_[seed_idx]) return out;
    const auto& sv = seeds_[seed_idx];

    const float s_nu[3] = {8.0f, 2.0f, 0.22f};
    const float inv_s_nu[3] = {0.125f, 0.5f, 1.0f / 0.22f};
    const float d_max[3] = {250000.0f, 800000.0f, 12000000.0f};
    const float act_scale[3] = {35000.0f, 150000.0f, 2200000.0f};
    const float env_scale[3] = {40000.0f, 120000.0f, 1800000.0f};
    const float p0 = 240000.0f;
    const float j_bound = 1.5f;
    const float r_bound = 2.0f;

    float u = static_cast<float>(nu[0]);
    float v = static_cast<float>(nu[1]);
    float r = static_cast<float>(nu[2]);
    float delta = static_cast<float>(ctrl_eff[0]);
    float rps = static_cast<float>(ctrl_eff[1]);
    float az_l = static_cast<float>(ctrl_eff[2]);
    float az_r = static_cast<float>(ctrl_eff[3]);
    float az_m = 0.5f * (az_l + az_r);

    float s_psi = static_cast<float>(std::sin(psi));
    float c_psi = static_cast<float>(std::cos(psi));
    float wv = static_cast<float>(wind_valid);
    float wb_u = (static_cast<float>(wind_en[0]) * s_psi + static_cast<float>(wind_en[1]) * c_psi) * (wv / 15.0f);
    float wb_v = (static_cast<float>(wind_en[0]) * c_psi - static_cast<float>(wind_en[1]) * s_psi) * (wv / 15.0f);

    float u_n = u / s_nu[0];
    float v_n = v / s_nu[1];
    float r_n = r / s_nu[2];
    float rps_n = rps / 45.0f;
    float speed_n = std::sqrt(u * u + v * v + 1e-8f) / 10.0f;

    float z[41]{
        u_n, v_n, r_n,
        u_n * std::abs(u_n), v_n * std::abs(v_n), r_n * std::abs(r_n),
        u_n * v_n, u_n * r_n, v_n * r_n,
        rps_n, std::sin(az_l), std::cos(az_l), std::sin(az_r), std::cos(az_r), delta / 0.6f,
        wb_u, wb_v, wv, static_cast<float>(t_frac), speed_n, 0.0f, 0.0f,
        static_cast<float>(d_s[0]) / d_max[0],
        static_cast<float>(d_s[1]) / d_max[1],
        static_cast<float>(d_s[2]) / d_max[2],
    };
    for (int i = 0; i < 16; ++i) z[25 + i] = latent[i];

    float act_basis[4] = {
        rps_n * std::abs(rps_n) * std::cos(az_m),
        rps_n * std::abs(rps_n) * std::sin(az_m),
        rps_n * std::sin(az_l - az_r),
        speed_n * delta / 0.6f,
    };

    float env_in[23]{wb_u, wb_v, wv, z[22], z[23], z[24]};
    for (int i = 0; i < 16; ++i) env_in[6 + i] = latent[i];
    env_in[22] = 0.0f;

    float h0[56], h1[56];
    linear_forward(z, 41, sv.res_t0_w, sv.res_t0_b, h0, 56, true);
    linear_forward(h0, 56, sv.res_t2_w, sv.res_t2_b, h1, 56, true);

    float gate = static_cast<float>(ood_gate);
    float sqrt_gate = std::sqrt(std::max(0.0f, gate));
    float q[3] = {u * inv_s_nu[0], v * inv_s_nu[1], r * inv_s_nu[2]};

    // Actuator port
    float g_act_raw[12];
    linear_forward(h1, 56, sv.res_g_w, sv.res_g_b, g_act_raw, 12, true);
    for (int i = 0; i < 3; ++i) {
        float acc = 0.0f;
        for (int j = 0; j < 4; ++j) acc += g_act_raw[i * 4 + j] * act_basis[j];
        out.tau_act_corr[i] = static_cast<double>(act_scale[i] * acc * gate);
    }

    // Environmental port (masked strictly by wind_valid so bias never leaks when wind_valid == 0)
    float env_raw[3];
    linear_forward(env_in, 23, sv.res_e_w, sv.res_e_b, env_raw, 3, true);
    for (int i = 0; i < 3; ++i) {
        out.tau_env_corr[i] = static_cast<double>(env_scale[i] * env_raw[i] * gate * wv);
    }

    // Skew-symmetric Port-Hamiltonian gyroscopic matrix J_q
    float j_raw[3];
    linear_forward(h1, 56, sv.res_j_w, sv.res_j_b, j_raw, 3, true);
    float ja = j_bound * j_raw[0] * gate;
    float jb = j_bound * j_raw[1] * gate;
    float jc = j_bound * j_raw[2] * gate;
    float jq_q[3] = {
        ja * q[1] + jb * q[2],
        -ja * q[0] + jc * q[2],
        -jb * q[0] - jc * q[1],
    };

    // Cholesky lower-triangular strictly dissipative R_q = L_q * L_q^T
    float l_raw[6];
    linear_forward(h1, 56, sv.res_l_w, sv.res_l_b, l_raw, 6, false);
    float d0 = r_bound * softplusf_stable(l_raw[0] - 2.0f) * sqrt_gate;
    float d1 = r_bound * softplusf_stable(l_raw[1] - 2.0f) * sqrt_gate;
    float d2 = r_bound * softplusf_stable(l_raw[2] - 2.0f) * sqrt_gate;
    float l10 = r_bound * fast_tanhf(l_raw[3]) * sqrt_gate;
    float l20 = r_bound * fast_tanhf(l_raw[4]) * sqrt_gate;
    float l21 = r_bound * fast_tanhf(l_raw[5]) * sqrt_gate;

    // L^T q = [d0*q0 + l10*q1 + l20*q2, d1*q1 + l21*q2, d2*q2], then R q = L (L^T q)
    float ltq0 = d0 * q[0] + l10 * q[1] + l20 * q[2];
    float ltq1 = d1 * q[1] + l21 * q[2];
    float ltq2 = d2 * q[2];
    float rq_q[3] = {
        d0 * ltq0,
        l10 * ltq0 + d1 * ltq1,
        l20 * ltq0 + l21 * ltq1 + d2 * ltq2,
    };

    for (int i = 0; i < 3; ++i) {
        double tp = static_cast<double>(p0 * (jq_q[i] - rq_q[i]) * inv_s_nu[i]);
        out.tau_passive[i] = tp;
        out.total_explicit_force[i] = tp + out.tau_act_corr[i] + out.tau_env_corr[i];
        out.res_power_w += nu[i] * tp;
    }
    return out;
}

std::array<double, 24> PhNeuralEngine::run_b3_gating(const std::array<double, 12>& g_feats, bool operational) const {
    std::array<double, 24> w{};
    if (!ready_) {
        for (int h = 0; h < 4; ++h) w[h * 6 + 3] = 1.0;  // pure_physics fallback
        return w;
    }
    const TensorView& w0 = (operational && b3_op_ready_) ? b3_op_0_w_ : b3_0_w_;
    const TensorView& b0 = (operational && b3_op_ready_) ? b3_op_0_b_ : b3_0_b_;
    const TensorView& w2 = (operational && b3_op_ready_) ? b3_op_2_w_ : b3_2_w_;
    const TensorView& b2 = (operational && b3_op_ready_) ? b3_op_2_b_ : b3_2_b_;
    const TensorView& w4 = (operational && b3_op_ready_) ? b3_op_4_w_ : b3_4_w_;
    const TensorView& b4 = (operational && b3_op_ready_) ? b3_op_4_b_ : b3_4_b_;

    float x[12], h0[32], h1[32], logits[24];
    for (int i = 0; i < 12; ++i) x[i] = static_cast<float>(g_feats[i]);
    linear_forward(x, 12, w0, b0, h0, 32, true);
    linear_forward(h0, 32, w2, b2, h1, 32, true);
    linear_forward(h1, 32, w4, b4, logits, 24, false);

    bool cal = (g_feats[10] > 0.5);
    for (int h = 0; h < 4; ++h) {
        float* row = &logits[h * 6];
        if (!cal) {
            row[3] = -30.0f;
            row[4] = -30.0f;
            row[5] = -30.0f;
        }
        softmax_inplace(row, 6);
        for (int c = 0; c < 6; ++c) w[h * 6 + c] = static_cast<double>(row[c]);
    }
    return w;
}

bool PhNeuralEngine::run_c4_steering(
    const NeuralInputWindow& win,
    Controls120& out_fc4,
    C4EventIntent& out_intent
) const {
    if (!c4_ready_) return false;
    constexpr int T = 120;
    constexpr int C = 48;

    // 1. in_proj Conv1d(13 -> 48, k=1) + tanh
    for (int t = 0; t < T; ++t) {
        linear_forward(&win.hist_seq[t * 13], 13, c4_in_w_, c4_in_b_, &tcn_x_[t * C], C, true);
    }

    // 2. Six strictly causal dilated TCN residual blocks (dilations = 1, 2, 4, 8, 16, 32)
    auto causal_conv3 = [](const float* in_tc, const float* k_flat, const TensorView& b, int d, float* out_tc) {
        const float* k0_base = k_flat;
        const float* k1_base = k_flat + C * C;
        const float* k2_base = k_flat + 2 * C * C;
        for (int t = 0; t < T; ++t) {
            int t0 = t - 2 * d;
            int t1 = t - d;
            const float* x0 = (t0 >= 0) ? &in_tc[t0 * C] : nullptr;
            const float* x1 = (t1 >= 0) ? &in_tc[t1 * C] : nullptr;
            const float* x2 = &in_tc[t * C];
            for (int o = 0; o < C; ++o) {
                float acc = b.data[o];
                const float* w2 = k2_base + o * C;
                if (x0 && x1) {
                    const float* w0 = k0_base + o * C;
                    const float* w1 = k1_base + o * C;
                    for (int ic = 0; ic < C; ++ic) {
                        acc += w0[ic] * x0[ic] + w1[ic] * x1[ic] + w2[ic] * x2[ic];
                    }
                } else if (x1) {
                    const float* w1 = k1_base + o * C;
                    for (int ic = 0; ic < C; ++ic) {
                        acc += w1[ic] * x1[ic] + w2[ic] * x2[ic];
                    }
                } else {
                    for (int ic = 0; ic < C; ++ic) {
                        acc += w2[ic] * x2[ic];
                    }
                }
                out_tc[t * C + o] = fast_tanhf(acc);
            }
        }
    };

    const int dilations[6] = {1, 2, 4, 8, 16, 32};
    for (int b_i = 0; b_i < 6; ++b_i) {
        causal_conv3(tcn_x_.data(), c4_blocks_[b_i].c1_k.data(), c4_blocks_[b_i].c1_b, dilations[b_i], tcn_y_.data());
        causal_conv3(tcn_y_.data(), c4_blocks_[b_i].c2_k.data(), c4_blocks_[b_i].c2_b, dilations[b_i], tcn_z_.data());
        for (int k = 0; k < T * C; ++k) tcn_x_[k] += 0.5f * tcn_z_[k];
    }

    // 3. Masked pooling [h_last, masked_mean_last45, masked_mean_full] + c0_feature_vec[5] = 149D
    float sum_full = 0.0f, sum_rec = 0.0f;
    float mean_full[C]{}, mean_rec[C]{};
    for (int t = 0; t < T; ++t) {
        float m = win.hist_seq[t * 13 + 12];
        if (m <= 0.0f) continue;
        sum_full += m;
        const float* row = &tcn_x_[t * C];
        for (int c = 0; c < C; ++c) mean_full[c] += m * row[c];
        if (t >= T - 45) {
            sum_rec += m;
            for (int c = 0; c < C; ++c) mean_rec[c] += m * row[c];
        }
    }
    float inv_full = 1.0f / std::max(1.0f, sum_full);
    float inv_rec = 1.0f / std::max(1.0f, sum_rec);

    float ctx[149]{};
    for (int c = 0; c < C; ++c) {
        ctx[c] = tcn_x_[(T - 1) * C + c];
        ctx[C + c] = mean_rec[c] * inv_rec;
        ctx[2 * C + c] = mean_full[c] * inv_full;
    }
    ctx[144] = static_cast<float>(win.ctrl0[1] / 45.0);
    ctx[145] = static_cast<float>(std::sin(win.ctrl0[2]));
    ctx[146] = static_cast<float>(std::cos(win.ctrl0[2]));
    ctx[147] = static_cast<float>(std::sin(win.ctrl0[3]));
    ctx[148] = static_cast<float>(std::cos(win.ctrl0[3]));

    // 4. Split prop & azimuth heads + soft rate-limited delta integration
    float ph[48]{}, prop_raw[120]{};
    linear_forward(ctx, 149, c4_prop0_w_, c4_prop0_b_, ph, 48, true);
    linear_forward(ph, 48, c4_prop2_w_, c4_prop2_b_, prop_raw, 120, true);

    float ah[96]{}, az_raw[240]{};
    linear_forward(ctx, 149, c4_az0_w_, c4_az0_b_, ah, 96, true);
    linear_forward(ah, 96, c4_az2_w_, c4_az2_b_, az_raw, 240, true);

    double d_cur[3]{
        22.0 * static_cast<double>(prop_raw[0]),
        0.85 * static_cast<double>(az_raw[0]),
        0.85 * static_cast<double>(az_raw[1]),
    };
    const double max_step[3] = {1.5, 0.14, 0.14};
    double d_prev[3] = {d_cur[0], d_cur[1], d_cur[2]};
    for (int t = 0; t < T; ++t) {
        if (t > 0) {
            double raw[3] = {
                22.0 * static_cast<double>(prop_raw[t]),
                0.85 * static_cast<double>(az_raw[t * 2 + 0]),
                0.85 * static_cast<double>(az_raw[t * 2 + 1]),
            };
            for (int k = 0; k < 3; ++k) {
                double diff = raw[k] - d_prev[k];
                d_prev[k] = raw[k];
                d_cur[k] += max_step[k] * std::tanh(diff / max_step[k]);
            }
        }
        out_fc4[t * 4 + 0] = 0.0;
        out_fc4[t * 4 + 1] = clamp_val(win.ctrl0[1] + d_cur[0], 0.0, 50.0);
        out_fc4[t * 4 + 2] = wrap_pi(win.ctrl0[2] + d_cur[1]);
        out_fc4[t * 4 + 3] = wrap_pi(win.ctrl0[3] + d_cur[2]);
    }

    // 5. Event intent auxiliary head
    float eh[48]{}, ev_raw[7]{};
    linear_forward(ctx, 149, c4_evt_w_, c4_evt_b_, eh, 48, true);
    linear_forward(eh, 48, c4_evo_w_, c4_evo_b_, ev_raw, 7, false);
    float dprobs[3] = {ev_raw[4], ev_raw[5], ev_raw[6]};
    softmax_inplace(dprobs, 3);
    out_intent.valid = 1;
    out_intent.onset_prob = sigmoid_val(static_cast<double>(ev_raw[0]));
    out_intent.time_to_onset_s = 120.0 * sigmoid_val(static_cast<double>(ev_raw[1]));
    out_intent.magnitude_rad = static_cast<double>(softplusf_stable(ev_raw[2]));
    out_intent.duration_frac = sigmoid_val(static_cast<double>(ev_raw[3]));
    out_intent.dir_port_prob = static_cast<double>(dprobs[0]);
    out_intent.dir_steady_prob = static_cast<double>(dprobs[1]);
    out_intent.dir_stbd_prob = static_cast<double>(dprobs[2]);
    return true;
}

bool PhNeuralEngine::run_e4_op_modulations(
    const NeuralInputWindow& win,
    const Trajectory120& base_a5_op,
    const Controls120& fc_op,
    std::array<double, 180 * 12>& out_z_sub
) const {
    if (!e4_ready_) return false;
    double feats[117]{};

    // RidgeARMultiScale::_summary_features(hist_seq, ctrl0) -> 78 dims
    int off = 0;
    feats[off++] = 1.0;  // intercept
    for (int c = 0; c < 12; ++c) feats[off++] = static_cast<double>(win.hist_seq[119 * 13 + c]);  // last[12]

    auto masked_band = [&](int lo_from_end, int hi_from_end, double out12[12]) {
        std::fill(out12, out12 + 12, 0.0);
        int a = std::max(0, 120 - hi_from_end);
        int b = std::max(0, 120 - lo_from_end);
        if (b <= a) return;
        double denom = 0.0;
        for (int t = a; t < b; ++t) {
            double m = static_cast<double>(win.hist_seq[t * 13 + 12]);
            denom += m;
            for (int c = 0; c < 12; ++c) out12[c] += static_cast<double>(win.hist_seq[t * 13 + c]) * m;
        }
        double inv = 1.0 / std::max(1.0, denom);
        for (int c = 0; c < 12; ++c) out12[c] *= inv;
    };

    double b0_5[12]{}, b5_15[12]{}, b15_45[12]{}, b45_120[12]{}, b120_300[12]{};
    masked_band(0, 5, b0_5);
    masked_band(5, 15, b5_15);
    masked_band(15, 45, b15_45);
    masked_band(45, 120, b45_120);
    masked_band(120, 300, b120_300);

    for (int c = 0; c < 12; ++c) feats[off++] = b0_5[c];
    for (int c = 0; c < 12; ++c) feats[off++] = b0_5[c] - b5_15[c];
    for (int c = 0; c < 12; ++c) feats[off++] = b15_45[c];
    for (int c = 0; c < 12; ++c) feats[off++] = b45_120[c];
    for (int c = 0; c < 12; ++c) feats[off++] = b120_300[c];

    double m_sum = 0.0;
    for (int t = 0; t < 120; ++t) m_sum += static_cast<double>(win.hist_seq[t * 13 + 12]);
    feats[off++] = m_sum / 120.0;
    feats[off++] = win.ctrl0[1] / 45.0;
    feats[off++] = std::sin(win.ctrl0[2]);
    feats[off++] = std::cos(win.ctrl0[2]);
    feats[off++] = std::sin(win.ctrl0[3]);
    feats[off++] = std::cos(win.ctrl0[3]);

    // roll_feats at horizons {15, 30, 60, 120} -> 28 dims
    const int hs[4] = {15, 30, 60, 120};
    double s0 = std::sin(win.x0[2]), c0 = std::cos(win.x0[2]);
    for (int H : hs) {
        const double* row = &base_a5_op[(H - 1) * 6];
        double de = row[0] - win.x0[0];
        double dn = row[1] - win.x0[1];
        double dpsi = wrap_pi(row[2] - win.x0[2]);
        feats[off++] = (de * s0 + dn * c0) / std::max(10.0, static_cast<double>(H) * 5.0);
        feats[off++] = (de * c0 - dn * s0) / std::max(10.0, static_cast<double>(H) * 2.5);
        feats[off++] = std::sin(dpsi);
        feats[off++] = std::cos(dpsi) - 1.0;
        feats[off++] = row[3] / 10.0;
        feats[off++] = row[4] / 2.0;
        feats[off++] = row[5] / 0.1;
    }
    feats[off++] = clamp_val(win.backtest_err / 10.0, 0.0, 5.0);  // index 107

    // plan_feats -> 9 dims
    double sum_rps = 0.0, sum_rps2 = 0.0, sum_sin_az = 0.0, sum_daz = 0.0, max_daz = 0.0, sum_dal30 = 0.0;
    double az_m0 = 0.5 * (fc_op[2] + fc_op[3]);
    for (int t = 0; t < 120; ++t) {
        double rn = fc_op[t * 4 + 1] / 45.0;
        sum_rps += rn;
        sum_rps2 += rn * rn;
        double am = 0.5 * (fc_op[t * 4 + 2] + fc_op[t * 4 + 3]);
        sum_sin_az += std::sin(am);
        double ad = std::abs(wrap_pi(am - az_m0));
        sum_daz += ad;
        max_daz = std::max(max_daz, ad);
        if (t < 30) sum_dal30 += std::abs(fc_op[t * 4 + 2] - win.ctrl0[2]);
    }
    double mean_rps = sum_rps / 120.0;
    feats[off++] = mean_rps;
    feats[off++] = std::sqrt(std::max(0.0, sum_rps2 / 120.0 - mean_rps * mean_rps));
    feats[off++] = sum_sin_az / 120.0;
    feats[off++] = sum_daz / 120.0;
    feats[off++] = max_daz;
    feats[off++] = sum_dal30 / 30.0;
    feats[off++] = win.wind_en[0] / 15.0;
    feats[off++] = win.wind_en[1] / 15.0;
    feats[off++] = win.wind_valid;

    float x_norm[117]{};
    for (int i = 0; i < 117; ++i) {
        double v = std::isfinite(feats[i]) ? feats[i] : 0.0;
        x_norm[i] = static_cast<float>((v - static_cast<double>(e4_mu_.data[i])) / static_cast<double>(e4_sd_.data[i]));
    }
    float h0[48]{}, h1[48]{}, c_flat[60]{};
    linear_forward(x_norm, 117, e4_0_w_, e4_0_b_, h0, 48, true);
    linear_forward(h0, 48, e4_2_w_, e4_2_b_, h1, 48, true);
    linear_forward(h1, 48, e4_4_w_, e4_4_b_, c_flat, 60, false);

    // Multiply [180, 5] Bezier-4 substep basis by [5, 12] coefficients -> [180, 12]
    for (int s = 0; s < 180; ++s) {
        const float* bs = &e4_basis_.data[s * 5];
        for (int c = 0; c < 12; ++c) {
            double acc = 0.0;
            for (int k = 0; k < 5; ++k) {
                acc += static_cast<double>(bs[k]) * static_cast<double>(c_flat[k * 12 + c]);
            }
            out_z_sub[s * 12 + c] = acc;
        }
    }
    return true;
}

Cov2x2_120 PhNeuralEngine::run_het_cov(
    const std::array<double, 37>& het_feats,
    const std::array<double, kHorizonSteps>& psi_hat
) const {
    Cov2x2_120 cov{};
    if (!ready_) {
        for (int s = 0; s < kHorizonSteps; ++s) {
            double v = std::pow(2.5 + 0.8 * (s + 1), 2);
            cov[s * 4 + 0] = v;
            cov[s * 4 + 3] = v;
        }
        return cov;
    }

    float x[37], h0[40], h1[20], raw8[8];
    for (int i = 0; i < 37; ++i) x[i] = static_cast<float>(het_feats[i]);
    linear_forward(x, 37, het_0_w_, het_0_b_, h0, 40, true);
    linear_forward(h0, 40, het_2_w_, het_2_b_, h1, 20, true);
    linear_forward(h1, 20, het_4_w_, het_4_b_, raw8, 8, false);

    // raw8 is [2, 4] -> transpose [4, 2] -> clamp [-1.0, 6.4] -> exp
    float knots[5][2]{};
    for (int k = 0; k < 4; ++k) {
        knots[k + 1][0] = std::exp(std::max(-1.0f, std::min(6.4f, raw8[0 * 4 + k])));  // perp
        knots[k + 1][1] = std::exp(std::max(-1.0f, std::min(6.4f, raw8[1 * 4 + k])));  // along
    }
    knots[0][0] = 0.15f * knots[1][0] + 0.35f;
    knots[0][1] = 0.15f * knots[1][1] + 0.35f;

    for (int s = 0; s < kHorizonSteps; ++s) {
        const float* im = &het_interp_.data[s * 5];
        double s_perp = 0.0, s_along = 0.0;
        for (int k = 0; k < 5; ++k) {
            s_perp += static_cast<double>(im[k]) * static_cast<double>(knots[k][0]);
            s_along += static_cast<double>(im[k]) * static_cast<double>(knots[k][1]);
        }
        double vp = s_perp * s_perp;
        double va = s_along * s_along;
        double sp = std::sin(psi_hat[s]);
        double cp = std::cos(psi_hat[s]);
        cov[s * 4 + 0] = va * sp * sp + vp * cp * cp;
        cov[s * 4 + 1] = (va - vp) * sp * cp;
        cov[s * 4 + 2] = cov[s * 4 + 1];
        cov[s * 4 + 3] = va * cp * cp + vp * sp * sp;
    }
    return cov;
}

std::array<double, 12> extract_ood_state_features(
    const State6& x0,
    const Control4& ctrl0,
    double backtest_err,
    double ar0_abs
) {
    double u = x0[3], v = x0[4], r = x0[5];
    double speed = std::hypot(u, v);
    double beta = std::atan2(v, std::max(std::abs(u), 0.5));
    double az_m = 0.5 * (ctrl0[2] + ctrl0[3]);
    double az_diff = ctrl0[2] - ctrl0[3];
    double bt = std::log1p(std::max(backtest_err, 0.0));
    return {
        u, v, r, speed, beta, u * std::abs(r),
        ctrl0[1], std::sin(az_m), std::cos(az_m), std::sin(az_diff),
        ar0_abs, bt,
    };
}

std::array<double, 12> extract_causal_gating_features(
    const State6& x0,
    const Control4& ctrl0,
    double backtest_err,
    double ar0_abs,
    double ood_dk,
    double d0_ref,
    double wind_valid,
    double origin_s,
    bool calibrated_for_vessel,
    bool has_operational_plan
) {
    double speed = std::hypot(x0[3], x0[4]);
    double az_m = 0.5 * (ctrl0[2] + ctrl0[3]);
    return {
        speed / 8.0,
        std::abs(x0[4]) / 1.5,
        std::abs(x0[5]) / 0.05,
        ar0_abs / 0.05,
        ctrl0[1] / 45.0,
        std::abs(std::sin(az_m)),
        clamp_val(backtest_err / 10.0, 0.0, 5.0),
        clamp_val(ood_dk / std::max(1e-3, d0_ref), 0.0, 6.0),
        wind_valid,
        clamp_val(origin_s / 300.0, 0.0, 3.0),
        calibrated_for_vessel ? 1.0 : 0.0,
        has_operational_plan ? 1.0 : 0.0,
    };
}

std::array<double, 37> build_hetero_features(
    const std::array<double, 13>& seq_last,
    const std::array<double, 12>& ood_feats,
    const Control4& ctrl0,
    const Controls120* pred_ctrl4
) {
    std::array<double, 37> out{};
    for (int i = 0; i < 13; ++i) out[i] = seq_last[i];
    for (int i = 0; i < 12; ++i) out[13 + i] = ood_feats[i];
    if (pred_ctrl4 != nullptr) {
        const int h_idx[4] = {14, 29, 59, 119};
        for (int k = 0; k < 4; ++k) {
            int s = h_idx[k];
            out[25 + k] = ((*pred_ctrl4)[s * 4 + 1] - ctrl0[1]) / 20.0;
            out[29 + k] = wrap_pi((*pred_ctrl4)[s * 4 + 2] - ctrl0[2]) / 0.5;
            out[33 + k] = wrap_pi((*pred_ctrl4)[s * 4 + 3] - ctrl0[3]) / 0.5;
        }
    }
    return out;
}

}  // namespace nereus_rt
