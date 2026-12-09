#pragma once
/**
 * Zero-dependency C++20 Neural Inference Engine & kNN OOD Reference Gate.
 *
 * Implements:
 * - Binary NRTW v1 tensor loader
 * - MultiResolutionEncoder (4 Conv1d + GRU + Linear branches + fusion + ctrl_relax)
 * - StructuredPortHamiltonianResidual (skew J_q + Cholesky PSD R_q + actuator/env ports)
 * - B3 Causal Hybrid Gating MLP (12 -> 32 -> 32 -> 24 Masked Softmax)
 * - HetCov Heteroscedastic Uncertainty Network (37 -> 40 -> 20 -> 8 + Bezier/knot interp + ENU rotation)
 * - Causal kNN Reference Bank OOD Gate (preallocated partial sort; zero per-call malloc)
 */

#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace nereus_rt {

struct TensorView {
    const float* data = nullptr;
    uint32_t dims[4]{1, 1, 1, 1};
    uint8_t ndim = 0;
    size_t num_elems = 0;
};

class NrtwWeights {
public:
    bool load_from_file(const std::string& path);
    bool is_loaded() const { return loaded_; }
    TensorView get(const std::string& name) const;
    bool has(const std::string& name) const;

private:
    struct StoredTensor {
        uint8_t ndim = 0;
        uint32_t dims[4]{1, 1, 1, 1};
        std::vector<float> data;
    };
    bool loaded_ = false;
    std::unordered_map<std::string, StoredTensor> tensors_;
};

class OODKnnGate {
public:
    void configure(const OODGateConfig& cfg);
    void evaluate(
        const std::array<double, 12>& feats,
        double& gate_out,
        double& dk_out,
        bool& abstain_out
    ) const;

private:
    OODGateConfig cfg_;
    mutable std::vector<double> scratch_dists_;  // preallocated at configure() -> zero hot-path malloc
};

struct NeuralInputWindow {
    std::array<double, 6> x0{};
    std::array<double, 3> d0{};
    std::array<double, 4> ctrl0{};
    std::array<double, 2> wind_en{};
    double wind_valid = 0.0;
    double backtest_err = 0.0;
    double ar0_abs = 0.0;
    std::array<double, 12> ood_feats{};
    std::array<double, 13> hist_seq_last64{};
    std::array<float, 10 * 8> ms_fast{};
    std::array<float, 30 * 8> ms_maneuver{};
    std::array<float, 30 * 8> ms_momentum{};
    std::array<float, 60 * 8> ms_persistent{};
    std::array<float, 4> ms_avail{1.0f, 1.0f, 1.0f, 1.0f};
    std::array<double, 300 * 3> nu_kin{};
    int nu_kin_steps = 0;
    double ve0_fd = 0.0, vn0_fd = 0.0;
    double ve0_acc = 0.0, vn0_acc = 0.0;
    double ax0 = 0.0, ay0 = 0.0;
    bool has_future_controls = false;
    Controls120 future_controls{};
    std::array<float, 120 * 13> hist_seq{};
    bool has_operational_plan = false;
    Controls120 operational_controls{};
};

struct EncoderOutput {
    std::array<float, 16> latent{};
    double s_turn = 60.0;
    double tau_w = 12.0;
    std::array<double, 4> branch_attn{0.25, 0.25, 0.25, 0.25};
};

struct ResidualForceOutput {
    Vec3 total_explicit_force{};
    Vec3 tau_passive{};
    Vec3 tau_act_corr{};
    Vec3 tau_env_corr{};
    double res_power_w = 0.0;
};

class PhNeuralEngine {
public:
    PhNeuralEngine() = default;

    bool initialize(const std::string& nrtw_path, const RuntimeModelConfig& cfg);
    bool is_ready() const { return ready_; }
    bool c4_available() const { return c4_ready_; }
    bool ens3_available() const { return seed_ready_[1] && seed_ready_[2]; }
    bool e4_op_available() const { return e4_ready_; }
    int num_a5_seeds() const { return ens3_available() ? 3 : 1; }

    EncoderOutput run_encoder_seed(int seed_idx, const NeuralInputWindow& win) const;
    EncoderOutput run_encoder(const NeuralInputWindow& win) const { return run_encoder_seed(0, win); }

    ResidualForceOutput run_residual_seed(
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
    ) const;

    ResidualForceOutput run_residual(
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
        return run_residual_seed(0, nu, psi, ctrl_eff, d_s, wind_en, wind_valid, t_frac, latent, ood_gate);
    }

    /** Causal V4 Phase-C TCN steering + propulsion forecaster & auxiliary event intent head. */
    bool run_c4_steering(
        const NeuralInputWindow& win,
        Controls120& out_fc4,
        C4EventIntent& out_intent
    ) const;

    std::array<double, 24> run_b3_gating(const std::array<double, 12>& g_feats, bool operational = false) const;

    Cov2x2_120 run_het_cov(
        const std::array<double, 37>& het_feats,
        const std::array<double, kHorizonSteps>& psi_hat
    ) const;

    /** V4.1 E4_E1 Bezier-4 physics modulation substeps z_sub[180 * 12]. */
    bool run_e4_op_modulations(
        const NeuralInputWindow& win,
        const Trajectory120& base_a5_op,
        const Controls120& fc_op,
        std::array<double, 180 * 12>& out_z_sub
    ) const;

    const OODKnnGate& ood_gate() const { return ood_gate_; }

private:
    bool ready_ = false;
    bool c4_ready_ = false;
    bool b3_op_ready_ = false;
    bool e4_ready_ = false;
    NrtwWeights weights_;
    OODKnnGate ood_gate_;

    struct BranchViews {
        TensorView conv_w, conv_b;
        TensorView gru_w, gru_r, gru_b;
        TensorView proj_w, proj_b;
    };
    struct A5SeedViews {
        BranchViews branches[4]{};
        TensorView br_gates_w, br_gates_b;
        TensorView rad_proj_w, rad_proj_b;
        TensorView fusion_w, fusion_b;
        TensorView ctrl_relax_w, ctrl_relax_b;
        TensorView res_t0_w, res_t0_b, res_t2_w, res_t2_b;
        TensorView res_j_w, res_j_b, res_l_w, res_l_b;
        TensorView res_g_w, res_g_b, res_e_w, res_e_b;
    };
    A5SeedViews seeds_[3]{};  // [0]=seed202, [1]=seed42, [2]=seed101
    bool seed_ready_[3]{};

    TensorView b3_0_w_, b3_0_b_, b3_2_w_, b3_2_b_, b3_4_w_, b3_4_b_;
    TensorView b3_op_0_w_, b3_op_0_b_, b3_op_2_w_, b3_op_2_b_, b3_op_4_w_, b3_op_4_b_;
    TensorView het_0_w_, het_0_b_, het_2_w_, het_2_b_, het_4_w_, het_4_b_;
    TensorView het_interp_;

    // C4_event_head_tcn views
    struct TcnBlockViews {
        TensorView c1_w, c1_b, c2_w, c2_b;
        std::array<float, 3 * 48 * 48> c1_k{};  // contiguous [tap=0..2][out=48][in=48]
        std::array<float, 3 * 48 * 48> c2_k{};
    };
    TensorView c4_in_w_, c4_in_b_;
    TcnBlockViews c4_blocks_[6]{};
    TensorView c4_prop0_w_, c4_prop0_b_, c4_prop2_w_, c4_prop2_b_;
    TensorView c4_az0_w_, c4_az0_b_, c4_az2_w_, c4_az2_b_;
    TensorView c4_evt_w_, c4_evt_b_, c4_evo_w_, c4_evo_b_;

    // V4.1 E4_E1_operational views
    TensorView e4_0_w_, e4_0_b_, e4_2_w_, e4_2_b_, e4_4_w_, e4_4_b_;
    TensorView e4_mu_, e4_sd_, e4_basis_;

    // Preallocated scratch buffers (zero hot-path malloc)
    mutable std::array<float, 60 * 12> conv_buf_{};
    mutable std::array<float, 60 * 12> gru_buf_{};
    mutable std::array<float, 120 * 48> tcn_x_{};
    mutable std::array<float, 120 * 48> tcn_y_{};
    mutable std::array<float, 120 * 48> tcn_z_{};

    void run_branch(const A5SeedViews& sv, int br_idx, const float* in_tc, int T, float out12[12]) const;
};

/** Helper to construct 12D causal OOD features and 12D B3 gating features. */
std::array<double, 12> extract_ood_state_features(
    const State6& x0,
    const Control4& ctrl0,
    double backtest_err,
    double ar0_abs
);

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
);

std::array<double, 37> build_hetero_features(
    const std::array<double, 13>& seq_last,
    const std::array<double, 12>& ood_feats,
    const Control4& ctrl0,
    const Controls120* pred_ctrl4 = nullptr
);

}  // namespace nereus_rt
