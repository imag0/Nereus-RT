#pragma once
/**
 * Multi-Fidelity Maritime Trajectory Prediction Engine & Causal Feature Ring Buffer.
 *
 * Supports:
 * - TIER0: Constant Velocity (CV)
 * - TIER1: Exact SE(2) Constant Turn Rate and Velocity (CTRV)
 * - TIER2: Coarse-Step 3-DOF Physics / MMG (2.0 s substeps)
 * - TIER3: Calibrated 3-DOF Passive Physics IMEX SE(2) + DO-EKF Disturbance Decay
 * - TIER4: Hybrid V3 Port-Hamiltonian Neural Residual + OOD Gate + B3 + HetCov
 *
 * Strictly causal: never accesses future controls in causal_held mode; explicitly marks
 * validity flags and uncertainty inflation under sensor loss or neural fallback.
 */

#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>

namespace nereus_rt {

struct CausalSample {
    double time_s = 0.0;
    double east = 0.0;
    double north = 0.0;
    double psi = 0.0;
    double u = 0.0;
    double v = 0.0;
    double r = 0.0;
    Control4 ctrl{};
    Vec2 wind_en{};
    uint8_t wind_valid = 0;
};

/** Fixed-capacity 1800-second circular buffer (zero dynamic allocation). */
class CausalHistoryRing {
public:
    static constexpr size_t kCapacity = 1800;

    void clear();
    void push(const CausalSample& s);
    size_t size() const { return count_; }
    double oldest_time_s() const { return count_ == 0 ? 0.0 : at(0).time_s; }

    /** Extract multi-scale tensors, nu_kin, backtest_err, and kinematics at current head (optionally anchored to 10Hz live_head). */
    bool build_window(
        const VesselParams& vp,
        const Vec3& d0_ekf,
        NeuralInputWindow& out_win,
        const CausalSample* live_head = nullptr
    ) const;

private:
    std::array<CausalSample, kCapacity> ring_{};
    size_t head_ = 0;
    size_t count_ = 0;

    const CausalSample& at(size_t chrono_idx) const;
};

Ellipse2D cov_to_ellipse(const double cov4[4], double q_scale);

class TrajectoryPredictor {
public:
    TrajectoryPredictor() = default;

    void configure(const RuntimeModelConfig& cfg, const PhNeuralEngine* neural = nullptr);
    void set_neural_engine(const PhNeuralEngine* neural) { neural_ = neural; }

    Trajectory120 run_const_vel(const NeuralInputWindow& win) const;
    Trajectory120 run_ctrv(const NeuralInputWindow& win) const;
    Trajectory120 run_const_accel(const NeuralInputWindow& win) const;

    Trajectory120 run_pure_physics(
        const NeuralInputWindow& win,
        bool cond_mode = false,
        const Controls120* future_ctrl = nullptr,
        double step_override_s = 0.0
    ) const;

    Trajectory120 run_a5_hybrid_seed(
        int seed_idx,
        const NeuralInputWindow& win,
        bool cond_mode,
        const Controls120* future_ctrl,
        double& out_ood_dk,
        double& out_ood_gate,
        bool& out_ood_abstain,
        const EncoderOutput* precomputed_enc = nullptr
    ) const;

    Trajectory120 run_a5_hybrid(
        const NeuralInputWindow& win,
        bool cond_mode,
        const Controls120* future_ctrl,
        double& out_ood_dk,
        double& out_ood_gate,
        bool& out_ood_abstain,
        const EncoderOutput* precomputed_enc = nullptr
    ) const {
        return run_a5_hybrid_seed(0, win, cond_mode, future_ctrl, out_ood_dk, out_ood_gate, out_ood_abstain, precomputed_enc);
    }

    /** C4_TCN + A5_ens3 (circular mean across seeds 42, 101, 202 when loaded). */
    Trajectory120 run_c4_ens3_hybrid(
        const NeuralInputWindow& win,
        const Controls120& fc_c4,
        bool single_seed_fast,
        double& out_ood_dk,
        double& out_ood_gate,
        bool& out_ood_abstain,
        bool& out_ens3_used,
        const EncoderOutput* seed_zero_encoder = nullptr
    ) const;

    /** V4.1 E4_E1_operational Bezier-4 physics modulation rollout (strictly plan-conditioned, segregated from causal). */
    Trajectory120 run_e4_e1_operational(
        const NeuralInputWindow& win,
        const Controls120& fc_op,
        double& out_ood_dk,
        double& out_ood_gate,
        bool& out_ood_abstain,
        const EncoderOutput* seed_zero_encoder = nullptr
    ) const;

    /** Assemble hybrid / fallback own-ship prediction from shared precomputed neural or physics components. */
    VesselPredictionResult assemble_from_components(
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
        uint32_t extra_validity_bits = 0,
        const Controls120* c4_fc4 = nullptr,
        const C4EventIntent* steering_intent = nullptr,
        const char* executed_model_name = "GRIFFITH_B3_Causal_C4_TCN"
    ) const;

    /** Run full own-ship prediction respecting tier, neural availability, and uncertainty inflation. */
    VesselPredictionResult predict_ownship(
        const EstimatedVesselState& est,
        const NeuralInputWindow& win,
        PredictionTier requested_tier,
        bool neural_available,
        uint32_t extra_validity_bits = 0,
        const EncoderOutput* precomputed_enc = nullptr
    ) const;

    /** Predict surrounding traffic target at scheduled fidelity tier (zero malloc). */
    VesselPredictionResult predict_target(
        const TrafficVesselTelemetry& tgt,
        PredictionTier tier,
        RiskTier risk_tier,
        double issued_sim_time_s = 0.0,
        uint64_t prediction_seq = 0,
        double eval_cadence_hz = 10.0
    ) const;

    /** Smoothly advance/re-anchor an existing cached target prediction between full scheduled updates (eliminates freeze/snap). */
    static VesselPredictionResult advance_cached_prediction(
        const VesselPredictionResult& prev_pred,
        const TrafficVesselTelemetry& cur_tgt,
        double cur_sim_time_s,
        RiskTier effective_risk,
        PredictionTier active_tier,
        double eval_cadence_hz
    );

    /** Measure trajectory continuity overlap RMSE [m] between consecutive predictions shifted by dt_elapsed. */
    static double trajectory_continuity_rmse_m(
        const VesselPredictionResult& prev_pred,
        double dt_elapsed_s,
        const VesselPredictionResult& cur_pred
    );

private:
    RuntimeModelConfig cfg_ = RuntimeModelConfig::fallback_defaults();
    const PhNeuralEngine* neural_ = nullptr;
    MMGVesselParams mmg_traffic_ = MMGVesselParams::coastal_cargo_default();

    void populate_uncertainty(
        const NeuralInputWindow& win,
        const Trajectory120& traj,
        double uncertainty_scale,
        double ood_dk,
        bool use_hetcov,
        VesselPredictionResult& out,
        const Controls120* pred_ctrl4 = nullptr
    ) const;
};

}  // namespace nereus_rt
