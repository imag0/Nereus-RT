#pragma once
/**
 * Multi-Vessel Collision-Risk & COLREG Reasoning Assessment Engine.
 * Combines classical linear CV CPA/TCPA with nonlinear SE(2)/hybrid predicted
 * trajectory CPA/TCPA, uncertainty-aware proximity (Mahalanobis & domain breach
 * probability), deterministic COLREG 1972 reasoning, and hysteretic risk tiers.
 */

#include "nereus_rt/colreg.hpp"
#include "nereus_rt/types.hpp"

#include <cstddef>
#include <vector>

namespace nereus_rt {

struct RiskConfig {
    VesselSafetyDomain own_domain{160.0, 80.0, 45.0, 35.0};
    double cpa_critical_m = 220.0;
    double cpa_high_m = 480.0;
    double cpa_moderate_m = 950.0;
    double tcpa_critical_s = 75.0;
    double tcpa_high_s = 115.0;
    double domain_prob_critical = 0.25;
    double domain_prob_high = 0.05;
    uint32_t demote_hysteresis_cycles = 12;  // 1.2s at 10 Hz prevents startup/chatter oscillation
};

struct TargetRiskHysteresis {
    uint32_t vessel_id = 0;
    bool active = false;
    RiskTier stable_tier = RiskTier::LOW;
    uint32_t demote_count = 0;
    uint64_t last_seen_seq = 0;
};

class CollisionRiskEngine {
public:
    explicit CollisionRiskEngine(const RiskConfig& cfg = RiskConfig())
        : cfg_(cfg), risk_hist_(static_cast<size_t>(kMaxVessels)) {}

    void reset();
    void set_config(const RiskConfig& cfg) { cfg_ = cfg; }
    const RiskConfig& config() const { return cfg_; }
    ColregEngine& colreg() { return colreg_; }
    const ColregEngine& colreg() const { return colreg_; }
    uint32_t risk_oscillation_count() const { return risk_oscillation_count_; }

    TargetCollisionRisk evaluate_pair(
        const State6& own_now,
        const VesselPredictionResult& own_pred,
        const TrafficVesselTelemetry& tgt_now,
        const VesselPredictionResult& tgt_pred,
        double sim_time_s = 0.0,
        VisibilityRegime visibility = VisibilityRegime::IN_SIGHT,
        WaterwayType waterway = WaterwayType::OPEN_SEA
    );

    size_t evaluate_all(
        const State6& own_now,
        const VesselPredictionResult& own_pred,
        const TrafficVesselTelemetry* targets,
        const VesselPredictionResult* tgt_preds,
        size_t count,
        TargetCollisionRisk* out_risks,
        size_t max_out,
        double sim_time_s = 0.0,
        VisibilityRegime visibility = VisibilityRegime::IN_SIGHT,
        WaterwayType waterway = WaterwayType::OPEN_SEA
    );

private:
    RiskConfig cfg_;
    ColregEngine colreg_;
    std::vector<TargetRiskHysteresis> risk_hist_;
    uint64_t eval_seq_ = 0;
    uint32_t risk_oscillation_count_ = 0;

    RiskTier apply_risk_hysteresis(uint32_t vessel_id, RiskTier raw_tier);
};

}  // namespace nereus_rt
