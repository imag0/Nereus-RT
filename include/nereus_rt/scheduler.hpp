#pragma once
/**
 * Flagship Innovation A: Risk-Adaptive Real-Time Computational Scheduler.
 *
 * Dynamically allocates prediction fidelity and update cadence across vessels
 * based on collision risk while guaranteeing:
 * - Anti-oscillation hysteresis (immediate escalation, delayed demotion)
 * - Starvation prevention (minimum 1 Hz floor for every tracked target)
 * - Cycle deadline awareness (bounded 100 ms prediction loop via graceful shedding)
 * - Optional Fixed-Rate baseline mode for controlled A/B benchmarking
 */

#include "nereus_rt/types.hpp"

#include <cstdint>
#include <vector>

namespace nereus_rt {

struct SchedulerPolicy {
    bool adaptive_enabled = true;
    double cycle_deadline_us = 100000.0;     // 100 ms (10 Hz)
    double shedding_threshold_us = 75000.0;  // Enter shedding above 75 ms
    double shedding_exit_us = 56000.0;       // Hysteretic exit below 56 ms
    uint32_t demotion_dwell_cycles = 15;     // 1.5 s hysteresis against priority chatter
    uint32_t tier_dwell_cycles = 10;         // Minimum dwell before model tier downgrade/restore
    uint32_t starvation_floor_cycles = 10;   // Guaranteed 1 Hz minimum service
    uint32_t critical_period_cycles = 1;     // 10 Hz
    uint32_t high_period_cycles = 2;         // 5 Hz
    uint32_t moderate_period_cycles = 5;     // 2 Hz
    uint32_t low_period_cycles = 10;         // 1 Hz
};

struct TargetScheduleState {
    uint32_t vessel_id = 0;
    RiskTier effective_tier = RiskTier::LOW;
    RiskTier raw_tier = RiskTier::LOW;
    uint32_t demote_countdown = 0;
    uint64_t last_updated_cycle = 0;
    uint64_t last_tier_change_cycle = 0;
    PredictionTier assigned_model = PredictionTier::TIER1_KINEMATIC_CTRV;
};

struct TargetScheduleDecision {
    uint32_t vessel_id = 0;
    bool run_this_cycle = true;
    bool forced_starvation_guard = false;
    bool deadline_shed = false;
    RiskTier effective_risk = RiskTier::LOW;
    PredictionTier fidelity = PredictionTier::TIER1_KINEMATIC_CTRV;
};

class RiskAdaptiveScheduler {
public:
    explicit RiskAdaptiveScheduler(const SchedulerPolicy& policy = SchedulerPolicy())
        : policy_(policy), states_(static_cast<size_t>(kMaxVessels)) {}

    void set_policy(const SchedulerPolicy& policy) { policy_ = policy; }
    const SchedulerPolicy& policy() const { return policy_; }

    /** Update smoothed hysteretic risk tiers from current collision-risk evaluations. */
    void update_risks(const TargetCollisionRisk* risks, size_t count);

    /** Plan fidelity & execution for each active traffic vessel inside remaining cycle budget. */
    TargetScheduleDecision plan_target(
        uint32_t vessel_id,
        uint64_t cycle_idx,
        double elapsed_cycle_us
    );

    void mark_updated(uint32_t vessel_id, uint64_t cycle_idx);
    const TargetScheduleState* find_state(uint32_t vessel_id) const;
    uint32_t tier_switch_count() const { return tier_switch_count_; }
    bool shedding_active() const { return shedding_latched_; }

private:
    SchedulerPolicy policy_;
    std::vector<TargetScheduleState> states_;
    size_t state_count_ = 0;
    bool shedding_latched_ = false;
    uint64_t shedding_since_cycle_ = 0;
    uint32_t tier_switch_count_ = 0;

    TargetScheduleState& get_or_create(uint32_t vessel_id);
};

}  // namespace nereus_rt
