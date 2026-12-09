#include "nereus_rt/scheduler.hpp"

namespace nereus_rt {

TargetScheduleState& RiskAdaptiveScheduler::get_or_create(uint32_t vessel_id) {
    size_t oldest_idx = 0;
    for (size_t i = 0; i < state_count_; ++i) {
        if (states_[i].vessel_id == vessel_id) return states_[i];
        if (states_[i].last_updated_cycle < states_[oldest_idx].last_updated_cycle) {
            oldest_idx = i;
        }
    }
    if (state_count_ < kMaxVessels) {
        states_[state_count_] = TargetScheduleState{};
        states_[state_count_].vessel_id = vessel_id;
        return states_[state_count_++];
    }
    states_[oldest_idx] = TargetScheduleState{};
    states_[oldest_idx].vessel_id = vessel_id;
    return states_[oldest_idx];
}

const TargetScheduleState* RiskAdaptiveScheduler::find_state(uint32_t vessel_id) const {
    for (size_t i = 0; i < state_count_; ++i) {
        if (states_[i].vessel_id == vessel_id) return &states_[i];
    }
    return nullptr;
}

void RiskAdaptiveScheduler::update_risks(const TargetCollisionRisk* risks, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        TargetScheduleState& st = get_or_create(risks[i].target_id);
        st.raw_tier = risks[i].risk_tier;
        int raw_v = static_cast<int>(risks[i].risk_tier);
        int eff_v = static_cast<int>(st.effective_tier);

        if (raw_v > eff_v) {
            // Immediate escalation on rising collision hazard
            st.effective_tier = risks[i].risk_tier;
            st.demote_countdown = policy_.demotion_dwell_cycles;
        } else if (raw_v == eff_v) {
            st.demote_countdown = policy_.demotion_dwell_cycles;
        } else {
            if (st.demote_countdown > 0) {
                --st.demote_countdown;
            } else {
                st.effective_tier = risks[i].risk_tier;
                st.demote_countdown = policy_.demotion_dwell_cycles;
            }
        }
    }
}

TargetScheduleDecision RiskAdaptiveScheduler::plan_target(
    uint32_t vessel_id,
    uint64_t cycle_idx,
    double elapsed_cycle_us
) {
    TargetScheduleState& st = get_or_create(vessel_id);
    TargetScheduleDecision dec;
    dec.vessel_id = vessel_id;
    dec.effective_risk = st.effective_tier;

    if (!policy_.adaptive_enabled) {
        dec.run_this_cycle = true;
        dec.fidelity = PredictionTier::TIER2_COARSE_PHYSICS_MMG;
        if (cycle_idx > 0 && st.assigned_model != dec.fidelity) ++tier_switch_count_;
        st.assigned_model = dec.fidelity;
        return dec;
    }

    // Hysteretic deadline shedding (prevents single-cycle jitter near threshold)
    if (!shedding_latched_ && elapsed_cycle_us >= policy_.shedding_threshold_us) {
        shedding_latched_ = true;
        shedding_since_cycle_ = cycle_idx;
    } else if (shedding_latched_ &&
               elapsed_cycle_us <= policy_.shedding_exit_us &&
               cycle_idx >= shedding_since_cycle_ + 5ULL) {
        shedding_latched_ = false;
    }

    uint32_t period = policy_.low_period_cycles;
    PredictionTier desired = PredictionTier::TIER1_KINEMATIC_CTRV;
    switch (st.effective_tier) {
        case RiskTier::CRITICAL:
            period = policy_.critical_period_cycles;
            desired = PredictionTier::TIER3_CALIBRATED_PHYSICS;
            break;
        case RiskTier::HIGH:
            period = policy_.high_period_cycles;
            desired = PredictionTier::TIER2_COARSE_PHYSICS_MMG;
            break;
        case RiskTier::MODERATE:
            period = policy_.moderate_period_cycles;
            desired = PredictionTier::TIER2_COARSE_PHYSICS_MMG;
            break;
        case RiskTier::LOW:
        default:
            period = policy_.low_period_cycles;
            desired = PredictionTier::TIER1_KINEMATIC_CTRV;
            break;
    }

    uint64_t age = (cycle_idx >= st.last_updated_cycle) ? (cycle_idx - st.last_updated_cycle) : period;
    bool starvation_due = (age >= policy_.starvation_floor_cycles);
    bool period_due = (age >= period);
    dec.forced_starvation_guard = starvation_due && !period_due;
    dec.run_this_cycle = (cycle_idx == 0) || period_due || starvation_due;

    if (shedding_latched_) {
        dec.deadline_shed = true;
        desired = (st.effective_tier == RiskTier::CRITICAL)
            ? PredictionTier::TIER1_KINEMATIC_CTRV
            : PredictionTier::TIER0_KINEMATIC_CV;
    }

    // Enforce minimum model-tier dwell when downgrading or during minor churn (safety escalations happen immediately)
    int cur_m = static_cast<int>(st.assigned_model);
    int des_m = static_cast<int>(desired);
    bool urgent_up = (des_m > cur_m) && (st.effective_tier == RiskTier::CRITICAL || st.effective_tier == RiskTier::HIGH);
    if (cycle_idx > 0 && des_m != cur_m && !shedding_latched_ && !urgent_up) {
        if (cycle_idx < st.last_tier_change_cycle + policy_.tier_dwell_cycles) {
            desired = st.assigned_model;
        }
    }

    if (cycle_idx > 0 && desired != st.assigned_model) {
        ++tier_switch_count_;
        st.last_tier_change_cycle = cycle_idx;
    } else if (cycle_idx == 0) {
        st.last_tier_change_cycle = 0;
    }

    dec.fidelity = desired;
    st.assigned_model = desired;
    return dec;
}

void RiskAdaptiveScheduler::mark_updated(uint32_t vessel_id, uint64_t cycle_idx) {
    TargetScheduleState& st = get_or_create(vessel_id);
    st.last_updated_cycle = cycle_idx;
}

}  // namespace nereus_rt
