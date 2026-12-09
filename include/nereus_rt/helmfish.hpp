#pragma once
/**
 * HELMFISH — High-Resolution Multi-Encounter Strategic Navigation & Counterfactual Evaluation Interface.
 *
 * Designed for dual use:
 * 1. Online real-time QNX/Linux/Windows collision avoidance inside StrategicNavigator / nereus_collision.
 * 2. Clean stateless evaluation engine for offline reference auditing & independent offline human
 *    manoeuvre grading, counterfactual replay, and competitive navigation analysis.
 */

#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace nereus_rt {

struct HelmfishControlSegment {
    double course_offset_rad = 0.0;   // Offset relative to frozen ref heading when heading_mode == RELATIVE_FIXED
    double abs_heading_rad = 0.0;
    double ref_heading_rad = 0.0;
    bool use_abs_heading = false;
    bool has_ref_heading = false;
    HeadingRefMode heading_mode = HeadingRefMode::RELATIVE_FIXED;
    double speed_scale = 1.0;         // Fraction of planned speed [0.15 .. 1.20]
    double speed_mps = 6.0;
    double duration_s = 60.0;
    uint8_t action_kind = 0;          // 0=HOLD_ROUTE, 1=ALTER_COURSE, 2=SPEED_TRIM, 3=HOLD_CLEAR, 4=RECOVER, 5=EMERGENCY_BRAKE
};

struct HelmfishControlSequence {
    uint8_t segment_count = 1;
    bool is_no_action = false;
    bool colreg_relaxed = false;
    bool has_ref_heading = false;
    double ref_heading_rad = 0.0;
    std::array<HelmfishControlSegment, kMaxPlanSegments> segments{};
    double return_hdg_bias_rad = 0.0;
};

inline HeadingRefMode resolve_segment_heading_mode(const HelmfishControlSegment& seg) {
    if (seg.heading_mode != HeadingRefMode::RELATIVE_FIXED) {
        return seg.heading_mode;
    }
    if (seg.use_abs_heading) {
        return HeadingRefMode::ABSOLUTE;
    }
    if (seg.action_kind == 4) {
        return HeadingRefMode::DYNAMIC_ROUTE_INTERCEPT;
    }
    return HeadingRefMode::RELATIVE_FIXED;
}

inline HelmfishControlSequence control_sequence_from_plan(const CandidateManoeuvrePlan& plan) {
    HelmfishControlSequence seq{};
    seq.segment_count = std::max<uint8_t>(1, std::min<uint8_t>(plan.segment_count, kMaxPlanSegments));
    seq.is_no_action = (plan.avoidance_state == AvoidanceState::MONITOR && !plan.manoeuvre_active && !plan.returning_to_route);
    seq.colreg_relaxed = (plan.conflicting_obligations != 0);
    seq.ref_heading_rad = plan.ref_heading_rad;
    seq.has_ref_heading = true;
    for (uint8_t s = 0; s < seq.segment_count; ++s) {
        const auto& src = plan.segments[s];
        auto& dst = seq.segments[s];
        dst.course_offset_rad = src.course_offset_rad;
        dst.abs_heading_rad = src.abs_heading_rad;
        dst.ref_heading_rad = src.ref_heading_rad;
        dst.has_ref_heading = true;
        dst.use_abs_heading = (src.use_abs_heading != 0) || (src.heading_mode == HeadingRefMode::ABSOLUTE);
        dst.heading_mode = src.heading_mode;
        dst.speed_mps = src.speed_mps;
        dst.speed_scale = src.speed_scale;
        dst.duration_s = src.duration_s;
        dst.action_kind = src.action_kind;
    }
    return seq;
}

struct HelmfishScenarioInput {
    double sim_time_s = 0.0;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway = WaterwayType::OPEN_SEA;
    State6 own_state{};
    RouteProgress route{};
    const TrafficVesselTelemetry* targets = nullptr;
    const VesselPredictionResult* target_preds = nullptr;
    const TargetCollisionRisk* risks = nullptr;
    size_t target_count = 0;
    const WorldPolygonZone* hazard_zones = nullptr;
    size_t hazard_zone_count = 0;
    bool swarm_active = false;
    SearchProfile profile_override = SearchProfile::AUTO;
    const VoyagePlan* voyage_plan = nullptr;
};

struct HelmfishEvalReport {
    bool feasible = false;
    bool colreg_ok = true;
    bool hazard_clear = true;
    bool trapped_risk = false;
    bool route_recovered = true;
    double worst_ref_sep_m = 1e9;
    double worst_hull_clearance_m = 1e9;
    double worst_uncertainty_adj_m = 1e9;
    double worst_cpa_h0 = 1e9;
    double worst_cpa_all_hyp = 1e9;
    double min_immediate_cpa_m = 1e9;   // 0..120s
    double recovery_worst_cpa_m = 1e9;  // Post-manoeuvre route recapture
    double secondary_risk_score = 0.0;
    double aggregate_risk = 0.0;
    double remaining_manoeuvrability = 1.0;
    double entrapment_risk = 0.0;
    double route_progress_m = 0.0;
    double max_xte_m = 0.0;
    double mean_xte_m = 0.0;
    double integrated_xte_m_s = 0.0;
    double extra_distance_m = 0.0;
    double voyage_delay_s = 0.0;
    double recovery_time_s = 0.0;
    double terminal_xte_m = 0.0;
    double terminal_hdg_err_rad = 0.0;
    double corridor_excess_m = 0.0;
    double corridor_violation_s = 0.0;
    double control_effort = 0.0;
    double speed_efficiency = 1.0;
    double closing_reduction_mps = 0.0;
    uint32_t secondary_conflicts = 0;
    uint32_t blocker_id = 0;
    double score = 1e18;                // Lower is better (safety-first lexicographic objective)
    char explanation[192]{};
};

}  // namespace nereus_rt
