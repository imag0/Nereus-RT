#pragma once
/**
 * Deterministic International COLREG 1972 Reasoning Engine &
 * Isolated Simulation-Only Experimental Multi-Vessel Manoeuvre Planner.
 *
 * Implements Rules 2, 5-10, 13-19 (International Rules — IMO / USCG NAVCEN)
 * using explicit per-target encounter persistence, COG vs Heading discrimination,
 * Rule 13 overtaking latches, Rule 17 stand-on escalation states, Rule 18 vessel
 * hierarchy, and Rule 19 restricted-visibility precautions.
 */

#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/strategic_planner.hpp"
#include "nereus_rt/types.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace nereus_rt {

struct EncounterRecord {
    uint32_t target_id = 0;
    bool active = false;
    EncounterType current_type = EncounterType::NONE;
    EncounterType candidate_type = EncounterType::NONE;
    uint32_t candidate_dwell = 0;
    EncounterPhase phase = EncounterPhase::DETECTED;
    ColregRole own_role = ColregRole::NONE;
    ColregRole tgt_role = ColregRole::NONE;
    uint32_t rule_mask = ColregRuleMask::NONE;
    bool latched_overtaking = false;  // True once Rule 13 overtaking established until PAST_AND_CLEAR
    bool own_is_overtaking = false;
    uint32_t clear_dwell = 0;
    uint32_t give_way_monitor_ticks = 0;
    uint32_t cpa_worsen_ticks = 0;
    double prev_cpa_m = 1e6;
    double prev_bearing_rel_rad = 0.0;
    double prev_tgt_cog_rad = 0.0;
    double prev_tgt_sog_mps = 0.0;
    double prev_sim_time_s = -1.0;
    double confidence = 1.0;
};

struct ColregConfig {
    // International Rule thresholds & documented engineering derivations
    double detect_range_m = 4500.0;
    double safe_clear_cpa_m = 520.0;        // > 3.5x DaRUS LOA (90m) / 2x safety domain
    double cpa_action_permitted_m = 320.0;  // Rule 17(a)(ii): give-way inaction threshold
    double tcpa_action_permitted_s = 75.0;
    double cpa_emergency_m = 185.0;         // Rule 17(b): give-way alone cannot prevent collision
    double tcpa_emergency_s = 38.0;
    double headon_sector_deg = 12.0;        // Rule 14 nominal bow-on reciprocal corridor
    double headon_doubt_deg = 18.0;         // Conservative head-on doubt zone
    double sternlight_sector_deg = 112.5;   // Rule 13: > 22.5 deg abaft the beam (180 - 67.5 = 112.5)
    double overtaking_doubt_deg = 107.0;    // Rule 13(c) conservative sector when closing
    uint32_t switch_dwell_cycles = 5;       // 0.5 s hysteresis against sensor chatter
    uint32_t give_way_wait_cycles = 25;     // 2.5 s observation before Rule 17(a)(ii) escalation
};

class ColregEngine {
public:
    explicit ColregEngine(const ColregConfig& cfg = ColregConfig())
        : cfg_(cfg), records_(static_cast<size_t>(kMaxVessels)) {}

    void reset();
    void set_config(const ColregConfig& cfg) { cfg_ = cfg; }
    const ColregConfig& config() const { return cfg_; }

    /** Evaluate deterministic COLREG reasoning and populate fields inside TargetCollisionRisk. */
    void evaluate_target(
        double sim_time_s,
        VisibilityRegime visibility,
        WaterwayType waterway,
        const State6& own_state,
        double own_sog,
        double own_cog,
        const TrafficVesselTelemetry& tgt,
        TargetCollisionRisk& in_out_risk
    );

    uint32_t oscillation_count() const { return encounter_oscillation_count_; }
    const EncounterRecord* find_record(uint32_t target_id) const;

    static const char* encounter_name(EncounterType e);
    static const char* role_name(ColregRole r);
    static const char* phase_name(EncounterPhase p);
    static std::string rules_summary(uint32_t mask);

private:
    ColregConfig cfg_;
    std::vector<EncounterRecord> records_;
    uint32_t encounter_oscillation_count_ = 0;

    EncounterRecord& get_or_create(uint32_t target_id);
};

/**
 * Experimental Simulation-Only Multi-Vessel Manoeuvre Planner (DISABLED BY DEFAULT).
 * Delegates cleanly to the persistent StrategicNavigator state machine ("Balls of Steel")
 * evaluating bounded multi-stage 180/300/600s manoeuvres with explicit NO-ACTION check.
 */
class ExperimentalManoeuvrePlanner {
public:
    ExperimentalManoeuvrePlanner();
    ~ExperimentalManoeuvrePlanner() = default;
    ExperimentalManoeuvrePlanner(const ExperimentalManoeuvrePlanner&) = delete;
    ExperimentalManoeuvrePlanner& operator=(const ExperimentalManoeuvrePlanner&) = delete;
    ExperimentalManoeuvrePlanner(ExperimentalManoeuvrePlanner&&) noexcept = default;
    ExperimentalManoeuvrePlanner& operator=(ExperimentalManoeuvrePlanner&&) noexcept = default;

    void reset();

    CandidateManoeuvrePlan evaluate_plan(
        double sim_time_s,
        uint64_t tick_seq,
        uint64_t mono_ns,
        uint32_t reset_epoch,
        bool experimental_enabled,
        VisibilityRegime visibility,
        WaterwayType waterway,
        const State6& own_state,
        const RouteProgress& route,
        const TrafficVesselTelemetry* targets,
        const VesselPredictionResult* tgt_preds,
        const TargetCollisionRisk* risks,
        size_t count,
        SearchProfile profile_override = SearchProfile::AUTO,
        bool swarm_active = false,
        const WorldPolygonZone* hazard_zones = nullptr,
        size_t hazard_zone_count = 0,
        const VoyagePlan* voyage_plan = nullptr
    );

    const StrategicNavigator& strategic() const { return *strategic_; }
    StrategicNavigator& mutable_strategic() { return *strategic_; }
    const HelmfishEngine& helmfish() const { return *strategic_; }

private:
    std::unique_ptr<StrategicNavigator> strategic_;
};

}  // namespace nereus_rt
