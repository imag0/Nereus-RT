#pragma once
/**
 * HELMFISH — High-Resolution Multi-Encounter Strategic Collision-Avoidance Engine ("Balls of Steel 2.0").
 *
 * Implements:
 * - Persistent multi-step sequential engagement state machine:
 *     MONITOR -> PLAN -> COMMIT -> EXECUTE -> VERIFY -> RECOVER -> CLEAR
 * - Explicit NO-ACTION discipline & anti-oscillation hysteresis
 * - Bounded beam search + iterative deepening across multi-stage course + propulsion primitives
 *   (fine/intermediate/wide angular refinement, propulsion slowdown/steerageway/stop/boost,
 *    variable adaptive temporal grid out to 600s with continuous swept-segment checks)
 * - Dynamic polar space-time occupancy map & escape corridor discovery (plus hazard polygons)
 * - Terminal entrapment evaluation & multi-hypothesis robustness (causal <= 120s, physics > 120s)
 * - Progressive emergency escalation & honest unresolved-risk least-risk continuation
 * - Counterfactual-ready stateless sequence evaluator & high-budget offline reference search
 */

#include "nereus_rt/helmfish.hpp"
#include "nereus_rt/types.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace nereus_rt {

struct StrategicPlannerConfig {
    double trigger_cpa_m = 325.0;
    double trigger_open_sea_cpa_m = 360.0;
    double trigger_narrow_cpa_m = 250.0;
    double trigger_intrusion_prob = 0.14;
    double safe_sep_m = 188.0;            // Operational domain ref separation in open/coastal waters
    double narrow_safe_sep_m = 148.0;     // Restricted channel / high-density separation threshold
    double emergency_cpa_m = 152.0;       // Emergency margin override threshold
    double clear_range_m = 340.0;
    double min_commit_dwell_s = 16.0;
    double min_early_recover_dwell_s = 10.0;
    double clear_hold_s = 2.5;
    double recover_cpa_hysteresis_m = 20.0;
    double clear_xte_m = 28.0;
    double clear_hdg_deg = 8.0;
    double search_cooldown_s = 2.0;
    double switch_margin_cost = 6.5;
    double horizon_stage1_s = 180.0;
    double horizon_medium_s = 300.0;
    double horizon_long_s = 600.0;
    double own_loa_m = 51.5;

    // Adaptive iterative-deepening wall-clock budgets & worker threading
    double budget_normal_us = 6500.0;
    double budget_deep_us = 16000.0;
    double budget_emergency_us = 14000.0;
    double budget_swarm_us = 22000.0;
    double budget_offline_us = 180000.0;
    uint32_t worker_threads = 1;
    std::chrono::steady_clock::time_point (*budget_clock)() = &std::chrono::steady_clock::now;
};

class StrategicNavigator {
public:
    static constexpr size_t kMaxThreats = 96;
    static constexpr int kTimeGridCount = 96;     // Adaptive intervals 1s/2s/4s/10s/25s -> 600s
    static constexpr int kPolarSectors = 36;      // 10 deg angular occupancy sectors
    static constexpr int kTimeBands = 4;          // [0-45, 45-120, 120-240, 240-420s]

    explicit StrategicNavigator(const StrategicPlannerConfig& cfg = StrategicPlannerConfig());
    ~StrategicNavigator();
    StrategicNavigator(StrategicNavigator&&) noexcept;
    StrategicNavigator& operator=(StrategicNavigator&&) noexcept;
    StrategicNavigator(const StrategicNavigator&) = delete;
    StrategicNavigator& operator=(const StrategicNavigator&) = delete;

    void reset();
    void set_config(const StrategicPlannerConfig& cfg) { cfg_ = cfg; }
    const StrategicPlannerConfig& config() const { return cfg_; }
    uint64_t batch_cpu_ns() const { return batch_cpu_ns_; }
    uint64_t batch_cpu_cycles() const { return batch_cpu_cycles_; }

    static const char* state_name(AvoidanceState s);
    static const char* profile_name(SearchProfile p);
    static const char* termination_name(SearchTerminationReason r);

    static bool violates_colreg(
        double course_offset_rad,
        VisibilityRegime vis,
        const TargetCollisionRisk& rk,
        bool emergency_relaxed
    );

    CandidateManoeuvrePlan evaluate(
        double sim_time_s,
        uint64_t tick_seq,
        uint64_t mono_ns,
        uint32_t reset_epoch,
        bool enabled,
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

    /** Counterfactual-ready stateless evaluator for an arbitrary candidate or human control sequence. */
    HelmfishEvalReport evaluate_sequence(
        const HelmfishScenarioInput& input,
        const HelmfishControlSequence& seq,
        double safe_sep_m = 188.0
    );

    /** High-budget offline reference planner for benchmark auditing & offline counterfactual duels. */
    CandidateManoeuvrePlan search_offline_reference(
        const HelmfishScenarioInput& input,
        double budget_us = 180000.0
    );

    AvoidanceState state() const { return state_; }
    uint32_t plan_id() const { return current_plan_id_; }
    uint32_t replan_count() const { return replan_count_; }
    uint32_t switch_count() const { return switch_count_; }

private:
    uint64_t batch_cpu_ns_ = 0;
    uint64_t batch_cpu_cycles_ = 0;
    struct ThreatTrack {
        bool valid = false;
        uint32_t vessel_id = 0;
        double loa_m = 90.0;
        double hull_radius_sum_m = 45.0;
        double init_e = 0.0;
        double init_n = 0.0;
        double range_now_m = 0.0;
        double closing_mps = 0.0;
        TargetBehaviorPolicy policy = TargetBehaviorPolicy::STEADY_TRANSIT;
        uint8_t is_swarm = 0;
        TargetCollisionRisk risk{};
        std::array<double, kTimeGridCount> h0_e{};
        std::array<double, kTimeGridCount> h0_n{};
        std::array<double, kTimeGridCount> h1_e{};
        std::array<double, kTimeGridCount> h1_n{};
        std::array<double, kTimeGridCount> h2_e{};
        std::array<double, kTimeGridCount> h2_n{};
        std::array<double, kTimeGridCount> unc_pad_m{};
    };

    struct CorridorInfo {
        double bearing_rel_rad = 0.0;
        double width_deg = 10.0;
        double start_t_s = 0.0;
        double open_until_s = 180.0;
        double clear_dist_m = 1000.0;
        bool reachable = true;
        bool selected = false;
    };

    enum class ChallengerStrategy : uint8_t {
        NONE = 0,
        COURSE = 1,
        SPEED = 2,
        MULTISTAGE = 3,
        RECOVERY = 4,
        NOMINAL = 5
    };

    struct BeamCandidate {
        HelmfishControlSequence seq{};
        HelmfishEvalReport report{};
        double survival_t_s = 0.0;
        int bucket = 0;
        uint8_t refinement_lvl = 0;
        ChallengerStrategy strategy = ChallengerStrategy::NONE;
        double sort_key = 1e18;
    };

    struct PersistentWorkerPool;

    struct CandScratch {
        size_t risk_idx = 0;
        size_t tgt_idx = 0;
        double urgency = 0.0;
    };

    StrategicPlannerConfig cfg_;
    double elapsed_us_since(std::chrono::steady_clock::time_point start) const;
    std::unique_ptr<PersistentWorkerPool> worker_pool_;
    AvoidanceState state_ = AvoidanceState::MONITOR;
    SearchProfile last_profile_ = SearchProfile::NORMAL;
    SearchTerminationReason last_term_ = SearchTerminationReason::NO_ACTION_SAFE;

    uint32_t current_plan_id_ = 0;
    uint32_t replan_count_ = 0;
    uint32_t switch_count_ = 0;
    uint32_t unnecessary_count_ = 0;
    uint32_t blocking_id_ = 0;

    // Multi-segment Earth-locked active plan (immune to moving LOS jitter)
    double commit_start_s_ = -1e9;
    double segment_start_s_ = -1e9;
    double last_search_s_ = -1e9;
    double last_switch_time_s_ = -1e9;
    double last_challenger_pool_t_s_ = -1e9;
    double last_incumbent_score_ = 0.0;
    double last_best_challenger_score_ = 0.0;
    double last_best_challenger_cpa_ = 0.0;
    double last_best_challenger_max_xte_ = 0.0;
    double last_best_challenger_rec_s_ = 0.0;
    double last_best_challenger_off_rad_ = 0.0;
    double last_best_challenger_spd_mps_ = 0.0;
    uint32_t last_challenger_count_ = 0;
    uint8_t last_challenger_strategy_ = 0;
    uint8_t last_challenger_accepted_ = 0;
    uint8_t challenger_round_cursor_ = 0;
    uint32_t strategy_eval_counts_[5]{};
    char last_challenger_reason_[64]{"NONE"};
    char last_maintain_reason_[64]{"HOLD_INCUMBENT"};

    HelmfishControlSequence committed_seq_{};
    uint8_t current_seg_idx_ = 0;
    double committed_rel_offset_rad_ = 0.0;
    double committed_abs_hdg_rad_ = 0.0;
    double committed_speed_scale_ = 1.0;
    double committed_speed_mps_ = 6.0;
    double committed_hold_s_ = 120.0;
    double recover_since_s_ = -1e9;
    double clear_since_s_ = -1e9;
    double recover_cmd_hdg_rad_ = 0.0;
    double recover_cmd_spd_mps_ = 6.0;
    bool emergency_relaxed_used_ = false;
    bool emergency_action_active_ = false;
    uint8_t last_req_depth_ = 3;
    uint8_t last_done_depth_ = 1;
    uint8_t last_beam_width_ = 12;
    uint8_t last_refinement_ = 0;
    uint32_t last_cands_gen_ = 0;
    uint32_t last_cands_rej_ = 0;
    uint32_t last_rollouts_ = 0;
    uint16_t last_corridors_found_ = 0;
    double last_rem_manoeuvrability_ = 1.0;
    double last_entrapment_risk_ = 0.0;

    char last_reason_[64]{"NO_ACTION_SAFE"};
    char last_diag_[160]{"Normal route monitoring"};
    char last_pv_[192]{"PV: Hold planned route (no action required)"};

    // Heap-backed preallocated buffers (safe under QNX 256 KiB thread stacks)
    std::vector<ThreatTrack> threats_;
    std::vector<CandScratch> cands_;
    std::vector<WorldPolygonZone> zones_cache_;
    std::vector<CorridorInfo> corridors_;
    std::vector<BeamCandidate> beam_pool_;
    std::vector<BeamCandidate> prefix_pool_;
    std::vector<BeamCandidate> depth_pool_;
    std::vector<BeamCandidate> challenger_pool_;
    std::vector<double> occ_min_clear_;  // kTimeBands * kPolarSectors
    size_t threat_count_ = 0;

    static void init_time_grid(double grid_t[kTimeGridCount]);

    void build_threat_hypotheses(
        const TrafficVesselTelemetry* targets,
        const VesselPredictionResult* tgt_preds,
        const TargetCollisionRisk* risks,
        size_t count,
        const WorldPolygonZone* zones,
        size_t zone_count
    );

    void discover_space_time_corridors(
        const State6& own_state,
        const RouteProgress& route
    );

    HelmfishEvalReport evaluate_sequence_internal(
        const State6& own_state,
        const RouteProgress& route,
        VisibilityRegime visibility,
        WaterwayType waterway,
        const HelmfishControlSequence& seq,
        double safe_sep_m,
        int max_grid_idx,
        bool fast_screen,
        bool skip_colreg,
        double* out_surv_t = nullptr,
        double* out_e30 = nullptr,
        double* out_n30 = nullptr,
        double* out_t30 = nullptr,
        bool eval_entrapment = true,
        const VoyagePlan* voyage_plan = nullptr
    ) const;

    double compute_entrapment_freedom(
        double t_start_s,
        double e0,
        double n0,
        double psi0,
        double spd0
    ) const;

    SearchProfile resolve_search_profile(
        SearchProfile override_prof,
        bool swarm_active,
        bool urgent_emergency,
        size_t nearby_threats
    ) const;

    void fill_preview_points(
        CandidateManoeuvrePlan& plan,
        const State6& own_state,
        const RouteProgress& route,
        const HelmfishControlSequence& seq,
        uint8_t start_seg_idx,
        double seg_elapsed_s,
        const VoyagePlan* voyage_plan = nullptr
    ) const;

    void populate_plan_corridors(
        CandidateManoeuvrePlan& plan,
        const RouteProgress& route
    ) const;

    void evaluate_candidate_batch(
        const State6& own_state,
        const RouteProgress& route,
        VisibilityRegime visibility,
        WaterwayType waterway,
        const VoyagePlan* voyage_plan,
        double safe_sep_m,
        int grid_lim,
        bool fast,
        bool skip_colreg,
        std::vector<BeamCandidate>& batch,
        double time_limit_us = -1.0
    );
};

using HelmfishEngine = StrategicNavigator;

}  // namespace nereus_rt
