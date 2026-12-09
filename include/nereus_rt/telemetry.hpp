#pragma once
/**
 * Maritime Scenario Simulator & DaRUS CC-BY-4.0 Replay Driver.
 *
 * Strictly separated subsystems:
 * - RoutePlanner drives the active persistent VoyagePlan.
 * - SimulatedVesselController converts Navigation Operating Mode into helm/RPS commands
 *   (strictly open-loop w.r.t. prediction & risk in default ROUTE_FOLLOWING / SCRIPTED_ENCOUNTER).
 * - Multi-vessel realistic maritime scenarios (port_approach, open_sea, tss_corridor,
 *   crossing_lanes, narrow_channel, heavy_weather, restricted_vis, stress_density_128).
 */

#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_controller.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace nereus_rt {

struct CorridorSegment {
    uint32_t id = 0;
    char label[24]{};
    double e0 = 0.0;
    double n0 = 0.0;
    double e1 = 0.0;
    double n1 = 0.0;
    double half_width_m = 450.0;
    double speed_mps = 6.5;
    uint8_t bidirectional = 1;
};

struct WorldPolygonZone {
    static constexpr size_t kMaxVerts = 12;
    uint32_t id = 0;
    HazardZoneType type = HazardZoneType::FISHING_ZONE;
    char label[24]{};
    double center_e = 0.0;
    double center_n = 0.0;
    double bounding_radius_m = 800.0;
    uint32_t vert_count = 0;
    double vert_e[kMaxVerts]{};
    double vert_n[kMaxVerts]{};
};

struct RngStream {
    uint64_t state = 20261215ULL;

    void seed(uint64_t s) { state = (s != 0ULL) ? s : 0x9E3779B97F4A7C15ULL; }
    uint64_t next_u64();
    double uniform(double lo = 0.0, double hi = 1.0);
    double normal(double stddev = 1.0);
};

double target_equilibrium_rps(const MMGVesselParams& mp, double u_des);

struct SimTrafficActor {
    uint32_t vessel_id = 1;
    char name[24]{};
    double loa_m = 90.0;
    double beam_m = 15.0;
    double desired_speed_mps = 5.5;
    double max_speed_mps = 8.0;
    double rcs_factor = 1.0;
    VesselClass vessel_class = VesselClass::POWER_DRIVEN;
    VesselNavStatus nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
    VesselArchetype archetype = VesselArchetype::GENERAL_CARGO;
    TargetBehaviorPolicy behavior_policy = TargetBehaviorPolicy::STEADY_TRANSIT;
    uint8_t has_ais = 1;
    uint8_t ais_status_discrepancy = 0;
    uint8_t is_swarm = 0;
    uint8_t is_director_vessel = 0;
    uint8_t sim_fidelity = 2;  // 0=kinematic, 1=farfield Euler, 2=MMG RK4
    uint8_t active = 1;
    MMGVesselParams mmg;
    State6 state{};
    double nominal_heading_rad = 0.0;
    double target_heading_rad = 0.0;
    double turn_amplitude_rad = 0.0;
    double turn_freq_rad_s = 0.0;
    double wobble_phase_rad = 0.0;
    double rudder_cmd = 0.0;
    double rps_cmd = 3.0;
    double avoid_offset_rad = 0.0;
    double avoid_speed_scale = 1.0;
    double avoid_hold_until_s = -1e9;
    double anchor_e = 0.0;
    double anchor_n = 0.0;
    double spawn_time_s = 0.0;
    int32_t corridor_idx = -1;
    int32_t zone_idx = -1;
    bool give_way_responsive = false;
    double manoeuvre_at_s = 1e9;
    double manoeuvre_delta_hdg_rad = 0.0;
};

class MaritimeScenarioGenerator {
public:
    MaritimeScenarioGenerator() = default;

    static EnvironmentPreset parse_environment_preset(const std::string& name);
    static const char* environment_preset_name(EnvironmentPreset p);
    static const char* archetype_name(VesselArchetype a);
    static const char* policy_name(TargetBehaviorPolicy p);
    static void describe_world_features(
        const std::string& preset_or_scenario,
        uint64_t seed,
        std::vector<CorridorSegment>& out_corridors,
        std::vector<WorldPolygonZone>& out_zones
    );

    void configure(
        const std::string& scenario_name,
        const VesselParams& own_vp,
        uint32_t target_count = 6,
        uint64_t seed = 20261215ULL
    );

    /** Load DaRUS-2905 CC-BY-4.0 voyage JSON for real recorded hydrodynamic ownship motion. */
    bool load_darus_replay(const std::string& json_path);

    /** Apply route plan updates edited externally (UI / API). */
    void set_route_plan(const VoyagePlan& vp);
    const VoyagePlan& route_plan() const { return route_planner_.plan(); }
    RoutePlanner& route_planner() { return route_planner_; }

    /** Step world truth forward by dt_s and write TelemetrySnapshot directly into caller buffer (zero large stack frame). */
    void step_and_emit_into(
        double dt_s,
        const FaultControlState& faults,
        TelemetrySnapshot& out_snap,
        const CandidateManoeuvrePlan* opt_exp_plan = nullptr
    );

    /** Step world truth forward by dt_s and emit noisy causal TelemetrySnapshot with fault flags. */
    TelemetrySnapshot step_and_emit(
        double dt_s,
        const FaultControlState& faults,
        const CandidateManoeuvrePlan* opt_exp_plan = nullptr
    );

    const State6& own_truth() const { return own_truth_; }
    const Control4& own_control() const { return own_ctrl_; }
    const RouteProgress& latest_route_progress() const { return latest_progress_; }
    uint32_t cmd_reversal_count() const { return controller_.reversal_count(); }
    uint64_t tick_count() const { return tick_seq_; }
    const std::string& scenario_name() const { return scenario_name_; }
    EnvironmentPreset env_preset() const { return env_preset_; }
    uint64_t world_seed() const { return base_seed_; }
    const std::vector<CorridorSegment>& corridors() const { return corridors_; }
    const std::vector<WorldPolygonZone>& hazard_zones() const { return zones_; }
    const std::vector<SimTrafficActor>& world_actors() const { return traffic_; }
    uint32_t simulated_vessel_count() const { return static_cast<uint32_t>(traffic_.size()); }
    uint32_t mmg_active_count() const { return mmg_active_count_; }
    uint32_t swarm_active_count() const { return swarm_active_count_; }
    uint32_t spawn_events_total() const { return spawn_events_total_; }
    uint32_t despawn_events_total() const { return despawn_events_total_; }
    uint32_t director_encounters_total() const { return director_encounters_total_; }
    const Vec2& wind_en() const { return wind_en_; }
    const Vec2& current_en() const { return current_en_; }

private:
    std::string scenario_name_ = "port_approach";
    EnvironmentPreset env_preset_ = EnvironmentPreset::PORT_APPROACH;
    uint64_t base_seed_ = 20261215ULL;
    VesselParams own_vp_ = VesselParams::default_darus_patrol();
    RoutePlanner route_planner_;
    SimulatedVesselController controller_;
    RouteProgress latest_progress_{};

    State6 own_truth_{};
    Control4 own_ctrl_{0.0, 18.9, 0.0, 0.0};
    Vec2 base_current_en_{0.10, -0.04};
    Vec2 current_en_{0.10, -0.04};
    Vec2 base_wind_en_{3.8, -2.1};
    Vec2 wind_en_{3.8, -2.1};
    Vec2 wind_gust_en_{0.0, 0.0};
    VisibilityRegime base_visibility_ = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway_type_ = WaterwayType::OPEN_SEA;
    NavOperatingMode scenario_default_mode_ = NavOperatingMode::ROUTE_FOLLOWING;

    uint32_t active_reset_epoch_ = 1;
    uint32_t applied_route_edit_seq_ = 0;

    double sim_time_s_ = 0.0;
    double last_gnss_emit_s_ = -1e9;
    double last_radar_emit_s_ = -1e9;
    double last_interact_s_ = -1e9;
    double last_director_s_ = -1e9;
    uint64_t tick_seq_ = 0;
    uint32_t seq_gnss_ = 0;
    uint32_t seq_gyro_ = 0;
    uint32_t seq_log_ = 0;
    uint32_t next_vessel_id_ = 1;
    uint32_t next_director_pattern_ = 0;
    uint32_t mmg_active_count_ = 0;
    uint32_t swarm_active_count_ = 0;
    uint32_t spawn_events_total_ = 0;
    uint32_t despawn_events_total_ = 0;
    uint32_t director_encounters_total_ = 0;

    RngStream rng_world_;
    RngStream rng_weather_;
    RngStream rng_director_;
    RngStream rng_sensor_;

    std::array<StationaryLandmark, kMaxLandmarks> landmarks_{};
    uint32_t landmark_count_ = 0;
    std::vector<CorridorSegment> corridors_;
    std::vector<WorldPolygonZone> zones_;
    std::vector<SimTrafficActor> traffic_;
    uint32_t desired_target_count_ = 6;
    uint8_t swarm_enabled_ = 0;
    uint8_t swarm_ratio_pct_ = 0;

    bool darus_replay_active_ = false;
    Controls120 cached_op_plan_{};
    uint8_t cached_op_plan_valid_ = 0;
    double last_op_plan_sim_s_ = -1e9;
    std::vector<double> r_time_, r_east_, r_north_, r_psi_, r_u_, r_v_, r_r_;
    std::vector<double> r_rud_, r_rps_, r_azl_, r_azr_, r_we_, r_wn_;
    size_t replay_idx_ = 0;

    struct SpatialScratchEntry {
        uint64_t cell_key = 0;
        uint32_t idx = 0;
    };
    std::vector<SpatialScratchEntry> spatial_buf_;
    std::vector<std::pair<double, uint32_t>> rank_buf_;

    void build_world_features();
    void spawn_landmarks();
    SimTrafficActor build_procedural_actor(
        uint32_t id,
        bool on_horizon_rim,
        double obs_radius_m,
        bool force_swarm
    );
    bool is_spawn_clear(double e, double n, double loa_m) const;
    void spawn_traffic(uint32_t target_count, bool reset_existing);
    void apply_swarm_assignments(uint8_t enabled, uint8_t ratio_pct);
    void step_target_interactions();
    void step_encounter_director(bool enabled);
    void maintain_rolling_horizon(const FaultControlState& faults);
    void extend_route_if_needed();
};

}  // namespace nereus_rt
