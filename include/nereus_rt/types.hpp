#pragma once
/**
 * Core mathematical types, coordinate frames, prediction fidelity tiers,
 * validity flags, and fixed-size POD IPC contracts for NEREUS RT.
 *
 * Coordinate & unit conventions (strict SI):
 * - World position: local ENU metres (East, North).
 * - Heading psi: radians clockwise from True North (0 = North, +pi/2 = East).
 * - Body velocity nu = [u, v, r]: surge forward [m/s], sway starboard [m/s], yaw rate CW [rad/s].
 * - Controls ctrl = [rudder_rad, rps, az_left_rad, az_right_rad].
 */

#include <array>
#include <cstdint>
#include <cstring>

namespace nereus_rt {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr int kHorizonSteps = 120;         // 1 Hz steps out to 120 s
inline constexpr int kMaxVessels = 256;           // Active tracked IPC & risk target window
inline constexpr int kMaxSimulatedVessels = 10000;// Maximum background procedural world population
inline constexpr int kMaxBgMarkers = 512;         // Spatial-ring background traffic visualization contacts
inline constexpr int kMaxWaypoints = 32;          // Bounded voyage plan waypoints
inline constexpr int kMaxLandmarks = 16;          // Bounded coastal radar landmarks
inline constexpr int kMaxRadarDetections = 64;    // Bounded radar detections per scan
inline constexpr uint64_t kLiveDataMaxAgeNs = 1500000000ULL;

inline bool live_timestamp_is_fresh(uint64_t timestamp, uint64_t now) {
    return timestamp != 0 && timestamp <= now && now - timestamp <= kLiveDataMaxAgeNs;
}

struct BackgroundVesselMarker {
    float east_m = 0.0f;
    float north_m = 0.0f;
    float psi_rad = 0.0f;
    uint8_t archetype = 0;
    uint8_t is_swarm = 0;
    uint16_t flags = 0;
};

using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;
using State6 = std::array<double, 6>;   // [E, N, psi, u, v, r]
using State9 = std::array<double, 9>;   // [E, N, psi, u, v, r, d_u, d_v, d_r]
using Control4 = std::array<double, 4>; // [rudder, rps, az_l, az_r]
using Cov2x2 = std::array<double, 4>;   // [ee, en, ne, nn]
using Trajectory120 = std::array<double, kHorizonSteps * 6>;
using Controls120 = std::array<double, kHorizonSteps * 4>;
using Cov2x2_120 = std::array<double, kHorizonSteps * 4>;

enum class PredictionTier : uint8_t {
    TIER0_KINEMATIC_CV = 0,
    TIER1_KINEMATIC_CTRV = 1,
    TIER2_COARSE_PHYSICS_MMG = 2,
    TIER3_CALIBRATED_PHYSICS = 3,
    TIER4_HYBRID_PH_V3 = 4
};

enum class RiskTier : uint8_t {
    LOW = 0,
    MODERATE = 1,
    HIGH = 2,
    CRITICAL = 3
};

enum class EncounterType : uint8_t {
    NONE = 0,
    SAFE_MONITOR = 1,
    OVERTAKING = 2,
    CROSSING_GIVE_WAY = 3,
    CROSSING_STAND_ON = 4,
    HEAD_ON = 5,
    BEING_OVERTAKEN = 6,
    PARALLEL_NAV = 7,
    DIVERGING = 8,
    RESTRICTED_VIS_RADAR = 9,
    SPECIAL_PRIVILEGED = 10,
    AMBIGUOUS_UNCERTAIN = 11
};

enum class NavOperatingMode : uint8_t {
    ROUTE_FOLLOWING = 0,
    SCRIPTED_ENCOUNTER = 1,
    EXPERIMENTAL_AVOIDANCE = 2
};

enum class VisibilityRegime : uint8_t {
    IN_SIGHT = 0,
    RESTRICTED_VISIBILITY = 1
};

enum class WaterwayType : uint8_t {
    OPEN_SEA = 0,
    NARROW_CHANNEL = 1,
    TSS = 2
};

enum class EnvironmentPreset : uint8_t {
    OPEN_SEA = 0,
    COASTAL_WATERS = 1,
    PORT_APPROACH = 2,
    SHIPPING_CORRIDORS = 3,
    FISHING_GROUNDS = 4,
    ANCHORAGE = 5,
    MIXED_MARITIME = 6,
    RESTRICTED_WATERS = 7
};

enum class VesselArchetype : uint8_t {
    CONTAINER_SHIP = 0,
    TANKER = 1,
    BULK_CARRIER = 2,
    ROPAX_FERRY = 3,
    GENERAL_CARGO = 4,
    COASTAL_COASTER = 5,
    OFFSHORE_SUPPLY = 6,
    HIGH_SPEED_CRAFT = 7,
    TUG_TOW = 8,
    FISHING_TRAWLER = 9,
    SAILING_YACHT = 10,
    PILOT_BOAT = 11,
    PATROL_SAR = 12,
    WORKBOAT = 13
};

enum class TargetBehaviorPolicy : uint8_t {
    STEADY_TRANSIT = 0,
    CAUTIOUS_COLREG = 1,
    STANDARD_COLREG = 2,
    LATE_MANOEUVRING = 3,
    NON_COOPERATIVE = 4,
    BLUNDER_WRONG_WAY = 5,
    FISHING_ERRATIC = 6,
    ANCHORED_DRIFTING = 7,
    HIGH_SPEED_CROSSING = 8,
    CONVOY_FOLLOWER = 9,
    ADVERSARIAL_SWARM = 10
};

enum class HazardZoneType : uint8_t {
    COAST_SHOAL = 0,
    CHANNEL_BOUNDARY = 1,
    FISHING_ZONE = 2,
    ANCHORAGE_BASIN = 3,
    SHIPPING_CORRIDOR = 4
};

enum class TrafficBehaviorPreset : uint8_t {
    INDEPENDENT_COMMERCIAL = 0,
    COOPERATIVE_COLREG = 1,
    NON_COOPERATIVE = 2,
    DELAYED_OR_INAPPROPRIATE = 3,
    DETERMINISTIC_STRESS = 4
};

struct C4EventIntent {
    uint8_t valid = 0;
    double onset_prob = 0.0;
    double time_to_onset_s = 120.0;
    double magnitude_rad = 0.0;
    double duration_frac = 0.0;
    double dir_port_prob = 0.0;
    double dir_steady_prob = 1.0;
    double dir_stbd_prob = 0.0;
};

enum class VesselClass : uint8_t {
    POWER_DRIVEN = 0,
    SAILING = 1,
    FISHING = 2,
    RAM = 3,
    NUC = 4,
    CBD = 5,
    PILOT = 6,
    UNKNOWN_CLASS = 7
};

enum class VesselNavStatus : uint8_t {
    UNDERWAY_USING_ENGINE = 0,
    AT_ANCHOR = 1,
    NOT_UNDER_COMMAND = 2,
    RESTRICTED_MANOEUVRABILITY = 3,
    CONSTRAINED_BY_DRAUGHT = 4,
    MOORED = 5,
    AGROUND = 6,
    ENGAGED_IN_FISHING = 7,
    UNDERWAY_SAILING = 8,
    UNKNOWN_STATUS = 255
};

enum class ColregRole : uint8_t {
    NONE = 0,
    GIVE_WAY = 1,
    STAND_ON = 2,
    MUTUAL_STARBOARD = 3,
    RESTRICTED_PRECAUTION = 4,
    UNCERTAIN_CONSERVATIVE = 5
};

enum class EncounterPhase : uint8_t {
    DETECTED = 0,
    MONITORING = 1,
    ENCOUNTER_ESTABLISHED = 2,
    GIVE_WAY_REQUIRED = 3,
    STAND_ON_MONITORING = 4,
    STAND_ON_ACTION_PERMITTED = 5,
    EMERGENCY_ACTION_REQUIRED = 6,
    MANOEUVRE_IN_PROGRESS = 7,
    PASSING = 8,
    PAST_AND_CLEAR = 9,
    INDETERMINATE = 10
};

namespace ColregRuleMask {
inline constexpr uint32_t NONE = 0u;
inline constexpr uint32_t R2_RESPONSIBILITY = 1u << 0;
inline constexpr uint32_t R5_LOOKOUT = 1u << 1;
inline constexpr uint32_t R6_SAFE_SPEED = 1u << 2;
inline constexpr uint32_t R7_RISK_COLLISION = 1u << 3;
inline constexpr uint32_t R8_ACTION_AVOID = 1u << 4;
inline constexpr uint32_t R9_NARROW_CHANNEL = 1u << 5;
inline constexpr uint32_t R10_TSS = 1u << 6;
inline constexpr uint32_t R13_OVERTAKING = 1u << 7;
inline constexpr uint32_t R14_HEAD_ON = 1u << 8;
inline constexpr uint32_t R15_CROSSING = 1u << 9;
inline constexpr uint32_t R16_GIVE_WAY = 1u << 10;
inline constexpr uint32_t R17_STAND_ON = 1u << 11;
inline constexpr uint32_t R18_RESPONSIBILITIES = 1u << 12;
inline constexpr uint32_t R19_RESTRICTED_VIS = 1u << 13;
}  // namespace ColregRuleMask

enum class OperationalMode : uint8_t {
    NOMINAL_HYBRID = 0,
    DEGRADED_PHYSICS_ONLY = 1,
    DEGRADED_GNSS_DENIED_RADAR = 2,
    DEGRADED_DEADLINE_SHEDDING = 3,
    DEGRADED_KINEMATIC_FALLBACK = 4,
    STALE_INVALID = 5
};

namespace ValidityBit {
inline constexpr uint32_t VALID = 0u;
inline constexpr uint32_t GNSS_UNAVAILABLE = 1u << 0;
inline constexpr uint32_t GNSS_CORRUPTED_REJECTED = 1u << 1;
inline constexpr uint32_t RADAR_UNAVAILABLE = 1u << 2;
inline constexpr uint32_t SENSOR_DISAGREEMENT = 1u << 3;
inline constexpr uint32_t NEURAL_SERVICE_DOWN = 1u << 4;
inline constexpr uint32_t OOD_ABSTAIN_ACTIVE = 1u << 5;
inline constexpr uint32_t DEADLINE_SHEDDING = 1u << 6;
inline constexpr uint32_t STALE_OUTPUT = 1u << 7;
inline constexpr uint32_t UNCALIBRATED_VESSEL = 1u << 8;
}  // namespace ValidityBit

struct Ellipse2D {
    double semi_major_m = 0.0;
    double semi_minor_m = 0.0;
    double angle_rad = 0.0;  // CW from North
    double area_m2 = 0.0;
};

struct VesselSafetyDomain {
    double fore_m = 160.0;
    double aft_m = 80.0;
    double stbd_m = 45.0;
    double port_m = 35.0;
};

struct StationaryLandmark {
    uint32_t id = 0;
    char label[16]{};
    double east_m = 0.0;
    double north_m = 0.0;
    double height_m = 15.0;
    double rcs = 0.7;
    char racon_code = '\0';
};

struct PolarRadarDetection {
    uint32_t target_id = 0;
    uint8_t is_landmark = 0;
    char racon_code = '\0';
    double timestamp_s = 0.0;
    double range_m = 0.0;
    double rel_bearing_rad = 0.0;
    double range_std_m = 8.0;
    double bearing_std_rad = 0.012;
    double confidence = 1.0;
};

struct SensorChannelObservation {
    uint8_t present = 0;
    uint8_t valid = 0;
    uint32_t sequence = 0;
    double acquisition_s = 0.0;
    double receipt_s = 0.0;
    double value[3]{};
    double variance[3]{};
};

struct Waypoint {
    uint32_t id = 0;
    char label[24]{};
    double east_m = 0.0;
    double north_m = 0.0;
    double planned_speed_mps = 6.0;
    double turn_radius_m = 220.0;
    double arrival_radius_m = 110.0;
    double xtd_limit_m = 120.0;
};

struct VoyagePlan {
    uint32_t version = 1;
    char route_name[32]{"coastal_approach"};
    uint8_t active = 1;
    uint8_t reversed = 0;
    uint8_t loop_route = 0;
    uint32_t waypoint_count = 0;
    uint32_t active_leg_idx = 0;
    Waypoint waypoints[kMaxWaypoints]{};
};

struct RouteProgress {
    uint32_t route_version = 1;
    uint32_t active_leg_idx = 0;
    uint32_t active_wp_id = 0;
    char active_wp_label[24]{};
    char final_dest_label[24]{};
    double leg_course_rad = 0.0;
    double leg_length_m = 0.0;
    double along_track_m = 0.0;
    double cross_track_error_m = 0.0;  // signed (+ starboard of leg, - port of leg)
    double xtd_limit_m = 120.0;
    double dist_to_next_wp_m = 0.0;
    double total_remaining_m = 0.0;
    double route_progress_frac = 0.0;
    double wheel_over_e = 0.0;
    double wheel_over_n = 0.0;
    double turn_radius_m = 220.0;
    double arrival_radius_m = 110.0;
    double planned_speed_mps = 6.0;
    double eta_next_s = 0.0;
    double eta_dest_s = 0.0;
    double heading_setpoint_rad = 0.0;
    uint8_t waypoint_reached_flag = 0;
    uint8_t route_completed = 0;
    uint8_t xtd_exceeded = 0;
    uint8_t exp_avoidance_active = 0;
    uint8_t returning_to_route = 0;
};

enum class AvoidanceState : uint8_t {
    MONITOR = 0,
    PLAN = 1,
    COMMIT = 2,
    EXECUTE = 3,
    VERIFY = 4,
    RECOVER = 5,
    CLEAR = 6
};

enum class SearchProfile : uint8_t {
    AUTO = 0,
    NORMAL = 1,
    DEEP = 2,
    EMERGENCY = 3,
    SWARM_SURVIVAL = 4
};

enum class SearchTerminationReason : uint8_t {
    NO_ACTION_SAFE = 0,
    SAFE_PLAN_FOUND = 1,
    COMMITTED_PLAN_VALID = 2,
    SEARCH_IN_PROGRESS = 3,
    SEARCH_BUDGET_EXHAUSTED = 4,
    NO_FEASIBLE_CANDIDATE_FOUND = 5,
    ESCAPE_CORRIDOR_UNCERTAIN = 6,
    TEMPORARILY_TRAPPED = 7,
    UNRESOLVED_COLLISION_RISK = 8,
    EMERGENCY_RISK_MINIMIZATION = 9,
    CONFLICTING_OBLIGATIONS = 10
};

inline constexpr int kMaxPlanSegments = 6;
inline constexpr int kMaxCorridorOverlays = 6;
inline constexpr int kMaxAltContinuations = 2;
inline constexpr int kAltPts = 15;

enum class HeadingRefMode : uint8_t {
    RELATIVE_FIXED = 0,         // Offset relative to frozen snapshot/route reference heading
    ABSOLUTE = 1,               // World-frame East-of-North absolute heading
    DYNAMIC_ROUTE_LOS = 2,      // Dynamic active-leg line-of-sight route following
    DYNAMIC_ROUTE_INTERCEPT = 3 // Dynamic forward route-interception guidance
};

inline const char* heading_ref_mode_name(HeadingRefMode m) {
    switch (m) {
        case HeadingRefMode::RELATIVE_FIXED: return "RELATIVE_FIXED";
        case HeadingRefMode::ABSOLUTE: return "ABSOLUTE";
        case HeadingRefMode::DYNAMIC_ROUTE_LOS: return "DYNAMIC_ROUTE_LOS";
        case HeadingRefMode::DYNAMIC_ROUTE_INTERCEPT: return "DYNAMIC_ROUTE_INTERCEPT";
    }
    return "RELATIVE_FIXED";
}

struct TacticalSegmentSummary {
    double course_offset_rad = 0.0;
    double abs_heading_rad = 0.0;
    double ref_heading_rad = 0.0;
    double speed_mps = 6.0;
    double speed_scale = 1.0;
    double duration_s = 60.0;
    uint8_t action_kind = 0;  // 0=HOLD_ROUTE, 1=ALTER_COURSE, 2=SPEED_TRIM, 3=HOLD_CLEAR, 4=RECOVER, 5=EMERGENCY_BRAKE
    uint8_t completed = 0;
    HeadingRefMode heading_mode = HeadingRefMode::RELATIVE_FIXED;
    uint8_t use_abs_heading = 0;
};

struct EscapeCorridorOverlay {
    double bearing_rel_rad = 0.0;
    double abs_bearing_rad = 0.0;
    double width_deg = 0.0;
    double start_t_s = 0.0;
    double open_until_s = 120.0;
    double clear_dist_m = 0.0;
    uint8_t reachable = 0;
    uint8_t selected = 0;
};

struct AltContinuationOverlay {
    uint8_t valid = 0;
    double min_cpa_m = 0.0;
    double score = 0.0;
    char pv_short[64]{};
    double e[kAltPts]{};
    double n[kAltPts]{};
    double t[kAltPts]{};
};

struct CandidateManoeuvrePlan {
    uint64_t tick_seq = 0;
    uint64_t monotonic_ns = 0;
    double sim_time_s = 0.0;
    uint32_t reset_epoch = 1;
    uint32_t plan_id = 0;
    uint32_t plan_generation = 0;
    uint64_t state_snapshot_id = 0;
    double source_sim_time_s = 0.0;
    uint8_t snapshot_valid = 1;
    AvoidanceState avoidance_state = AvoidanceState::MONITOR;
    SearchProfile search_profile = SearchProfile::NORMAL;
    SearchTerminationReason termination_reason = SearchTerminationReason::NO_ACTION_SAFE;
    HeadingRefMode active_heading_mode = HeadingRefMode::DYNAMIC_ROUTE_LOS;
    uint8_t experimental_enabled = 0;
    uint8_t manoeuvre_active = 0;
    uint8_t infeasible = 0;
    uint8_t emergency_action_active = 0;
    uint8_t conflicting_obligations = 0;
    uint8_t speed_reduction_selected = 0;
    uint8_t returning_to_route = 0;
    uint8_t recovery_feasible = 1;
    uint8_t corridor_exceeded = 0;
    uint8_t search_budget_exhausted = 0;
    uint8_t segment_count = 1;
    uint8_t current_segment_idx = 0;
    uint8_t requested_depth = 3;
    uint8_t completed_depth = 1;
    uint8_t beam_width_used = 12;
    uint8_t refinement_level = 0;
    uint16_t relevant_target_count = 0;
    uint16_t escape_corridor_count = 0;
    double ref_heading_rad = 0.0;
    double course_offset_rad = 0.0;
    double speed_scale = 1.0;
    double cmd_heading_rad = 0.0;
    double cmd_speed_mps = 6.0;
    double intercept_e_m = 0.0;
    double intercept_n_m = 0.0;
    double max_route_deviation_m = 0.0;
    double expected_recovery_time_s = 0.0;
    double min_predicted_cpa_m = 0.0;
    double min_hull_clearance_m = 999.0;
    double no_action_cpa_m = 0.0;
    double worst_hypothesis_cpa_m = 0.0;
    double max_intrusion_prob = 0.0;
    double secondary_risk_score = 0.0;
    double remaining_manoeuvrability = 1.0;
    double entrapment_risk = 0.0;
    double horizon_s = 600.0;
    double search_us = 0.0;
    double search_budget_us = 18000.0;
    double segment_elapsed_s = 0.0;
    double segment_remaining_s = 0.0;
    uint32_t nodes_evaluated = 0;
    uint32_t candidates_generated = 0;
    uint32_t candidates_rejected = 0;
    uint32_t completed_rollouts = 0;
    uint32_t replan_count = 0;
    uint32_t plan_switch_count = 0;
    uint32_t unnecessary_interventions = 0;
    uint64_t commit_until_ns = 0;
    uint32_t blocking_target_id = 0;
    // Anytime Incumbent-Challenger Optimization Diagnostics (read-only HMI telemetry; never alters commands)
    double incumbent_age_s = 0.0;
    double incumbent_score = 0.0;
    double best_challenger_score = 0.0;
    double best_challenger_cpa_m = 0.0;
    double best_challenger_max_xte_m = 0.0;
    double best_challenger_recovery_s = 0.0;
    double best_challenger_offset_rad = 0.0;
    double best_challenger_speed_mps = 0.0;
    uint32_t challenger_count = 0;
    uint8_t challenger_strategy = 0;  // 0=NONE,1=COURSE,2=SPEED,3=MULTISTAGE,4=RECOVERY,5=NOMINAL
    uint8_t challenger_accepted = 0;
    uint8_t safety_margin_satisfied = 1;
    uint32_t strategy_evals[5]{};     // [COURSE, SPEED, MULTISTAGE, RECOVERY, NOMINAL]
    char challenger_reason[64]{"NONE"};
    char maintain_reason[64]{"HOLD_INCUMBENT"};
    char replan_reason[64]{"MONITOR"};
    char diagnostic_text[160]{"Normal route monitoring"};
    char pv_text[192]{"PV: Hold planned route (no action required)"};
    char summary_text[192]{};
    static constexpr int kCandPts = 30;  // 10 s intervals -> 300 s horizon preview (180/300/600s search)
    double cand_e[kCandPts]{};
    double cand_n[kCandPts]{};
    double cand_t[kCandPts]{};
    TacticalSegmentSummary segments[kMaxPlanSegments]{};
    EscapeCorridorOverlay corridors[kMaxCorridorOverlays]{};
    AltContinuationOverlay alt_plans[kMaxAltContinuations]{};
};

struct TrafficVesselTelemetry {
    uint32_t vessel_id = 0;
    char name[24]{};
    uint8_t active = 0;
    uint8_t has_ais = 1;
    uint8_t has_radar = 1;
    uint8_t ais_status_discrepancy = 0;
    VesselClass vessel_class = VesselClass::POWER_DRIVEN;
    VesselNavStatus nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
    VesselArchetype archetype = VesselArchetype::GENERAL_CARGO;
    TargetBehaviorPolicy behavior_policy = TargetBehaviorPolicy::STEADY_TRANSIT;
    uint8_t is_swarm = 0;
    uint8_t sim_fidelity = 2;  // 0=kinematic, 1=farfield Euler, 2=MMG RK4
    double loa_m = 90.0;
    double beam_m = 15.0;
    double sog_mps = 0.0;
    double cog_rad = 0.0;
    State6 state{};  // [E, N, psi, u, v, r]
    double pos_std_m = 3.0;
    double timestamp_s = 0.0;
};

struct TelemetrySnapshot {
    uint64_t tick_seq = 0;
    uint64_t monotonic_ns = 0;
    double sim_time_s = 0.0;
    uint32_t reset_epoch = 1;
    uint8_t darus_calibrated = 1;
    uint8_t control_leg = 0;
    NavOperatingMode nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway = WaterwayType::OPEN_SEA;
    EnvironmentPreset env_preset = EnvironmentPreset::PORT_APPROACH;
    uint64_t world_seed = 20261215ULL;
    RouteProgress route_progress{};
    State6 own_truth{};  // Observational ground truth ONLY (never read by EKF!)
    SensorChannelObservation gnss_pos;
    SensorChannelObservation gyro_heading;
    SensorChannelObservation gyro_rot;
    SensorChannelObservation speed_log_body;
    SensorChannelObservation gnss_vel_earth;
    Control4 actuators{};
    Vec2 wind_en{};
    Vec2 current_en{};
    uint8_t wind_valid = 0;
    TrafficBehaviorPreset traffic_behavior = TrafficBehaviorPreset::INDEPENDENT_COMMERCIAL;
    uint8_t operational_plan_valid = 0;
    Controls120 operational_plan{};
    uint32_t simulated_vessel_count = 0;
    uint32_t tracked_vessel_count = 0;
    uint32_t mmg_active_count = 0;
    uint32_t swarm_active_count = 0;
    uint32_t spawn_events_total = 0;
    uint32_t despawn_events_total = 0;
    uint32_t director_encounters_total = 0;
    uint32_t landmark_count = 0;
    StationaryLandmark landmarks[kMaxLandmarks]{};
    uint32_t radar_det_count = 0;
    PolarRadarDetection radar_detections[kMaxRadarDetections]{};
    uint32_t traffic_count = 0;
    TrafficVesselTelemetry traffic[kMaxVessels]{};
    uint32_t bg_marker_count = 0;
    BackgroundVesselMarker bg_markers[kMaxBgMarkers]{};
};

struct SensorHealthReport {
    double gnss_reliability = 1.0;
    double radar_reliability = 1.0;
    double gyro_reliability = 1.0;
    double log_reliability = 1.0;
    double gnss_nis = 0.0;
    double radar_nis = 0.0;
    double vel_disagreement_mps = 0.0;
    uint8_t gnss_available = 1;
    uint8_t radar_available = 1;
    uint8_t sensor_disagreement = 0;
    uint8_t gnss_denied_mode = 0;
    uint8_t gnss_corrupted_active = 0;
    uint8_t do_surge_saturated = 0;
    uint8_t do_sway_saturated = 0;
    uint8_t do_yaw_saturated = 0;
    uint32_t radar_fixes_accepted = 0;
    uint32_t gnss_rejected_count = 0;
};

struct EstimatedVesselState {
    uint64_t tick_seq = 0;
    uint64_t monotonic_ns = 0;
    double sim_time_s = 0.0;
    uint32_t reset_epoch = 1;
    uint8_t initialized = 0;
    uint8_t darus_calibrated = 1;
    State9 state9{};              // [E, N, psi, u, v, r, d_u, d_v, d_r]
    double cov9_diag[9]{};
    double pos_cov_2x2[4]{};
    Control4 actuators{};
    Vec2 wind_en{};
    uint8_t wind_valid = 0;
    double uncertainty_scale = 1.0;
    SensorHealthReport health;
};

struct VesselPredictionResult {
    uint32_t vessel_id = 0;
    uint8_t is_ownship = 0;
    uint8_t valid = 0;
    uint8_t is_shifted_cache = 0;
    PredictionTier tier_used = PredictionTier::TIER1_KINEMATIC_CTRV;
    PredictionTier dominant_contributor = PredictionTier::TIER1_KINEMATIC_CTRV;
    RiskTier risk_tier = RiskTier::LOW;
    uint32_t validity_bits = ValidityBit::VALID;
    uint64_t prediction_seq = 0;
    double issued_sim_time_s = 0.0;
    double freshness_age_s = 0.0;
    double eval_cadence_hz = 10.0;
    double ood_dk = 0.0;
    double ood_gate = 1.0;
    uint8_t ood_abstain = 0;
    double compute_us = 0.0;
    double neural_gate_weight = 0.0;
    char configured_model[48]{"GRIFFITH_1.0"};
    char requested_model[48]{"GRIFFITH_B3_Causal_C4_TCN"};
    char executed_model[48]{"Kinematic_CTRV_Warmup"};
    char actual_contributing_model[48]{"Kinematic_CTRV_Warmup"};
    char fallback_model[48]{"none"};
    char degradation_reason[64]{"NONE"};
    C4EventIntent steering_intent{};
    double b3_weights[24]{};
    double b3_model_shares[5]{};  // [CV, CTRV, CAcc, Physics, PH_V4]
    // Downsampled/full 120s predictions at 1s steps: [E, N, psi, u, v, r]
    Trajectory120 trajectory{};
    // Horizon endpoints 15s, 30s, 60s, 120s (indices 14, 29, 59, 119)
    Cov2x2_120 cov_xy{};
    double p3_radii[kHorizonSteps]{};
    Ellipse2D ellipses_p3[kHorizonSteps]{};
};

struct TargetCollisionRisk {
    uint32_t target_id = 0;
    char name[24]{};
    EncounterType encounter = EncounterType::SAFE_MONITOR;
    RiskTier risk_tier = RiskTier::LOW;
    ColregRole own_role = ColregRole::NONE;
    ColregRole tgt_role = ColregRole::NONE;
    EncounterPhase phase = EncounterPhase::DETECTED;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    VesselClass tgt_class = VesselClass::POWER_DRIVEN;
    VesselNavStatus tgt_nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
    uint32_t colreg_rule_mask = 0u;
    double classification_confidence = 1.0;
    double range_now_m = 0.0;
    double bearing_rel_rad = 0.0;
    double bearing_rate_rps = 0.0;
    double tgt_aspect_rad = 0.0;
    double closing_speed_mps = 0.0;
    double linear_cpa_m = 0.0;
    double linear_tcpa_s = 0.0;
    double nonlinear_cpa_m = 0.0;
    double nonlinear_tcpa_s = 0.0;
    double own_cpa_e = 0.0;
    double own_cpa_n = 0.0;
    double tgt_cpa_e = 0.0;
    double tgt_cpa_n = 0.0;
    double cpa_uncertainty_m = 0.0;
    double domain_intrusion_prob = 0.0;
    double risk_score = 0.0;  // [0, 1]
    uint8_t domain_breach_predicted = 0;
    uint8_t latched_overtaking = 0;
    uint8_t intervention_permitted = 0;
    uint8_t intervention_required = 0;
    uint8_t target_manoeuvre_observed = 0;
    uint8_t ais_uncertain = 0;
    char reason_text[192]{};
    char limitations_text[128]{};
};

struct CycleTimingStats {
    uint64_t cycle_count = 0;
    uint64_t deadline_misses = 0;
    double last_us = 0.0;
    double min_us = 0.0;
    double median_us = 0.0;
    double mean_us = 0.0;
    double p95_us = 0.0;
    double p99_us = 0.0;
    double p999_us = 0.0;
    double max_us = 0.0;
    double jitter_us = 0.0;
    double cpu_budget_used_pct = 0.0;
};

struct FaultControlState {
    uint8_t gnss_denied = 0;
    uint8_t gnss_corrupted = 0;
    uint8_t radar_denied = 0;
    uint8_t neural_fault = 0;
    uint8_t cpu_stress_active = 0;
    uint8_t telemetry_delay_active = 0;
    uint8_t adaptive_scheduling_enabled = 1;
    uint8_t restricted_visibility_active = 0;
    uint8_t enable_plan_conditioned_preview = 1;
    uint8_t encounter_director_enabled = 1;
    uint8_t swarm_enabled = 0;
    uint8_t swarm_ratio_pct = 0;  // 0, 25, 50, 75, 100
    double sim_speed_multiplier = 1.0;  // 0.0 (pause), 1.0, 2.0, 5.0, 10.0
    NavOperatingMode nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
    TrafficBehaviorPreset traffic_behavior = TrafficBehaviorPreset::INDEPENDENT_COMMERCIAL;
    SearchProfile helmfish_profile = SearchProfile::AUTO;
    uint8_t helmfish_eco_enabled = 0;
    uint32_t target_vessel_count = 6;
    uint32_t reset_epoch = 1;
    uint32_t route_edit_seq = 1;
    uint32_t helmfish_control_seq = 0;
    uint64_t world_seed = 20261215ULL;
    char scenario_name[32]{"port_approach"};
};

}  // namespace nereus_rt
