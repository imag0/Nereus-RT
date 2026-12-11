#pragma once
/**
 * Binary IPC Wire Protocol & Shared Memory Ring Layout for NEREUS RT.
 * All structures are trivially copyable fixed-size POD frames with explicit
 * sequence numbers, monotonic timestamps, and integrity tags.
 */

#include "nereus_rt/inference.hpp"
#include "nereus_rt/types.hpp"
#include "nereus_rt/helmfish_eco.hpp"
#ifdef NEREUS_PLATFORM_WINDOWS
#include "nereus_rt/neural_status.hpp"
#endif

#include <bit>
#include <cstdint>

namespace nereus_rt::ipc {

inline constexpr uint32_t kWireMagic = 0x4E525431u;  // "NRT1"
inline constexpr uint32_t kShmMagic = 0x4E525348u;   // "NRSH"
#ifdef NEREUS_PLATFORM_WINDOWS
inline constexpr uint32_t kShmVersion = 10;
#else
inline constexpr uint32_t kShmVersion = 9;
#endif

enum class MsgType : uint16_t {
    PING = 1,
    PONG = 2,
    HEARTBEAT_PULSE = 3,
    TELEMETRY_SNAPSHOT = 10,
    ESTIMATED_STATE = 11,
    NEURAL_INFER_REQ = 12,
    NEURAL_INFER_RESP = 13,
    PREDICTION_BUNDLE = 14,
    COLLISION_RISK_BUNDLE = 15,
    FAULT_CONTROL_SET = 20,
    SHUTDOWN = 255
};

enum class ServiceId : uint8_t {
    SUPERVISOR = 0,
    TELEMETRY = 1,
    ESTIMATOR = 2,
    NEURAL = 3,
    PREDICTOR = 4,
    COLLISION = 5
};

struct WireHeader {
    uint32_t magic = kWireMagic;
    uint16_t msg_type = 0;
    uint16_t sender_id = 0;
    uint32_t payload_bytes = 0;
    uint32_t crc32 = 0;
    uint64_t seq = 0;
    uint64_t monotonic_ns = 0;
};

struct HeartbeatPayload {
    uint8_t service_id = 0;
    uint8_t healthy = 1;
    uint8_t degraded = 0;
    uint8_t service_ready = 0;
    uint32_t pid = 0;
    uint64_t cycles_completed = 0;
    uint64_t service_ready_ns = 0;
    uint64_t valid_output_ns = 0;
    CycleTimingStats timing;
};

struct NeuralInferRequest {
    uint64_t seq = 0;
#ifdef NEREUS_PLATFORM_WINDOWS
    uint64_t deadline_ns = 0;  // Absolute QPC deadline on the same host.
#endif
    uint8_t fast_single_seed = 0;
    NeuralInputWindow window;
};

struct NeuralInferResponse {
    uint64_t seq = 0;
    uint8_t ok = 0;
    uint8_t ood_abstain = 0;
    uint8_t c4_used = 0;
    uint8_t ens3_used = 0;
    uint8_t e4_op_used = 0;
    double ood_dk = 0.0;
    double ood_gate = 1.0;
    double infer_us = 0.0;
    EncoderOutput encoder;
    std::array<double, 24> b3_weights{};
    Controls120 c4_fc4{};
    C4EventIntent steering_intent{};
    Trajectory120 a5_relax_traj{};
    Trajectory120 a5_traj{};
    Trajectory120 e4_op_traj{};
    Cov2x2_120 het_cov{};
};

struct PredictionBundle {
    uint64_t tick_seq = 0;
    uint64_t prediction_seq = 0;
    uint64_t monotonic_ns = 0;
    double sim_time_s = 0.0;
    uint32_t reset_epoch = 1;
    uint8_t raw_gnss_valid = 0;
    uint8_t has_layer_trajs = 0;
    NavOperatingMode nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway = WaterwayType::OPEN_SEA;
    RouteProgress route_progress{};
    Vec2 current_en{};
    Vec2 raw_gnss_pos{};
    State6 own_truth{};
    uint8_t control_leg = 0;
    double continuity_rmse_m = 0.0;
    double overall_continuity_rmse_m = 0.0;
    uint32_t tier_switch_count = 0;
    EstimatedVesselState own_est;
    VesselPredictionResult own_pred;
    Trajectory120 own_cv_traj{};
    Trajectory120 own_ctrv_traj{};
    Trajectory120 own_physics_traj{};
    Trajectory120 own_hybrid_raw_traj{};
    uint8_t has_plan_cond_traj = 0;
    Trajectory120 own_plan_cond_traj{};
    EnvironmentPreset env_preset = EnvironmentPreset::PORT_APPROACH;
    uint64_t world_seed = 20261215ULL;
    uint32_t simulated_vessel_count = 0;
    uint32_t tracked_vessel_count = 0;
    uint32_t mmg_active_count = 0;
    uint32_t swarm_active_count = 0;
    uint32_t neural_active_count = 0;
    uint32_t spawn_events_total = 0;
    uint32_t despawn_events_total = 0;
    uint32_t director_encounters_total = 0;
    uint32_t target_count = 0;
    TrafficVesselTelemetry targets[kMaxVessels]{};
    VesselPredictionResult target_preds[kMaxVessels]{};
    uint32_t bg_marker_count = 0;
    BackgroundVesselMarker bg_markers[kMaxBgMarkers]{};
    CycleTimingStats cycle_timing;
};

struct CollisionRiskBundle {
    uint64_t tick_seq = 0;
    uint64_t prediction_seq = 0;
    uint64_t monotonic_ns = 0;
    double sim_time_s = 0.0;
    uint32_t reset_epoch = 1;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway = WaterwayType::OPEN_SEA;
    uint32_t risk_oscillation_count = 0;
    uint32_t encounter_oscillation_count = 0;
    uint32_t target_count = 0;
    TargetCollisionRisk risks[kMaxVessels]{};
    CycleTimingStats risk_timing;
};

struct ResourceStatus {
    uint64_t tick_seq;
    uint64_t monotonic_ns;
    double sim_time_s;
    uint64_t target_count;
    uint64_t gnss_denied;
    uint64_t neural_fault;
    double cycle_p99_us;
};

// Every shared access in this compact, single-publisher diagnostic slot is
// atomic. A reader accepts only a complete even generation.
template <typename Snapshot>
struct AtomicStatusSlot {
    using Words = std::array<uint64_t, sizeof(Snapshot) / sizeof(uint64_t)>;
    static_assert(sizeof(Snapshot) == sizeof(Words));
    static_assert(__atomic_always_lock_free(sizeof(uint64_t), nullptr));

    void publish(const Snapshot& status) {
        const uint64_t writing = __atomic_load_n(&generation, __ATOMIC_SEQ_CST) | 1ULL;
        __atomic_store_n(&generation, writing, __ATOMIC_SEQ_CST);
        const auto data = std::bit_cast<Words>(status);
        for (size_t i = 0; i < words.size(); ++i) __atomic_store_n(&words[i], data[i], __ATOMIC_SEQ_CST);
        __atomic_store_n(&generation, writing + 1, __ATOMIC_SEQ_CST);
    }

    bool read(Snapshot& status) const {
        for (int attempt = 0; attempt < 4; ++attempt) {
            const uint64_t before = __atomic_load_n(&generation, __ATOMIC_SEQ_CST);
            if (before == 0 || (before & 1ULL)) continue;
            Words data{};
            for (size_t i = 0; i < words.size(); ++i) data[i] = __atomic_load_n(&words[i], __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&generation, __ATOMIC_SEQ_CST) == before) {
                status = std::bit_cast<Snapshot>(data);
                return true;
            }
        }
        return false;
    }

private:
    uint64_t generation = 0;
    Words words{};
};
using ResourceStatusSlot = AtomicStatusSlot<ResourceStatus>;

struct SharedTelemetryState {
    uint32_t magic = kShmMagic;
    uint32_t version = kShmVersion;
    uint64_t seq = 0;
    uint64_t pred_seq = 0;
    uint64_t risk_seq = 0;
    uint64_t avoid_seq = 0;
    uint64_t last_update_ns = 0;
    FaultControlState fault_ctrl;
    VoyagePlan route_plan;
    TelemetrySnapshot latest_telemetry;
    EstimatedVesselState latest_est;
    PredictionBundle latest_predictions;
    CollisionRiskBundle latest_risks;
    CandidateManoeuvrePlan latest_avoidance_plan;
    HeartbeatPayload heartbeats[6];
    ResourceStatusSlot resource_status;
    AtomicStatusSlot<HelmfishWorkStatus> helmfish_work;
#ifdef NEREUS_PLATFORM_WINDOWS
    // Independent publishers (supervisor, neural worker, predictor) never share a slot.
    uint64_t neural_process = 0;
    uint64_t neural_model = 0;
    AtomicStatusSlot<NeuralMetrics> neural_metrics;
    AtomicStatusSlot<NeuralServiceTiming> neural_service_timing;
#endif
};

// Each slot has a single publisher. A replacement publisher can complete the
// next write even if its predecessor exited during an odd generation.
template <typename Snapshot>
void publish_snapshot(uint64_t& generation, Snapshot& slot, const Snapshot& value) {
    const uint64_t writing = __atomic_load_n(&generation, __ATOMIC_RELAXED) | 1ULL;
    __atomic_store_n(&generation, writing, __ATOMIC_SEQ_CST);
    slot = value;
    __atomic_store_n(&generation, writing + 1, __ATOMIC_RELEASE);
}

template <typename Snapshot>
bool read_snapshot(const uint64_t& generation, const Snapshot& slot, Snapshot& value,
                   uint64_t* observed = nullptr) {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint64_t before = __atomic_load_n(&generation, __ATOMIC_ACQUIRE);
        if (before == 0 || (before & 1ULL)) continue;
        value = slot;
        __atomic_thread_fence(__ATOMIC_ACQ_REL);
        if (__atomic_load_n(&generation, __ATOMIC_ACQUIRE) == before) {
            if (observed) *observed = before;
            return true;
        }
    }
    return false;
}

uint32_t crc32_ieee(const void* data, size_t len);
bool valid_neural_reply(const WireHeader& header, const NeuralInferResponse& response, uint64_t expected_seq);

}  // namespace nereus_rt::ipc
