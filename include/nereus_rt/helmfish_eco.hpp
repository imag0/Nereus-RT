#pragma once

#include "nereus_rt/types.hpp"

namespace nereus_rt {
namespace ipc {
struct PredictionBundle;
struct CollisionRiskBundle;
}

enum class EcoReason : uint64_t {
    DISABLED, PROFILE_AUTO, INELIGIBLE_WATERS, INVALID_INPUT, TRAFFIC_RISK,
    ROUTE_CHANGED, INPUT_CHANGED, PLAN_REQUIRED, STABILIZING, REFRESH_DUE, VERIFIED_HOLD
};

const char* eco_reason_name(EcoReason reason);

// One writer publishes this snapshot. Fields are 64-bit for the diagnostic slot.
struct HelmfishWorkStatus {
    uint64_t monotonic_ns = 0;
    uint64_t reset_epoch = 0;
    uint64_t control_seq = 0;
    uint64_t enabled = 0;
    uint64_t eligible = 0;
    uint64_t active = 0;
    EcoReason reason = EcoReason::DISABLED;
    EcoReason last_transition = EcoReason::DISABLED;
    uint64_t searches_executed = 0;
    uint64_t searches_avoided = 0;
    uint64_t plan_reuses = 0;
    uint64_t plan_invalidations = 0;
    uint64_t safety_overrides = 0;
    uint64_t stale_results = 0;
    double last_wall_us = 0.0;
    double wall_p95_us = 0.0;
    uint64_t planner_cpu_ns = 0;
    uint64_t planner_cpu_samples = 0;
    uint64_t planner_cpu_cycles = 0;
    uint64_t gate_cpu_cycles = 0;
    uint64_t verified_monitor_cycles = 0;
    uint64_t verified_monitor_cycle_samples = 0;
    uint64_t reuse_gate_cycles = 0;
    uint64_t reuse_gate_cycle_samples = 0;
    uint64_t gate_cpu_ns = 0;
    uint64_t gate_cpu_samples = 0;
    uint64_t verified_monitor_cpu_ns = 0;
    uint64_t verified_monitor_samples = 0;
    uint64_t reuse_gate_cpu_ns = 0;
    uint64_t reuse_gate_samples = 0;
};

struct EcoObservation {
    static constexpr size_t max_contacts = 16;
    static constexpr size_t forecast_points = 3;

    struct Contact {
        uint32_t id = 0;
        TargetBehaviorPolicy behavior{};
        VesselClass vessel_class{};
        VesselNavStatus nav_status{};
        PredictionTier tier{};
        EncounterType encounter{};
        double loa_m = 0.0;
        double beam_m = 0.0;
        double uncertainty_m = 0.0;
        State6 state{};
        std::array<Vec2, forecast_points> forecast{};
    };

    EcoReason reason = EcoReason::INVALID_INPUT;
    uint64_t now_ns = 0;
    double sim_s = 0.0;
    uint32_t epoch = 0;
    uint32_t control_seq = 0;
    uint32_t route_edit_seq = 0;
    uint32_t route_version = 0;
    uint32_t leg = 0;
    uint32_t waypoint = 0;
    uint64_t world_seed = 0;
    TrafficBehaviorPreset behavior{};
    PredictionTier own_tier{};
    uint8_t wind_valid = 0;
    std::array<double, 9> own{};
    Control4 actuators{};
    Vec2 wind{};
    Vec2 current{};
    double heading_setpoint_rad = 0.0;
    double cross_track_m = 0.0;
    double planned_speed_mps = 0.0;
    size_t count = 0;
    std::array<Contact, max_contacts> contacts{};
};

EcoObservation observe_eco_inputs(const ipc::PredictionBundle& prediction,
                                  const ipc::CollisionRiskBundle& risks,
                                  const FaultControlState& controls, uint64_t now_ns);

bool eco_verified_hold(const CandidateManoeuvrePlan& plan);

class HelmfishEcoGate {
public:
    struct Decision {
        EcoReason reason = EcoReason::DISABLED;
        bool eligible = false;
        bool reuse = false;
        bool invalidate = false;
        bool safety_override = false;
        bool refresh_now = false;
    };

    // The certificate is the exact input of the latest completed planner evaluation.
    // Reuse never extends its timestamp and never grants manoeuvre authority.
    Decision check(const EcoObservation& observation, const EcoObservation& certificate,
                   const CandidateManoeuvrePlan& plan);
    void reset() { *this = {}; }

    static constexpr double dwell_s = 1.0;
    static constexpr double max_age_s = 1.8;
    static constexpr uint64_t max_age_ns = 1'800'000'000;

private:
    bool active_ = false;
    double quiet_since_ = -1.0;
    uint64_t rejected_certificate_ = 0;
    EcoObservation previous_{};
};

}  // namespace nereus_rt
