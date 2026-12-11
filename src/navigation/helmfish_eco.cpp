#include "nereus_rt/helmfish_eco.hpp"

#include "nereus_rt/ipc.hpp"
#include "nereus_rt/types.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {
namespace {

bool near(double a, double b, double limit) {
    return std::abs(a - b) <= limit;
}

bool heading_near(double a, double b, double limit) {
    return std::isfinite(a) && std::isfinite(b) && std::abs(wrap_pi(a - b)) <= limit;
}

bool vector_near(const Vec2& a, const Vec2& b, double limit) {
    return std::hypot(a[0] - b[0], a[1] - b[1]) <= limit;
}

constexpr std::array<size_t, EcoObservation::forecast_points> forecast_steps{29, 59, 117};

bool passive_encounter(EncounterType encounter) {
    return encounter == EncounterType::NONE || encounter == EncounterType::SAFE_MONITOR ||
        encounter == EncounterType::PARALLEL_NAV || encounter == EncounterType::DIVERGING;
}

template <typename State>
bool motion_near(const State& old, const State& current, double dt, double distance, double angle) {
    if (!heading_near(old[2], current[2], angle) ||
        !near(old[3], current[3], 0.4) || !near(old[4], current[4], 0.35) ||
        !near(old[5], current[5], 0.006)) return false;
    const auto velocity = body_to_earth_vel({old[3], old[4]}, old[2]);
    return vector_near({old[0] + velocity[0] * dt, old[1] + velocity[1] * dt},
                       {current[0], current[1]}, distance);
}

EcoReason change_from(const EcoObservation& old, const EcoObservation& now, bool check_forecast) {
    if (old.epoch != now.epoch || old.control_seq != now.control_seq ||
        old.route_edit_seq != now.route_edit_seq || old.route_version != now.route_version ||
        old.leg != now.leg || old.waypoint != now.waypoint || old.world_seed != now.world_seed ||
        !near(old.planned_speed_mps, now.planned_speed_mps, 0.05)) return EcoReason::ROUTE_CHANGED;
    const double dt = now.sim_s - old.sim_s;
    if (dt < 0 || !std::isfinite(dt) || old.count != now.count || old.behavior != now.behavior ||
        old.own_tier != now.own_tier || old.wind_valid != now.wind_valid ||
        !vector_near(now.wind, old.wind, 1.0) || !vector_near(now.current, old.current, 0.15) ||
        !motion_near(old.own, now.own, dt, 3.0, 0.06) ||
        !heading_near(old.heading_setpoint_rad, now.heading_setpoint_rad, 0.06) ||
        !near(old.cross_track_m, now.cross_track_m, 5.0) ||
        !near(old.actuators[0], now.actuators[0], 0.07) ||
        !near(old.actuators[1], now.actuators[1], 1.5) ||
        !near(old.actuators[2], now.actuators[2], 0.07) ||
        !near(old.actuators[3], now.actuators[3], 0.07)) return EcoReason::INPUT_CHANGED;
    for (size_t i = 0; i < now.count; ++i) {
        const auto& a = old.contacts[i];
        const auto& b = now.contacts[i];
        if (a.id != b.id || a.behavior != b.behavior || a.vessel_class != b.vessel_class ||
            a.nav_status != b.nav_status || a.tier != b.tier || a.encounter != b.encounter ||
            !near(a.loa_m, b.loa_m, 0.1) || !near(a.beam_m, b.beam_m, 0.1) ||
            !near(a.uncertainty_m, b.uncertainty_m, 2.0) ||
            !motion_near(a.state, b.state, dt, 8.0, 0.10)) return EcoReason::INPUT_CHANGED;
        if (check_forecast) {
            // Compare equal lead times with allowance for the short change in issue time.
            for (size_t j = 0; j < a.forecast.size(); ++j) {
                if (!vector_near(a.forecast[j], b.forecast[j], 22.0 + 14.0 * dt))
                    return EcoReason::INPUT_CHANGED;
            }
        }
    }
    return EcoReason::VERIFIED_HOLD;
}
}  // namespace

const char* eco_reason_name(EcoReason reason) {
    switch (reason) {
        case EcoReason::DISABLED: return "STRATEGIC_DISABLED";
        case EcoReason::PROFILE_AUTO: return "ECO_NOT_REQUESTED";
        case EcoReason::INELIGIBLE_WATERS: return "NAVIGATION_CONSTRAINT";
        case EcoReason::INVALID_INPUT: return "INPUT_UNAVAILABLE";
        case EcoReason::TRAFFIC_RISK: return "TRAFFIC_RISK_OR_COMPLEXITY";
        case EcoReason::ROUTE_CHANGED: return "ROUTE_CHANGED";
        case EcoReason::INPUT_CHANGED: return "INPUT_CHANGED";
        case EcoReason::PLAN_REQUIRED: return "FULL_PLAN_REQUIRED";
        case EcoReason::STABILIZING: return "STABILITY_HOLD";
        case EcoReason::REFRESH_DUE: return "VERIFICATION_DUE";
        case EcoReason::VERIFIED_HOLD: return "VERIFIED_NO_ACTION_REUSED";
    }
    return "UNKNOWN";
}

EcoObservation observe_eco_inputs(const ipc::PredictionBundle& pred,
                                  const ipc::CollisionRiskBundle& risks,
                                  const FaultControlState& fc, uint64_t now_ns) {
    EcoObservation out;
    out.now_ns = now_ns;
    out.sim_s = pred.sim_time_s;
    out.epoch = pred.reset_epoch;
    out.control_seq = fc.helmfish_control_seq;
    out.route_edit_seq = fc.route_edit_seq;
    const auto& route = pred.route_progress;
    out.route_version = route.route_version;
    out.leg = route.active_leg_idx;
    out.waypoint = route.active_wp_id;
    out.world_seed = pred.world_seed;
    out.behavior = fc.traffic_behavior;
    out.own = pred.own_est.state9;
    out.actuators = pred.own_est.actuators;
    out.own_tier = pred.own_pred.tier_used;
    out.wind = pred.own_est.wind_en;
    out.wind_valid = pred.own_est.wind_valid;
    out.current = pred.current_en;
    out.heading_setpoint_rad = route.heading_setpoint_rad;
    out.cross_track_m = route.cross_track_error_m;
    out.planned_speed_mps = route.planned_speed_mps;

    constexpr uint32_t unreliable = ValidityBit::STALE_OUTPUT | ValidityBit::GNSS_UNAVAILABLE |
        ValidityBit::GNSS_CORRUPTED_REJECTED | ValidityBit::RADAR_UNAVAILABLE |
        ValidityBit::SENSOR_DISAGREEMENT | ValidityBit::UNCALIBRATED_VESSEL | ValidityBit::DEADLINE_SHEDDING;
    if (!pred.own_pred.valid || !pred.own_est.initialized || (pred.own_pred.validity_bits & unreliable) ||
        pred.reset_epoch != fc.reset_epoch || !live_timestamp_is_fresh(pred.monotonic_ns, now_ns) ||
        (out.own_tier != PredictionTier::TIER4_HYBRID_PH_V3 &&
         out.own_tier != PredictionTier::TIER3_CALIBRATED_PHYSICS) ||
        !std::isfinite(out.sim_s) || fc.telemetry_delay_active ||
        !(fc.sim_speed_multiplier >= 0.99 && fc.sim_speed_multiplier <= 1.01)) return out;
    if (pred.env_preset != EnvironmentPreset::OPEN_SEA || pred.waterway != WaterwayType::OPEN_SEA ||
        pred.visibility != VisibilityRegime::IN_SIGHT || fc.restricted_visibility_active ||
        route.route_completed || route.xtd_exceeded || route.exp_avoidance_active || route.returning_to_route ||
        route.active_wp_id == 0 || !(route.dist_to_next_wp_m > route.turn_radius_m + 180.0) ||
        !(std::abs(route.cross_track_error_m) < 0.35 * route.xtd_limit_m) ||
        !heading_near(out.own[2], route.heading_setpoint_rad, 0.14) ||
        !(std::abs(out.own[5]) < 0.012)) {
        out.reason = EcoReason::INELIGIBLE_WATERS;
        return out;
    }

    out.reason = EcoReason::TRAFFIC_RISK;
    if (fc.swarm_enabled || risks.target_count != pred.target_count ||
        pred.simulated_vessel_count != pred.target_count ||
        pred.target_count > EcoObservation::max_contacts) return out;
    for (size_t i = 0; i < risks.target_count; ++i) {
        const auto& risk = risks.risks[i];
        const double cpa = std::min(risk.linear_cpa_m, risk.nonlinear_cpa_m);
        const bool relevant_manoeuvre = risk.target_manoeuvre_observed && (risk.range_now_m < 3000.0 || cpa < 1500.0);
        if (risk.target_id == 0 || risk.risk_tier != RiskTier::LOW || !passive_encounter(risk.encounter) ||
            risk.intervention_required || risk.domain_breach_predicted || relevant_manoeuvre ||
            risk.ais_uncertain || !(risk.range_now_m >= 2000.0) ||
            !(risk.linear_cpa_m >= 650.0 && risk.nonlinear_cpa_m >= 650.0) ||
            !(risk.domain_intrusion_prob <= 0.01)) return out;
    }
    for (size_t i = 0; i < pred.target_count; ++i) {
        const auto& t = pred.targets[i];
        const auto& tp = pred.target_preds[i];
        if (!t.active || !tp.valid || t.is_swarm || !t.has_ais || t.ais_status_discrepancy ||
            tp.vessel_id != t.vessel_id || (tp.validity_bits & ValidityBit::STALE_OUTPUT) ||
            !(tp.freshness_age_s >= 0 && tp.freshness_age_s <= 1.5)) return out;
        const auto* risk = std::find_if(risks.risks, risks.risks + risks.target_count,
            [&](const TargetCollisionRisk& r) { return r.target_id == t.vessel_id; });
        if (risk == risks.risks + risks.target_count) return out;
        auto& c = out.contacts[i];
        c = {t.vessel_id, t.behavior_policy, t.vessel_class, t.nav_status, tp.tier_used, risk->encounter,
             t.loa_m, t.beam_m, t.pos_std_m, t.state, {}};
        for (size_t j = 0; j < forecast_steps.size(); ++j) {
            const size_t index = forecast_steps[j] * 6;
            c.forecast[j] = {tp.trajectory[index], tp.trajectory[index + 1]};
        }
    }
    out.count = pred.target_count;
    std::sort(out.contacts.begin(), out.contacts.begin() + out.count,
              [](const auto& a, const auto& b) { return a.id < b.id; });
    out.reason = EcoReason::VERIFIED_HOLD;
    return out;
}

bool eco_verified_hold(const CandidateManoeuvrePlan& plan) {
    return plan.snapshot_valid && plan.experimental_enabled && plan.avoidance_state == AvoidanceState::MONITOR &&
        plan.termination_reason == SearchTerminationReason::NO_ACTION_SAFE && plan.completed_rollouts > 0 &&
        !plan.manoeuvre_active && !plan.infeasible && !plan.returning_to_route &&
        !plan.emergency_action_active && !plan.corridor_exceeded && !plan.conflicting_obligations &&
        plan.min_predicted_cpa_m >= 650.0 && plan.worst_hypothesis_cpa_m >= 500.0 &&
        plan.min_hull_clearance_m >= 400.0;
}

HelmfishEcoGate::Decision HelmfishEcoGate::check(const EcoObservation& now, const EcoObservation& certificate,
                                                const CandidateManoeuvrePlan& plan) {
    const bool clear = now.reason == EcoReason::VERIFIED_HOLD;
    const auto trend = clear && previous_.reason == EcoReason::VERIFIED_HOLD
        ? change_from(previous_, now, false) : now.reason;
    previous_ = now;
    if (!clear || trend != EcoReason::VERIFIED_HOLD || quiet_since_ > now.sim_s) quiet_since_ = -1.0;
    if (clear && quiet_since_ < 0.0) quiet_since_ = now.sim_s;

    Decision decision{};
    decision.reason = now.reason;
    decision.eligible = clear;
    const bool has_certificate = certificate.now_ns != 0 && certificate.now_ns != rejected_certificate_ &&
        certificate.reason == EcoReason::VERIFIED_HOLD && plan.reset_epoch == certificate.epoch &&
        plan.source_sim_time_s == certificate.sim_s && eco_verified_hold(plan);
    if (has_certificate) {
        const auto change = clear && trend == EcoReason::VERIFIED_HOLD
            ? change_from(certificate, now, true) : trend;
        const bool expired = now.now_ns < certificate.now_ns ||
            now.now_ns - certificate.now_ns >= max_age_ns || now.sim_s - certificate.sim_s >= max_age_s;
        if (change != EcoReason::VERIFIED_HOLD || expired) {
            decision.invalidate = true;
            decision.refresh_now = true;
            decision.safety_override = change != EcoReason::VERIFIED_HOLD;
            decision.reason = decision.safety_override ? change : EcoReason::REFRESH_DUE;
            rejected_certificate_ = certificate.now_ns;
            if (decision.safety_override) quiet_since_ = clear ? now.sim_s : -1.0;
        } else if (now.sim_s - quiet_since_ >= dwell_s) {
            decision.reuse = true;
        } else {
            decision.reason = EcoReason::STABILIZING;
        }
    } else if (clear) {
        decision.reason = EcoReason::PLAN_REQUIRED;
    }
    if (active_ && !decision.reuse && !decision.refresh_now) {
        decision.refresh_now = true;
        decision.safety_override = true;
    }
    active_ = decision.reuse;
    return decision;
}

}  // namespace nereus_rt
