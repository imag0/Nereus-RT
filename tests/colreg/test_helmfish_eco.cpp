#include "nereus_rt/collision.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/helmfish_eco.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/strategic_planner.hpp"
#include "nereus_rt/vessel_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

using namespace nereus_rt;

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void test_certificate() {
    EcoObservation observation;
    observation.reason = EcoReason::VERIFIED_HOLD;
    observation.epoch = 1;
    observation.now_ns = 100'000'000;
    auto certificate = observation;
    CandidateManoeuvrePlan plan;
    plan.experimental_enabled = 1;
    plan.completed_rollouts = 1;
    plan.min_predicted_cpa_m = 950;
    plan.worst_hypothesis_cpa_m = 900;
    HelmfishEcoGate gate;
    require(!gate.check(observation, certificate, plan).reuse, "cold ECO skip");
    observation.sim_s = 1.0;
    observation.now_ns += 1'000'000'000;
    require(gate.check(observation, certificate, plan).reuse, "stable certificate was not reused");

    observation.current[0] = 0.3;
    observation.now_ns += 100'000'000;
    observation.sim_s += 0.1;
    auto decision = gate.check(observation, certificate, plan);
    require(!decision.reuse && decision.invalidate && decision.refresh_now && decision.safety_override &&
            decision.reason == EcoReason::INPUT_CHANGED, "environment change did not invalidate the cache");
    certificate = observation;
    plan.source_sim_time_s = certificate.sim_s;
    require(!gate.check(observation, certificate, plan).reuse, "override bypassed recovery dwell");
    observation.sim_s += 1.0;
    observation.now_ns += 1'000'000'000;
    require(gate.check(observation, certificate, plan).reuse, "certified recovery did not reenter after dwell");
    observation.now_ns += 1'000'000'000;
    decision = gate.check(observation, certificate, plan);
    require(!decision.reuse && decision.invalidate && decision.refresh_now && !decision.safety_override &&
            decision.reason == EcoReason::REFRESH_DUE, "wall-time lease was extended");

    certificate = observation;
    plan.source_sim_time_s = certificate.sim_s;
    require(gate.check(observation, certificate, plan).reuse, "periodic refresh reset stable dwell");
    ++observation.route_edit_seq;
    decision = gate.check(observation, certificate, plan);
    require(!decision.reuse && decision.invalidate && decision.reason == EcoReason::ROUTE_CHANGED,
            "route edits did not invalidate the certificate");

    plan.manoeuvre_active = 1;
    require(!eco_verified_hold(plan), "active manoeuvre was certified for ECO reuse");
    plan.manoeuvre_active = 0;
    plan.termination_reason = SearchTerminationReason::COMMITTED_PLAN_VALID;
    require(!eco_verified_hold(plan), "committed verification was certified for skipping");

    gate.reset();
    observation = EcoObservation{};
    observation.reason = EcoReason::VERIFIED_HOLD;
    observation.epoch = 1;
    observation.now_ns = 100'000'000;
    certificate = observation;
    plan.source_sim_time_s = 0.0;
    plan.termination_reason = SearchTerminationReason::NO_ACTION_SAFE;
    gate.check(observation, certificate, plan);
    observation.now_ns += 1'000'000'000;
    observation.sim_s = 1.0;
    observation.wind[0] = 0.8;
    require(gate.check(observation, certificate, plan).reuse, "expected initial wind perturbation to fit lease");
    observation.wind[0] = -0.8;
    require(gate.check(observation, certificate, plan).invalidate,
            "abrupt changes within the absolute envelope must retract the certificate");
}

std::chrono::steady_clock::time_point fixed_budget_clock() {
    static uint64_t ticks = 0;
    return std::chrono::steady_clock::time_point(std::chrono::microseconds(++ticks * 12));
}

struct PairedResult {
    int executed = 0;
    int skipped = 0;
    int overrides = 0;
    int post_transition_reuse = 0;
    int risk_events = 0;
    int invalid_plans = 0;
    int unresolved = 0;
    int rule_flags = 0;
    double min_range = 1e9;
    double min_cpa = 1e9;
    double peak_xte = 0.0;
    std::vector<State6> states;
    std::vector<Control4> commands;
};

PairedResult run_closed_loop(std::string_view scenario, SearchProfile profile, bool eco, uint64_t seed) {
    PairedResult result;
    auto pred = std::make_unique<ipc::PredictionBundle>();
    auto risks = std::make_unique<ipc::CollisionRiskBundle>();
    auto predictor = std::make_unique<TrajectoryPredictor>();
    auto assessor = std::make_unique<CollisionRiskEngine>();
    auto cfg = RuntimeModelConfig::fallback_defaults();
    predictor->configure(cfg, nullptr);
    StrategicPlannerConfig sc;
    sc.budget_clock = fixed_budget_clock;
    auto planner = std::make_unique<StrategicNavigator>(sc);
    auto controller = std::make_unique<SimulatedVesselController>();
    auto route = std::make_unique<RoutePlanner>();
    VoyagePlan voyage;
    voyage.waypoint_count = 2;
    voyage.waypoints[0].id = 1;
    voyage.waypoints[0].north_m = -500;
    voyage.waypoints[1].id = 2;
    voyage.waypoints[1].north_m = 9000;
    route->set_plan(voyage);

    HelmfishEcoGate gate;
    EcoObservation certificate;
    CandidateManoeuvrePlan plan;
    plan.snapshot_valid = 0;
    FaultControlState fc;
    fc.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    fc.helmfish_profile = profile;
    fc.helmfish_eco_enabled = eco;
    State6 own{0, 0, 0, 6, 0, 0};
    Control4 applied{0.0, 16.0, 0.0, 0.0};
    pred->env_preset = EnvironmentPreset::OPEN_SEA;
    pred->world_seed = seed;
    pred->target_count = pred->tracked_vessel_count = pred->simulated_vessel_count = 6;
    pred->own_est.initialized = 1;
    pred->own_pred.valid = 1;
    pred->own_est.wind_valid = 1;
    int last_search = -5;

    for (int step = 0; step < 150; ++step) {
        const double t = 0.1 * step;
        pred->monotonic_ns = 1'000'000'000 + static_cast<uint64_t>(step) * 100'000'000;
        pred->sim_time_s = t;
        pred->route_progress = route->evaluate_and_advance(own);
        std::copy(own.begin(), own.end(), pred->own_est.state9.begin());
        pred->own_est.actuators = applied;
        pred->own_pred.tier_used = PredictionTier::TIER3_CALIBRATED_PHYSICS;
        for (size_t j = 0; j < kHorizonSteps; ++j) {
            pred->own_pred.trajectory[j * 6] = own[0] + std::sin(own[2]) * own[3] * (j + 1);
            pred->own_pred.trajectory[j * 6 + 1] = own[1] + std::cos(own[2]) * own[3] * (j + 1);
        }

        for (uint32_t i = 0; i < pred->target_count; ++i) {
            auto& target = pred->targets[i];
            target.vessel_id = i + 1;
            target.active = 1;
            const double offset = 3400.0 + 300.0 * i + static_cast<double>(seed % 71);
            target.state = {offset, 500.0 + 6.0 * t + 300.0 * i, 0.0, 6.0, 0.0, 0.0};
            if (i == 0 && step >= 50) {
                const double dt = t - 5.0;
                if (scenario == "crossing") target.state = {440 - 6 * dt, 485, -kPi / 2, 6, 0, 0};
                if (scenario == "head-on") target.state = {0, 575 - 6 * dt, kPi, 6, 0, 0};
                if (scenario == "overtaking") target.state = {15, 195 + 2.5 * dt, 0, 2.5, 0, 0};
                if (scenario == "rapid-change") {
                    target.state = {620 - 8 * dt, 430, -kPi / 2, 8, 0, 0};
                    target.behavior_policy = TargetBehaviorPolicy::FISHING_ERRATIC;
                }
            }
            target.cog_rad = target.state[2];
            target.sog_mps = target.state[3];
            target.timestamp_s = t;
            pred->target_preds[i] = predictor->predict_target(target, PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::LOW);
        }
        risks->target_count = static_cast<uint32_t>(assessor->evaluate_all(
            own, pred->own_pred, pred->targets, pred->target_preds, pred->target_count, risks->risks, kMaxVessels,
            t, pred->visibility, pred->waterway));
        require(risks->target_count == 6, "collision evaluation skipped a tracked target");

        const auto observation = observe_eco_inputs(*pred, *risks, fc, pred->monotonic_ns);
        const auto decision = fc.helmfish_eco_enabled
            ? gate.check(observation, certificate, plan) : HelmfishEcoGate::Decision{};
        if (decision.invalidate) plan.snapshot_valid = 0;
        if (decision.safety_override) ++result.overrides;
        if (decision.reuse && step >= 50) ++result.post_transition_reuse;
        if (step - last_search >= 5 || decision.refresh_now) {
            last_search = step;
            if (decision.reuse) {
                ++result.skipped;
            } else {
                plan = planner->evaluate(t, step, pred->monotonic_ns, fc.reset_epoch, true,
                    pred->visibility, pred->waterway, own, pred->route_progress,
                    pred->targets, pred->target_preds, risks->risks, risks->target_count,
                    fc.helmfish_profile, false, nullptr, 0, &voyage);
                require(profile == SearchProfile::AUTO || plan.search_profile == profile,
                        "ECO changed the selected search profile");
                certificate = observation;
                ++result.executed;
            }
        }
        if (!plan.snapshot_valid) ++result.invalid_plans;
        if (plan.infeasible) ++result.unresolved;
        for (uint32_t i = 0; i < risks->target_count; ++i) {
            const auto& risk = risks->risks[i];
            result.min_cpa = std::min(result.min_cpa, risk.nonlinear_cpa_m);
            result.min_range = std::min(result.min_range, risk.range_now_m);
            if (risk.risk_tier != RiskTier::LOW) ++result.risk_events;
            if (plan.manoeuvre_active && !plan.infeasible && risk.range_now_m < 1500 &&
                StrategicNavigator::violates_colreg(plan.course_offset_rad, pred->visibility, risk, false))
                ++result.rule_flags;
        }
        result.peak_xte = std::max(result.peak_xte, std::abs(pred->route_progress.cross_track_error_m));
        uint8_t leg = 0;
        double heading = 0;
        bool avoiding = false, returning = false;
        applied = controller->compute_control(0.1, t, "open_sea", fc.nav_mode, own,
            pred->route_progress, &plan, leg, heading, avoiding, returning);
        own = base_imex_step(cfg.vessel, own, applied, 0.1);
        result.states.push_back(own);
        result.commands.push_back(applied);
    }
    return result;
}

void emit(std::string_view scenario, uint64_t seed, SearchProfile profile, bool eco, const PairedResult& value) {
    std::cout << scenario << ',' << seed << ',' << StrategicNavigator::profile_name(profile) << ','
              << (eco ? "ECO" : "BASE") << ',' << value.executed << ',' << value.skipped << ','
              << value.overrides << ',' << value.risk_events << ',' << value.invalid_plans << ','
              << value.unresolved << ',' << value.rule_flags << ',' << value.min_range << ','
              << value.min_cpa << ',' << value.peak_xte << '\n';
}
}  // namespace

int main() try {
    test_certificate();
    std::cout << "case,seed,profile,arm,executed,avoided,overrides,risk_events,invalid_plans,unresolved_frames,"
                 "rule_screen_flags,min_range_m,min_cpa_m,peak_xte_m\n";
    for (const uint64_t seed : {20261215ULL, 424242ULL, 777777ULL}) {
        for (const auto profile : {SearchProfile::AUTO, SearchProfile::NORMAL, SearchProfile::DEEP,
                                   SearchProfile::EMERGENCY, SearchProfile::SWARM_SURVIVAL}) {
            for (const std::string_view scenario : {"clear", "crossing", "head-on", "overtaking", "rapid-change"}) {
                const auto normal = run_closed_loop(scenario, profile, false, seed);
                const auto eco = run_closed_loop(scenario, profile, true, seed);
                emit(scenario, seed, profile, false, normal);
                emit(scenario, seed, profile, true, eco);
                require(eco.skipped > 0, "clear interval never entered ECO");
                require(eco.executed < normal.executed, "ECO did not avoid actual planner calls");
                if (scenario != "clear") {
                    require(eco.overrides > 0 && eco.post_transition_reuse == 0, "encounter did not force full effort");
                }
                require(eco.states == normal.states && eco.commands == normal.commands,
                        "paired deterministic closed-loop commands or states differed");
                require(eco.invalid_plans == normal.invalid_plans && eco.rule_flags == normal.rule_flags &&
                        eco.unresolved == normal.unresolved, "paired plan validity or rule screen differed");
            }
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << "HELMFISH ECO regression: " << e.what() << '\n';
    return 1;
}
