#include "nereus_rt/collision.hpp"
#include "nereus_rt/colreg.hpp"
#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/telemetry.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <thread>

using namespace nereus_rt;

namespace {
std::atomic<bool> g_stop{false};
void on_sig(int) { g_stop.store(true); }

struct StrategicJobInput {
    bool dirty = false;
    bool exp_enabled = false;
    bool swarm_active = false;
    SearchProfile profile_override = SearchProfile::AUTO;
    uint32_t reset_epoch = 1;
    uint64_t tick_seq = 0;
    double sim_time_s = 0.0;
    VisibilityRegime visibility = VisibilityRegime::IN_SIGHT;
    WaterwayType waterway = WaterwayType::OPEN_SEA;
    State6 own_now{};
    RouteProgress route_progress{};
    VoyagePlan voyage_plan{};
    uint32_t target_count = 0;
    TrafficVesselTelemetry targets[kMaxVessels]{};
    VesselPredictionResult target_preds[kMaxVessels]{};
    TargetCollisionRisk risks[kMaxVessels]{};
    std::vector<CorridorSegment> corridors_cache;
    std::vector<WorldPolygonZone> zones_cache;
};

}  // namespace

int main() {
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    platform::drop_excess_privileges();
    platform::set_realtime_priority(21, true);

    platform::SharedStateRegion shm;
    for (int retry = 0; retry < 40 && !shm.open_or_create("state", false); ++retry) {
        platform::sleep_ms(25);
    }

    auto risk_ptr = std::make_unique<CollisionRiskEngine>();
    CollisionRiskEngine& risk_engine = *risk_ptr;
    auto exp_planner_ptr = std::make_unique<ExperimentalManoeuvrePlanner>();
    {
        auto sc = exp_planner_ptr->strategic().config();
        sc.worker_threads = 2;  // Native QNX 4-vCPU benchmark optimal persistent worker count
        exp_planner_ptr->mutable_strategic().set_config(sc);
    }
    auto hist_ptr = std::make_unique<LatencyHistogram>(100000.0);  // 10 Hz
    LatencyHistogram& hist = *hist_ptr;
    auto bundle_ptr = std::make_unique<ipc::CollisionRiskBundle>();
    auto pred_copy_ptr = std::make_unique<ipc::PredictionBundle>();
    auto pred_incoming = std::make_unique<ipc::PredictionBundle>();

    // Heap-allocated async strategic planning mailbox (strictly keeps thread stacks small on QNX)
    auto job_in_ptr = std::make_unique<StrategicJobInput>();
    auto job_work_ptr = std::make_unique<StrategicJobInput>();
    auto plan_out_ptr = std::make_unique<CandidateManoeuvrePlan>();
    std::mutex strat_mu;
    std::condition_variable strat_cv;
    uint32_t worker_epoch = 1;
    uint32_t latest_epoch_live = 1;
    double latest_sim_time_live = 0.0;
    bool latest_exp_enabled_live = false;
    uint64_t last_strat_run_ns = 0;
    std::string cached_world_scen;
    uint64_t cached_world_seed = 0;

    std::thread strategic_thread([&]() {
        while (!g_stop.load()) {
            {
                std::unique_lock<std::mutex> lk(strat_mu);
                strat_cv.wait_for(lk, std::chrono::milliseconds(120), [&]() {
                    return g_stop.load() || job_in_ptr->dirty;
                });
                if (g_stop.load()) break;
                if (!job_in_ptr->dirty) continue;
                *job_work_ptr = *job_in_ptr;
                job_in_ptr->dirty = false;
            }
            if (job_work_ptr->reset_epoch != worker_epoch) {
                worker_epoch = job_work_ptr->reset_epoch;
                exp_planner_ptr->reset();
            }
            CandidateManoeuvrePlan res = exp_planner_ptr->evaluate_plan(
                job_work_ptr->sim_time_s,
                job_work_ptr->tick_seq,
                platform::monotonic_now_ns(),
                job_work_ptr->reset_epoch,
                job_work_ptr->exp_enabled,
                job_work_ptr->visibility,
                job_work_ptr->waterway,
                job_work_ptr->own_now,
                job_work_ptr->route_progress,
                job_work_ptr->targets,
                job_work_ptr->target_preds,
                job_work_ptr->risks,
                job_work_ptr->target_count,
                job_work_ptr->profile_override,
                job_work_ptr->swarm_active,
                job_work_ptr->zones_cache.data(),
                job_work_ptr->zones_cache.size(),
                (job_work_ptr->voyage_plan.waypoint_count >= 2) ? &job_work_ptr->voyage_plan : nullptr
            );
            {
                std::lock_guard<std::mutex> lk(strat_mu);
                // Atomic revalidation before commitment: reject stale results across scenario resets or mode disablement
                if (res.reset_epoch == latest_epoch_live &&
                    res.experimental_enabled == (latest_exp_enabled_live ? 1 : 0) &&
                    std::abs(latest_sim_time_live - res.source_sim_time_s) <= 3.5) {
                    res.snapshot_valid = 1;
                    *plan_out_ptr = res;
                } else {
                    res.snapshot_valid = 0;
                }
            }
        }
    });

    uint64_t cycle = 0;
    uint32_t active_epoch = 1;
    const CandidateManoeuvrePlan empty_plan{};
    uint64_t ready_ns = platform::monotonic_now_ns();
    uint64_t next_tick = ready_ns;
    constexpr uint64_t poll_ns = 4000000;
    constexpr uint64_t min_work_spacing_ns = 75000000;
    const char* periodic_option = std::getenv("NEREUS_RT_COLLISION_PERIODIC");
    const bool periodic = periodic_option && std::string(periodic_option) == "1";
    uint64_t last_generation = 0;
    uint64_t earliest_work = 0;
    bool retracted = true;

    while (!g_stop.load()) {
        const uint64_t t0 = platform::monotonic_now_ns();
        if (periodic) next_tick += 100000000ULL;

        if (shm.ptr()) {
            const auto fc = shm.ptr()->fault_ctrl;
            const uint64_t pending = __atomic_load_n(&shm.ptr()->pred_seq, __ATOMIC_ACQUIRE);
            const bool can_read = periodic || (t0 >= earliest_work && pending != last_generation && !(pending & 1ULL));
            const bool expired = !retracted && (pred_copy_ptr->reset_epoch != fc.reset_epoch ||
                !live_timestamp_is_fresh(pred_copy_ptr->monotonic_ns, t0));
            uint64_t observed = 0;
            const bool read_ok = can_read && ipc::read_snapshot(
                shm.ptr()->pred_seq, shm.ptr()->latest_predictions, *pred_incoming, &observed);
            if (read_ok) {
                pred_copy_ptr.swap(pred_incoming);
                last_generation = observed;
                earliest_work = t0 + min_work_spacing_ns;
            }
            const auto& pred = *pred_copy_ptr;

            if (fc.reset_epoch != active_epoch) {
                active_epoch = fc.reset_epoch;
                risk_engine.reset();
                std::lock_guard<std::mutex> lk(strat_mu);
                latest_epoch_live = active_epoch;
                latest_exp_enabled_live = false;
                *plan_out_ptr = empty_plan;
                job_in_ptr->dirty = false;
            }

            if ((read_ok && (pred.own_est.initialized || !retracted)) || expired) {
                const bool fresh = read_ok && pred.own_est.initialized && pred.own_pred.valid &&
                    pred.reset_epoch == active_epoch &&
                    live_timestamp_is_fresh(pred.monotonic_ns, platform::monotonic_now_ns()) &&
                    (pred.own_pred.validity_bits & ValidityBit::STALE_OUTPUT) == 0;
                retracted = !fresh;
                State6 own_now{
                    pred.own_est.state9[0], pred.own_est.state9[1], pred.own_est.state9[2],
                    pred.own_est.state9[3], pred.own_est.state9[4], pred.own_est.state9[5]
                };
                bundle_ptr->tick_seq = pred.tick_seq;
                bundle_ptr->prediction_seq = pred.prediction_seq;
                bundle_ptr->reset_epoch = pred.reset_epoch;
                bundle_ptr->sim_time_s = pred.sim_time_s;
                bundle_ptr->visibility = pred.visibility;
                bundle_ptr->waterway = pred.waterway;

                bundle_ptr->target_count = fresh ? static_cast<uint32_t>(risk_engine.evaluate_all(
                    own_now,
                    pred.own_pred,
                    pred.targets,
                    pred.target_preds,
                    pred.target_count,
                    bundle_ptr->risks,
                    kMaxVessels,
                    pred.sim_time_s,
                    pred.visibility,
                    pred.waterway
                )) : 0U;
                bundle_ptr->risk_oscillation_count = risk_engine.risk_oscillation_count();
                bundle_ptr->encounter_oscillation_count = risk_engine.colreg().oscillation_count();

                bool exp_enabled = fresh && fc.nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
                // Dispatch strategic search cleanly at ~2 Hz (or immediately on mode toggle / epoch change)
                uint64_t now_ns = platform::monotonic_now_ns();
                CandidateManoeuvrePlan latest_plan{};
                bool mode_or_epoch_changed = false;
                {
                    std::lock_guard<std::mutex> lk(strat_mu);
                    latest_epoch_live = active_epoch;
                    latest_sim_time_live = pred.sim_time_s;
                    latest_exp_enabled_live = exp_enabled;
                    latest_plan = *plan_out_ptr;
                    if (!fresh) {
                        latest_plan = empty_plan;
                        *plan_out_ptr = empty_plan;
                        job_in_ptr->dirty = false;
                    } else if (!exp_enabled && latest_plan.avoidance_state != AvoidanceState::MONITOR) {
                        latest_plan.manoeuvre_active = 0;
                        latest_plan.returning_to_route = 0;
                        latest_plan.emergency_action_active = 0;
                        latest_plan.avoidance_state = AvoidanceState::MONITOR;
                    }
                    mode_or_epoch_changed =
                        (plan_out_ptr->experimental_enabled != (exp_enabled ? 1 : 0)) ||
                        (plan_out_ptr->reset_epoch != pred.reset_epoch);
                    bool trigger_strat = (now_ns - last_strat_run_ns >= 450000000ULL) || mode_or_epoch_changed;
                    if (fresh && trigger_strat && !job_in_ptr->dirty) {
                        last_strat_run_ns = now_ns;
                        job_in_ptr->exp_enabled = exp_enabled;
                        job_in_ptr->swarm_active = (fc.swarm_enabled != 0 && fc.swarm_ratio_pct > 0);
                        job_in_ptr->profile_override = fc.helmfish_profile;
                        job_in_ptr->reset_epoch = pred.reset_epoch;
                        job_in_ptr->tick_seq = pred.tick_seq;
                        job_in_ptr->sim_time_s = pred.sim_time_s;
                        job_in_ptr->visibility = pred.visibility;
                        job_in_ptr->waterway = pred.waterway;
                        job_in_ptr->own_now = own_now;
                        job_in_ptr->route_progress = pred.route_progress;
                        job_in_ptr->voyage_plan = shm.ptr()->route_plan;
                        if (cached_world_scen != fc.scenario_name || cached_world_seed != fc.world_seed) {
                            cached_world_scen = fc.scenario_name;
                            cached_world_seed = fc.world_seed;
                            MaritimeScenarioGenerator::describe_world_features(
                                fc.scenario_name, fc.world_seed,
                                job_in_ptr->corridors_cache, job_in_ptr->zones_cache
                            );
                        }
                        uint32_t tc = std::min<uint32_t>(bundle_ptr->target_count, kMaxVessels);
                        job_in_ptr->target_count = tc;
                        for (uint32_t j = 0; j < tc; ++j) {
                            job_in_ptr->targets[j] = pred.targets[j];
                            job_in_ptr->target_preds[j] = pred.target_preds[j];
                            job_in_ptr->risks[j] = bundle_ptr->risks[j];
                        }
                        job_in_ptr->dirty = true;
                        strat_cv.notify_one();
                    }
                }
                latest_plan.experimental_enabled = exp_enabled ? 1 : 0;

                ipc::publish_snapshot(shm.ptr()->avoid_seq, shm.ptr()->latest_avoidance_plan, latest_plan);

                double us = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
                hist.record_us(us);
                bundle_ptr->risk_timing = hist.compute_stats(100000.0, 10);
                bundle_ptr->monotonic_ns = platform::monotonic_now_ns();

                ipc::publish_snapshot(shm.ptr()->risk_seq, shm.ptr()->latest_risks, *bundle_ptr);

                auto& hb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::COLLISION)];
                hb.service_id = static_cast<uint8_t>(ipc::ServiceId::COLLISION);
                hb.healthy = 1;
                hb.service_ready = 1;
                hb.service_ready_ns = ready_ns;
                hb.pid = platform::current_pid();
                hb.cycles_completed = ++cycle;
                hb.timing = bundle_ptr->risk_timing;
            }
        }
        const uint64_t wake = periodic ? next_tick : std::max(t0 + poll_ns, earliest_work);
        platform::sleep_until_ns(wake);
    }

    strat_cv.notify_all();
    if (strategic_thread.joinable()) strategic_thread.join();
    return 0;
}
