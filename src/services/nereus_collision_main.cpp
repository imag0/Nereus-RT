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
    uint64_t generation = 0;
    EcoObservation observation;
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
    auto work_latency = std::make_unique<LatencyHistogram>();
    HelmfishEcoGate eco;
    HelmfishWorkStatus work;
    EcoObservation certificate;
    std::mutex strat_mu;
    std::condition_variable strat_cv;
    uint32_t worker_epoch = 1;
    uint32_t latest_epoch_live = 1;
    double latest_sim_time_live = 0.0;
    bool latest_exp_enabled_live = false;
    uint64_t planning_generation = 1;
    uint32_t latest_control_seq = 0;
    uint32_t latest_route_seq = 0;
    uint32_t latest_route_version = 0;
    SearchProfile latest_profile = SearchProfile::AUTO;
    uint64_t last_strat_run_ns = 0;
    std::string cached_world_scen;
    uint64_t cached_world_seed = 0;

    std::thread strategic_thread([&]() {
        bool reset_after_rejection = false;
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
            if (job_work_ptr->reset_epoch != worker_epoch || reset_after_rejection) {
                worker_epoch = job_work_ptr->reset_epoch;
                exp_planner_ptr->reset();
            }
            const uint64_t begin_ns = platform::monotonic_now_ns();
            const uint64_t begin_cpu = job_work_ptr->exp_enabled ? thread_cpu_time_ns() : 0;
            const uint64_t begin_cycles = job_work_ptr->exp_enabled ? thread_cpu_cycles() : 0;
            CandidateManoeuvrePlan res = exp_planner_ptr->evaluate_plan(
                job_work_ptr->sim_time_s,
                job_work_ptr->tick_seq,
                begin_ns,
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
            const uint64_t end_cycles = begin_cycles ? thread_cpu_cycles() : 0;
            const uint64_t end_cpu = begin_cpu ? thread_cpu_time_ns() : 0;
            const uint64_t end_ns = platform::monotonic_now_ns();
            {
                std::lock_guard<std::mutex> lk(strat_mu);
                if (job_work_ptr->exp_enabled) {
                    ++work.searches_executed;
                    work.last_wall_us = static_cast<double>(end_ns - begin_ns) / 1000.0;
                    work_latency->record_us(work.last_wall_us);
                    work.wall_p95_us = work_latency->compute_stats(450000.0, 10).p95_us;
                    const bool certified = job_work_ptr->observation.reason == EcoReason::VERIFIED_HOLD &&
                        eco_verified_hold(res);
                    if (begin_cpu && end_cpu >= begin_cpu) {
                        const uint64_t cpu = end_cpu - begin_cpu + exp_planner_ptr->strategic().batch_cpu_ns();
                        work.planner_cpu_ns += cpu;
                        ++work.planner_cpu_samples;
                        if (certified) {
                            work.verified_monitor_cpu_ns += cpu;
                            ++work.verified_monitor_samples;
                        }
                    }
                    if (begin_cycles && end_cycles >= begin_cycles) {
                        const auto cycles = end_cycles - begin_cycles + exp_planner_ptr->strategic().batch_cpu_cycles();
                        work.planner_cpu_cycles += cycles;
                        if (certified) {
                            work.verified_monitor_cycles += cycles;
                            ++work.verified_monitor_cycle_samples;
                        }
                    }
                }
                // Recheck the generation, mode and age before committing a result.
                reset_after_rejection = job_work_ptr->generation != planning_generation ||
                    res.reset_epoch != latest_epoch_live ||
                    res.experimental_enabled != (latest_exp_enabled_live ? 1 : 0) ||
                    std::abs(latest_sim_time_live - res.source_sim_time_s) > 3.5;
                if (!reset_after_rejection) {
                    res.snapshot_valid = 1;
                    *plan_out_ptr = res;
                    certificate = job_work_ptr->observation;
                } else {
                    ++work.stale_results;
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
                if (certificate.now_ns && eco_verified_hold(*plan_out_ptr)) ++work.plan_invalidations;
                *plan_out_ptr = empty_plan;
                job_in_ptr->dirty = false;
                certificate = {};
                eco.reset();
                ++planning_generation;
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

                const bool exp_enabled = fresh && fc.nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
                // Dispatch strategic search cleanly at ~2 Hz (or immediately on mode toggle / epoch change)
                uint64_t now_ns = platform::monotonic_now_ns();
                CandidateManoeuvrePlan latest_plan{};
                HelmfishWorkStatus work_snapshot;
                const bool eco_requested = fc.helmfish_profile == SearchProfile::ECO;
                const uint64_t gate_cpu_begin = eco_requested && exp_enabled ? thread_cpu_time_ns() : 0;
                const uint64_t gate_cycles_begin = eco_requested && exp_enabled ? thread_cpu_cycles() : 0;
                EcoObservation observation;
                if (eco_requested && exp_enabled)
                    observation = observe_eco_inputs(pred, *bundle_ptr, fc, now_ns);
                {
                    std::lock_guard<std::mutex> lk(strat_mu);
                    const bool route_changed = latest_route_seq != fc.route_edit_seq ||
                        latest_route_version != pred.route_progress.route_version;
                    const bool mode_changed = latest_exp_enabled_live != exp_enabled;
                    const bool context_changed = mode_changed || route_changed ||
                        latest_control_seq != fc.helmfish_control_seq || latest_profile != fc.helmfish_profile;
                    latest_epoch_live = active_epoch;
                    latest_sim_time_live = pred.sim_time_s;
                    latest_exp_enabled_live = exp_enabled;
                    latest_control_seq = fc.helmfish_control_seq;
                    latest_profile = fc.helmfish_profile;
                    latest_route_seq = fc.route_edit_seq;
                    latest_route_version = pred.route_progress.route_version;
                    if (context_changed || !fresh) {
                        const bool invalidate_hold = certificate.now_ns && eco_verified_hold(*plan_out_ptr);
                        if (invalidate_hold) ++work.plan_invalidations;
                        if (work.active && eco_requested && (route_changed || !fresh)) {
                            ++work.safety_overrides;
                            work.last_transition = fresh ? EcoReason::ROUTE_CHANGED : EcoReason::INVALID_INPUT;
                            work.active = 0;
                        }
                        ++planning_generation;
                        // A selector change alone leaves a verified active manoeuvre in
                        // control while the replacement search runs.
                        if (route_changed || mode_changed || !fresh || invalidate_hold) {
                            *plan_out_ptr = empty_plan;
                            plan_out_ptr->snapshot_valid = 0;
                        }
                        job_in_ptr->dirty = false;
                        certificate = {};
                        eco.reset();
                    }
                    HelmfishEcoGate::Decision decision;
                    if (eco_requested && exp_enabled) decision = eco.check(observation, certificate, *plan_out_ptr);
                    else if (exp_enabled) decision.reason = EcoReason::PROFILE_AUTO;
                    if (decision.invalidate) {
                        ++work.plan_invalidations;
                        ++planning_generation;
                        *plan_out_ptr = empty_plan;
                        plan_out_ptr->snapshot_valid = 0;
                        certificate = {};
                        job_in_ptr->dirty = false;
                    }
                    if (decision.safety_override) ++work.safety_overrides;
                    if (work.active != static_cast<uint64_t>(decision.reuse))
                        work.last_transition = decision.reason;
                    work.enabled = exp_enabled;
                    work.eligible = decision.eligible;
                    work.active = decision.reuse;
                    work.reason = decision.reason;
                    work.monotonic_ns = now_ns;
                    work.reset_epoch = active_epoch;
                    work.control_seq = fc.helmfish_control_seq;
                    const uint64_t gate_cycles_end = gate_cycles_begin ? thread_cpu_cycles() : 0;
                    const uint64_t gate_cpu_end = gate_cpu_begin ? thread_cpu_time_ns() : 0;
                    if (gate_cpu_begin && gate_cpu_end >= gate_cpu_begin) {
                        const uint64_t cost = gate_cpu_end - gate_cpu_begin;
                        work.gate_cpu_ns += cost;
                        ++work.gate_cpu_samples;
                        if (decision.reuse) {
                            work.reuse_gate_cpu_ns += cost;
                            ++work.reuse_gate_samples;
                        }
                    }
                    if (gate_cycles_begin && gate_cycles_end >= gate_cycles_begin) {
                        const auto cycles = gate_cycles_end - gate_cycles_begin;
                        work.gate_cpu_cycles += cycles;
                        if (decision.reuse) {
                            work.reuse_gate_cycles += cycles;
                            ++work.reuse_gate_cycle_samples;
                        }
                    }
                    const bool cadence_due = now_ns - last_strat_run_ns >= 450000000ULL;
                    const bool trigger_strat = cadence_due || context_changed || decision.refresh_now;
                    if (decision.reuse) {
                        ++work.plan_reuses;
                        if (cadence_due) {
                            ++work.searches_avoided;
                            last_strat_run_ns = now_ns;
                        }
                    } else if (fresh && trigger_strat && !job_in_ptr->dirty) {
                        last_strat_run_ns = now_ns;
                        job_in_ptr->exp_enabled = exp_enabled;
                        job_in_ptr->swarm_active = (fc.swarm_enabled != 0 && fc.swarm_ratio_pct > 0);
                        job_in_ptr->profile_override = eco_requested ? SearchProfile::AUTO : fc.helmfish_profile;
                        job_in_ptr->reset_epoch = pred.reset_epoch;
                        job_in_ptr->generation = planning_generation;
                        job_in_ptr->observation = observation;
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
                    latest_plan = *plan_out_ptr;
                    work_snapshot = work;
                }
                latest_plan.experimental_enabled = exp_enabled ? 1 : 0;

                ipc::publish_snapshot(shm.ptr()->avoid_seq, shm.ptr()->latest_avoidance_plan, latest_plan);
                shm.ptr()->helmfish_work.publish(work_snapshot);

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
