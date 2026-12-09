#include "nereus_rt/collision.hpp"
#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"
#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace nereus_rt;

namespace {

struct BenchResult {
    std::string mode;
    std::string scenario;
    uint32_t vessel_count = 0;
    uint32_t simulated_count = 0;
    uint32_t tracked_count = 0;
    uint32_t mmg_active_count = 0;
    uint32_t bg_markers_count = 0;
    bool cpu_contention = false;
    CycleTimingStats stats;
    CycleTimingStats sim_stats;
    CycleTimingStats e2e_stats;
    double throughput_hz = 0.0;
    double rss_mb = 0.0;
    double avg_evals_per_cycle = 0.0;
    double crit_diff_60s_m = 0.0;
    double crit_diff_120s_m = 0.0;
    double all_diff_60s_m = 0.0;
    double all_diff_120s_m = 0.0;
};

BenchResult run_workload(
    const RuntimeModelConfig& mcfg,
    const PhNeuralEngine& neural,
    bool adaptive_sched,
    const std::string& scenario_name,
    uint32_t vessel_count,
    bool cpu_contention,
    int n_cycles
) {
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    TrajectoryPredictor& predictor = *predictor_ptr;
    predictor.configure(mcfg, neural.is_ready() ? &neural : nullptr);
    auto ekf_ptr = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
    DisturbanceObserverEKF& ekf = *ekf_ptr;
    auto risk_ptr = std::make_unique<CollisionRiskEngine>();
    CollisionRiskEngine& risk_engine = *risk_ptr;
    SchedulerPolicy pol;
    pol.adaptive_enabled = adaptive_sched;
    auto sched_ptr = std::make_unique<RiskAdaptiveScheduler>(pol);
    RiskAdaptiveScheduler& scheduler = *sched_ptr;
    auto gen_ptr = std::make_unique<MaritimeScenarioGenerator>();
    MaritimeScenarioGenerator& gen = *gen_ptr;
    gen.configure(scenario_name, mcfg.vessel, vessel_count, 7777ULL);
    auto ring_ptr = std::make_unique<CausalHistoryRing>();
    CausalHistoryRing& ring = *ring_ptr;

    std::atomic<bool> stop_stress{false};
    std::vector<std::thread> stress_threads;
    if (cpu_contention) {
        for (int t = 0; t < 4; ++t) {
            stress_threads.emplace_back([&stop_stress]() {
                volatile double s = 0.0;
                uint64_t k = 0;
                while (!stop_stress.load(std::memory_order_relaxed)) {
                    double inc = std::sin(static_cast<double>(k++) * 0.001);
                    s = s + inc;
                }
            });
        }
    }

    auto hist_ptr = std::make_unique<LatencyHistogram>(100000.0);
    LatencyHistogram& hist = *hist_ptr;
    auto sim_hist_ptr = std::make_unique<LatencyHistogram>(20000.0);
    LatencyHistogram& sim_hist = *sim_hist_ptr;
    auto e2e_hist_ptr = std::make_unique<LatencyHistogram>(100000.0);
    LatencyHistogram& e2e_hist = *e2e_hist_ptr;
    FaultControlState faults{};
    std::snprintf(faults.scenario_name, sizeof(faults.scenario_name), "%s", scenario_name.c_str());
    faults.target_vessel_count = vessel_count;
    std::vector<TargetCollisionRisk> risks(kMaxVessels);
    size_t n_risks = 0;
    std::vector<VesselPredictionResult> tgt_p(kMaxVessels);
    std::vector<VesselPredictionResult> prev_tgt_p(kMaxVessels);
    uint32_t prev_tgt_cnt = 0;
    std::vector<std::pair<uint32_t, uint32_t>> id_map;
    id_map.reserve(kMaxVessels);
    auto win_ptr = std::make_unique<NeuralInputWindow>();
    auto own_p_ptr = std::make_unique<VesselPredictionResult>();
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    auto est_ptr = std::make_unique<EstimatedVesselState>();
    auto ref_ptr = std::make_unique<VesselPredictionResult>();

    // Warmup 25 cycles (25s simulated) to fill causal history window
    for (int w = 0; w < 25; ++w) {
        gen.step_and_emit_into(1.0, faults, *snap_ptr);
        *est_ptr = ekf.process_snapshot(*snap_ptr);
        const auto& est = *est_ptr;
        if (est.initialized) {
            ring.push(CausalSample{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            });
        }
    }

    uint64_t total_evals = 0;
    double crit_sum_60 = 0.0, crit_sum_120 = 0.0;
    double all_sum_60 = 0.0, all_sum_120 = 0.0;
    uint64_t crit_samples = 0, all_samples = 0;
    uint32_t last_sim_cnt = vessel_count, last_trk_cnt = 0, last_mmg_cnt = 0, last_bg_cnt = 0;

    uint64_t t_wall0 = platform::monotonic_now_ns();
    for (int c = 0; c < n_cycles; ++c) {
        uint64_t ts0 = platform::monotonic_now_ns();
        gen.step_and_emit_into(0.1, faults, *snap_ptr);
        double sim_us = static_cast<double>(platform::monotonic_now_ns() - ts0) / 1000.0;
        sim_hist.record_us(sim_us);
        *est_ptr = ekf.process_snapshot(*snap_ptr);
        const auto& snap = *snap_ptr;
        const auto& est = *est_ptr;
        last_sim_cnt = snap.simulated_vessel_count;
        last_trk_cnt = snap.tracked_vessel_count;
        last_mmg_cnt = snap.mmg_active_count;
        last_bg_cnt = snap.bg_marker_count;
        CausalSample cs{};
        bool have_cs = false;
        if (est.initialized) {
            cs = CausalSample{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            };
            ring.push(cs);
            have_cs = true;
        }

        uint64_t t0 = platform::monotonic_now_ns();
        NeuralInputWindow& win = *win_ptr;
        win = NeuralInputWindow{};
        VesselPredictionResult& own_p = *own_p_ptr;
        own_p = VesselPredictionResult{};
        if (ring.build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, win, have_cs ? &cs : nullptr)) {
            own_p = predictor.predict_ownship(est, win, PredictionTier::TIER4_HYBRID_PH_V3, neural.is_ready());
        }
        scheduler.update_risks(risks.data(), n_risks);
        id_map.clear();
        for (uint32_t pj = 0; pj < prev_tgt_cnt && pj < kMaxVessels; ++pj) {
            if (prev_tgt_p[pj].valid) id_map.emplace_back(prev_tgt_p[pj].vessel_id, pj);
        }
        std::sort(id_map.begin(), id_map.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            double el = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
            auto dec = scheduler.plan_target(snap.traffic[i].vessel_id, static_cast<uint64_t>(c), el);
            const VesselPredictionResult* prev_p = nullptr;
            auto it = std::lower_bound(id_map.begin(), id_map.end(), snap.traffic[i].vessel_id,
                                       [](const auto& kv, uint32_t vid) { return kv.first < vid; });
            if (it != id_map.end() && it->first == snap.traffic[i].vessel_id) {
                prev_p = &prev_tgt_p[it->second];
            }
            if (dec.run_this_cycle || !prev_p) {
                tgt_p[i] = predictor.predict_target(snap.traffic[i], dec.fidelity, dec.effective_risk, est.sim_time_s, c);
                scheduler.mark_updated(snap.traffic[i].vessel_id, static_cast<uint64_t>(c));
                ++total_evals;
            } else {
                tgt_p[i] = TrajectoryPredictor::advance_cached_prediction(
                    *prev_p, snap.traffic[i], est.sim_time_s, dec.effective_risk, dec.fidelity, 1.0
                );
            }
        }
        State6 own_now{est.state9[0], est.state9[1], est.state9[2], est.state9[3], est.state9[4], est.state9[5]};
        n_risks = risk_engine.evaluate_all(own_now, own_p, snap.traffic, tgt_p.data(), snap.traffic_count, risks.data(), kMaxVessels, est.sim_time_s);
        uint64_t t_end_c = platform::monotonic_now_ns();
        double us = static_cast<double>(t_end_c - t0) / 1000.0;
        double e2e_us = static_cast<double>(t_end_c - ts0) / 1000.0;
        hist.record_us(us);
        e2e_hist.record_us(e2e_us);

        prev_tgt_cnt = snap.traffic_count;
        for (uint32_t i = 0; i < prev_tgt_cnt; ++i) prev_tgt_p[i] = tgt_p[i];

        // Untimed accuracy comparison against un-shed TIER3 fixed-rate oracle on representative checkpoints
        if (adaptive_sched && (c == n_cycles / 3 || c == (2 * n_cycles) / 3 || c == n_cycles - 1)) {
            for (uint32_t i = 0; i < snap.traffic_count; ++i) {
                *ref_ptr = predictor.predict_target(
                    snap.traffic[i], PredictionTier::TIER3_CALIBRATED_PHYSICS, RiskTier::HIGH, est.sim_time_s, c);
                const auto& ref = *ref_ptr;
                double d60 = std::hypot(tgt_p[i].trajectory[59 * 6 + 0] - ref.trajectory[59 * 6 + 0],
                                        tgt_p[i].trajectory[59 * 6 + 1] - ref.trajectory[59 * 6 + 1]);
                double d120 = std::hypot(tgt_p[i].trajectory[119 * 6 + 0] - ref.trajectory[119 * 6 + 0],
                                         tgt_p[i].trajectory[119 * 6 + 1] - ref.trajectory[119 * 6 + 1]);
                all_sum_60 += d60;
                all_sum_120 += d120;
                ++all_samples;
                bool is_ch = false;
                for (size_t rk = 0; rk < n_risks; ++rk) {
                    if (risks[rk].target_id == snap.traffic[i].vessel_id &&
                        (risks[rk].risk_tier == RiskTier::CRITICAL || risks[rk].risk_tier == RiskTier::HIGH)) {
                        is_ch = true;
                        break;
                    }
                }
                if (is_ch) {
                    crit_sum_60 += d60;
                    crit_sum_120 += d120;
                    ++crit_samples;
                }
            }
        }
    }
    uint64_t t_wall1 = platform::monotonic_now_ns();

    stop_stress.store(true);
    for (auto& th : stress_threads) th.join();

    BenchResult br;
    br.mode = adaptive_sched ? "risk_adaptive" : "fixed_rate";
    br.scenario = scenario_name;
    br.vessel_count = vessel_count;
    br.simulated_count = last_sim_cnt;
    br.tracked_count = last_trk_cnt;
    br.mmg_active_count = last_mmg_cnt;
    br.bg_markers_count = last_bg_cnt;
    br.cpu_contention = cpu_contention;
    br.stats = hist.compute_stats(100000.0);
    br.sim_stats = sim_hist.compute_stats(20000.0);
    br.e2e_stats = e2e_hist.compute_stats(100000.0);
    double wall_s = static_cast<double>(t_wall1 - t_wall0) / 1e9;
    br.throughput_hz = static_cast<double>(n_cycles) / std::max(1e-6, wall_s);
    br.rss_mb = platform::process_rss_mb();
    br.avg_evals_per_cycle = static_cast<double>(total_evals) / std::max(1, n_cycles);
    br.crit_diff_60s_m = crit_samples ? (crit_sum_60 / static_cast<double>(crit_samples)) : 0.0;
    br.crit_diff_120s_m = crit_samples ? (crit_sum_120 / static_cast<double>(crit_samples)) : 0.0;
    br.all_diff_60s_m = all_samples ? (all_sum_60 / static_cast<double>(all_samples)) : 0.0;
    br.all_diff_120s_m = all_samples ? (all_sum_120 / static_cast<double>(all_samples)) : 0.0;
    return br;
}

}  // namespace

int main(int argc, char** argv) {
    std::string cfg_path = "models/griffith_runtime_config.json";
    std::string weights_path = "models/nereus_griffith.nrtw";
    std::string out_json = "benchmarks/results_latest.json";
    int n_cycles = 120;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
        else if (a == "--weights" && i + 1 < argc) weights_path = argv[++i];
        else if (a == "--out" && i + 1 < argc) out_json = argv[++i];
        else if (a == "--cycles" && i + 1 < argc) n_cycles = std::stoi(argv[++i]);
    }

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    RuntimeModelConfig& mcfg = *mcfg_ptr;
    try { mcfg = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}
    auto neural_ptr = std::make_unique<PhNeuralEngine>();
    PhNeuralEngine& neural = *neural_ptr;
    neural.initialize(weights_path, mcfg);

    std::vector<BenchResult> results;
    for (uint32_t vc : {6u, 24u, 48u, 100u, 128u, 256u}) {
        results.push_back(run_workload(mcfg, neural, false, "mixed_maritime", vc, false, n_cycles));
        results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", vc, false, n_cycles));
    }
    for (uint32_t vc : {512u, 1024u, 2048u, 5000u, 10000u}) {
        results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", vc, false, n_cycles));
    }
    results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", 48u, true, n_cycles));
    results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", 256u, true, n_cycles));
    results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", 2048u, true, n_cycles));
    results.push_back(run_workload(mcfg, neural, true, "mixed_maritime", 10000u, true, n_cycles));

    json::Array arr;
    for (const auto& r : results) {
        json::Object o;
        o["platform"] = json::Value(platform::runtime_platform_name());
        o["genuine_qnx"] = json::Value(platform::is_genuine_qnx());
        o["mode"] = json::Value(r.mode);
        o["scenario"] = json::Value(r.scenario);
        o["vessel_count"] = json::Value(r.vessel_count);
        o["simulated_count"] = json::Value(r.simulated_count);
        o["tracked_count"] = json::Value(r.tracked_count);
        o["mmg_active_count"] = json::Value(r.mmg_active_count);
        o["bg_markers_count"] = json::Value(r.bg_markers_count);
        o["cpu_contention"] = json::Value(r.cpu_contention);
        o["cycles"] = json::Value(r.stats.cycle_count);
        o["deadline_misses"] = json::Value(r.stats.deadline_misses);
        o["e2e_deadline_misses"] = json::Value(r.e2e_stats.deadline_misses);
        o["min_us"] = json::Value(r.stats.min_us);
        o["p50_us"] = json::Value(r.stats.median_us);
        o["mean_us"] = json::Value(r.stats.mean_us);
        o["p95_us"] = json::Value(r.stats.p95_us);
        o["p99_us"] = json::Value(r.stats.p99_us);
        o["p999_us"] = json::Value(r.stats.p999_us);
        o["max_us"] = json::Value(r.stats.max_us);
        o["sim_mean_us"] = json::Value(r.sim_stats.mean_us);
        o["sim_p99_us"] = json::Value(r.sim_stats.p99_us);
        o["e2e_mean_us"] = json::Value(r.e2e_stats.mean_us);
        o["e2e_p99_us"] = json::Value(r.e2e_stats.p99_us);
        o["jitter_us"] = json::Value(r.stats.jitter_us);
        o["throughput_hz"] = json::Value(r.throughput_hz);
        o["rss_mb"] = json::Value(r.rss_mb);
        o["avg_evals_per_cycle"] = json::Value(r.avg_evals_per_cycle);
        o["crit_diff_60s_m"] = json::Value(r.crit_diff_60s_m);
        o["crit_diff_120s_m"] = json::Value(r.crit_diff_120s_m);
        o["all_diff_60s_m"] = json::Value(r.all_diff_60s_m);
        o["all_diff_120s_m"] = json::Value(r.all_diff_120s_m);
        arr.push_back(json::Value(std::move(o)));

        std::cout << "[" << r.mode << " | world=" << r.simulated_count
                  << " | tracked=" << r.tracked_count << " | mmg=" << r.mmg_active_count
                  << " | bg=" << r.bg_markers_count
                  << " | stress=" << (r.cpu_contention ? "ON" : "OFF") << "] "
                  << "sim=" << r.sim_stats.mean_us << "us, "
                  << "pred_mean=" << r.stats.mean_us << "us (p99=" << r.stats.p99_us << "us), "
                  << "e2e_p99=" << r.e2e_stats.p99_us << "us, misses=" << r.stats.deadline_misses
                  << "/" << r.e2e_stats.deadline_misses
                  << ", evals/cyc=" << r.avg_evals_per_cycle
                  << ", crit_d120=" << r.crit_diff_120s_m << "m"
                  << ", rss=" << r.rss_mb << " MB\n";
    }

    json::Object root;
    root["platform"] = json::Value(platform::runtime_platform_name());
    root["genuine_qnx"] = json::Value(platform::is_genuine_qnx());
    root["model_bundle"] = json::Value(neural.c4_available() ? "GRIFFITH_B3_Causal_C4_TCN" : (neural.is_ready() ? "Open_Baseline_PH_B3" : "Calibrated_Physics_IMEX"));
    root["results"] = json::Value(std::move(arr));

    std::ofstream ofs(out_json, std::ios::binary);
    ofs << json::dump(json::Value(std::move(root))) << "\n";
    std::cout << "Wrote benchmark report to " << out_json << "\n";
    return 0;
}
