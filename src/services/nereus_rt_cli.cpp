#include "nereus_rt/collision.hpp"
#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"
#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <iostream>
#include <memory>
#include <string>

using namespace nereus_rt;

int main(int argc, char** argv) {
#ifdef NEREUS_PLATFORM_WINDOWS
    platform::Utf8Arguments utf8_args(argc, argv);
#endif
    std::string cfg_path = "models/griffith_runtime_config.json";
    std::string weights_path = "models/nereus_griffith.nrtw";
    int steps = 100;
    uint32_t targets = 6;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
        else if (a == "--weights" && i + 1 < argc) weights_path = argv[++i];
        else if (a == "--steps" && i + 1 < argc) steps = std::stoi(argv[++i]);
        else if (a == "--targets" && i + 1 < argc) targets = static_cast<uint32_t>(std::stoi(argv[++i]));
    }

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    RuntimeModelConfig& mcfg = *mcfg_ptr;
    try { mcfg = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}

    auto neural_ptr = std::make_unique<PhNeuralEngine>();
    PhNeuralEngine& neural = *neural_ptr;
    bool has_neural = neural.initialize(weights_path, mcfg);
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    TrajectoryPredictor& predictor = *predictor_ptr;
    predictor.configure(mcfg, has_neural ? &neural : nullptr);
    auto ekf_ptr = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
    DisturbanceObserverEKF& ekf = *ekf_ptr;
    auto risk_ptr = std::make_unique<CollisionRiskEngine>();
    CollisionRiskEngine& risk_engine = *risk_ptr;
    auto sched_ptr = std::make_unique<RiskAdaptiveScheduler>();
    RiskAdaptiveScheduler& scheduler = *sched_ptr;
    auto gen_ptr = std::make_unique<MaritimeScenarioGenerator>();
    MaritimeScenarioGenerator& gen = *gen_ptr;
    gen.configure("port_approach", mcfg.vessel, targets);
    auto ring_ptr = std::make_unique<CausalHistoryRing>();
    CausalHistoryRing& ring = *ring_ptr;

    auto hist_ptr = std::make_unique<LatencyHistogram>(100000.0);
    LatencyHistogram& hist = *hist_ptr;
    FaultControlState faults{};
    faults.target_vessel_count = targets;
    std::vector<TargetCollisionRisk> risks(kMaxVessels);
    size_t n_risks = 0;
    std::vector<VesselPredictionResult> tgt_p(kMaxVessels);
    auto win_ptr = std::make_unique<NeuralInputWindow>();
    auto own_p_ptr = std::make_unique<VesselPredictionResult>();

    for (int s = 0; s < steps; ++s) {
        auto snap = gen.step_and_emit(0.1, faults);
        auto est = ekf.process_snapshot(snap);
        if (est.initialized) {
            ring.push(CausalSample{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            });
        }
        uint64_t t0 = platform::monotonic_now_ns();
        NeuralInputWindow& win = *win_ptr;
        win = NeuralInputWindow{};
        VesselPredictionResult& own_p = *own_p_ptr;
        own_p = VesselPredictionResult{};
        if (est.initialized && ring.build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, win)) {
            own_p = predictor.predict_ownship(est, win, PredictionTier::TIER4_HYBRID_PH_V3, has_neural);
        }
        scheduler.update_risks(risks.data(), n_risks);
        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            double el = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
            auto dec = scheduler.plan_target(snap.traffic[i].vessel_id, static_cast<uint64_t>(s), el);
            tgt_p[i] = predictor.predict_target(snap.traffic[i], dec.fidelity, dec.effective_risk);
            scheduler.mark_updated(snap.traffic[i].vessel_id, static_cast<uint64_t>(s));
        }
        State6 own_now{est.state9[0], est.state9[1], est.state9[2], est.state9[3], est.state9[4], est.state9[5]};
        n_risks = risk_engine.evaluate_all(own_now, own_p, snap.traffic, tgt_p.data(), snap.traffic_count, risks.data(), kMaxVessels);
        double us = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
        hist.record_us(us);
    }

    auto st = hist.compute_stats(100000.0);
    std::cout << "platform=" << platform::runtime_platform_name()
              << " genuine_qnx=" << (platform::is_genuine_qnx() ? "true" : "false")
              << " neural=" << (has_neural ? "ready" : "fallback")
              << " cycles=" << st.cycle_count
              << " p50_us=" << st.median_us
              << " p99_us=" << st.p99_us
              << " max_us=" << st.max_us
              << " misses=" << st.deadline_misses
              << " top_cpa_m=" << (n_risks > 0 ? risks[0].nonlinear_cpa_m : 0.0)
              << "\n";
    return 0;
}
