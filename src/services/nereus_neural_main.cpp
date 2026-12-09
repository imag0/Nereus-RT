#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <atomic>
#include <csignal>
#include <memory>
#include <string>

using namespace nereus_rt;

namespace {
std::atomic<bool> g_stop{false};
void on_sig(int) { g_stop.store(true); }
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    std::string weights_path = "models/nereus_griffith.nrtw";
    std::string cfg_path = "models/griffith_runtime_config.json";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--weights" && i + 1 < argc) weights_path = argv[++i];
        else if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
    }

    platform::drop_excess_privileges();
    platform::set_realtime_priority(16, true);

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    try { *mcfg_ptr = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}
    const RuntimeModelConfig& mcfg = *mcfg_ptr;

    auto neural_ptr = std::make_unique<PhNeuralEngine>();
    PhNeuralEngine& neural = *neural_ptr;
    if (!neural.initialize(weights_path, mcfg)) {
        platform::log_rt_event("nereus_neural", 1, "Failed to load primary weights; neural service unready");
    }
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    TrajectoryPredictor& predictor = *predictor_ptr;
    predictor.configure(mcfg, &neural);

    platform::SharedStateRegion shm;
    for (int retry = 0; retry < 40 && !shm.open_or_create("state", false); ++retry) {
        platform::sleep_ms(25);
    }

    platform::IpcServer srv;
    if (!srv.bind("neural_svc")) {
        platform::log_rt_event("nereus_neural", 2, "Failed to bind neural_svc");
        return 1;
    }

    auto hist_ptr = std::make_unique<LatencyHistogram>(30000.0);
    LatencyHistogram& hist = *hist_ptr;
    uint64_t cycles = 0;
    uint64_t ready_ns = neural.is_ready() ? platform::monotonic_now_ns() : 0ULL;

    auto req_ptr = std::make_unique<ipc::NeuralInferRequest>();
    auto resp_ptr = std::make_unique<ipc::NeuralInferResponse>();

    while (!g_stop.load()) {
        if (shm.ptr()) {
            auto& hb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)];
            hb.service_id = static_cast<uint8_t>(ipc::ServiceId::NEURAL);
            hb.healthy = neural.is_ready() ? 1 : 0;
            hb.service_ready = neural.is_ready() ? 1 : 0;
            hb.service_ready_ns = ready_ns;
            hb.pid = platform::current_pid();
            hb.cycles_completed = cycles;
            hb.timing = hist.compute_stats(100000.0);
        }

        ipc::WireHeader hdr{};
        int64_t rhandle = -1;
        if (!srv.receive(hdr, req_ptr.get(), sizeof(*req_ptr), 100, rhandle)) continue;
        if (hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::SHUTDOWN)) {
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            srv.reply(rhandle, rh, nullptr, 0);
            break;
        }
        if (hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::NEURAL_INFER_REQ)) {
            uint64_t t0 = platform::monotonic_now_ns();
            auto& req = *req_ptr;
            auto& resp = *resp_ptr;
            resp = ipc::NeuralInferResponse{};
            resp.seq = req.seq;
            if (neural.is_ready()) {
                bool ood_abs = false;
                resp.encoder = neural.run_encoder_seed(0, req.window);
                resp.a5_relax_traj = predictor.run_a5_hybrid_seed(
                    0, req.window, false, nullptr,
                    resp.ood_dk, resp.ood_gate, ood_abs, &resp.encoder
                );
                resp.ood_abstain = ood_abs ? 1 : 0;

                if (neural.c4_available() && neural.run_c4_steering(req.window, resp.c4_fc4, resp.steering_intent)) {
                    resp.c4_used = 1;
                    bool ens3_used = false;
                    resp.a5_traj = predictor.run_c4_ens3_hybrid(
                        req.window, resp.c4_fc4, req.fast_single_seed != 0,
                        resp.ood_dk, resp.ood_gate, ood_abs, ens3_used
                    );
                    resp.ens3_used = ens3_used ? 1 : 0;
                    resp.ood_abstain = ood_abs ? 1 : 0;
                } else {
                    resp.c4_used = 0;
                    resp.ens3_used = 0;
                    resp.a5_traj = resp.a5_relax_traj;
                }

                auto gf = extract_causal_gating_features(
                    req.window.x0, req.window.ctrl0, req.window.backtest_err, req.window.ar0_abs,
                    resp.ood_dk, mcfg.a5_params.ood_gate.d0, req.window.wind_valid, 180.0, true, false
                );
                resp.b3_weights = neural.run_b3_gating(gf, false);
                std::array<double, kHorizonSteps> psi_hat{};
                for (int s = 0; s < kHorizonSteps; ++s) psi_hat[s] = resp.a5_traj[s * 6 + 2];
                auto hf = build_hetero_features(
                    req.window.hist_seq_last64, req.window.ood_feats, req.window.ctrl0,
                    resp.c4_used ? &resp.c4_fc4 : nullptr
                );
                resp.het_cov = neural.run_het_cov(hf, psi_hat);

                if (req.window.has_operational_plan && neural.e4_op_available() && !ood_abs && resp.ood_gate >= 0.05) {
                    double dk_e = 0.0, g_e = 1.0;
                    bool abs_e = false;
                    resp.e4_op_traj = predictor.run_e4_e1_operational(
                        req.window, req.window.operational_controls, dk_e, g_e, abs_e
                    );
                    resp.e4_op_used = 1;
                } else {
                    resp.e4_op_used = 0;
                }
                resp.ok = 1;
            }
            resp.infer_us = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
            hist.record_us(resp.infer_us);
            ++cycles;

            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::NEURAL_INFER_RESP);
            srv.reply(rhandle, rh, &resp, sizeof(resp));
        } else {
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            srv.reply(rhandle, rh, nullptr, 0);
        }
    }
    return 0;
}
