#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

using namespace nereus_rt;

namespace {
std::atomic<bool> g_stop{false};
void on_sig(int) { g_stop.store(true); }
}  // namespace

int main(int argc, char** argv) {
#ifdef NEREUS_PLATFORM_WINDOWS
    platform::Utf8Arguments utf8_args(argc, argv);
#endif
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    std::string cfg_path;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--config" && i + 1 < argc) cfg_path = argv[++i];
    }

    platform::drop_excess_privileges();
    platform::set_realtime_priority(22, true);

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    RuntimeModelConfig& mcfg = *mcfg_ptr;
    if (!cfg_path.empty()) {
        try { mcfg = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}
    }

    platform::SharedStateRegion shm;
    for (int retry = 0; retry < 40 && !shm.open_or_create("state", false); ++retry) {
        platform::sleep_ms(25);
    }

    auto ekf_ptr = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
    DisturbanceObserverEKF& ekf = *ekf_ptr;

    platform::IpcServer srv;
    if (!srv.bind("est_svc")) {
        platform::log_rt_event("nereus_estimator", 2, "Failed to bind est_svc");
        return 1;
    }

    std::mutex est_mu;
    auto latest_est_ptr = std::make_unique<EstimatedVesselState>();
    EstimatedVesselState& latest_est = *latest_est_ptr;
    auto hist_ptr = std::make_unique<LatencyHistogram>(20000.0);  // 50 Hz target
    LatencyHistogram& hist = *hist_ptr;
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    uint64_t cycles = 0;
    uint64_t ready_ns = platform::monotonic_now_ns();

    std::thread fusion_thread([&]() {
        platform::IpcClient tele_cli;
        uint64_t next_tick = platform::monotonic_now_ns();
        uint64_t seq = 0;
        uint64_t last_tick = 0;
        uint32_t last_epoch = 0;
        std::ofstream timing;
        if (const char* path = std::getenv("NEREUS_RT_ESTIMATOR_TRACE")) {
            timing.open(path, std::ios::app);
            if (timing.tellp() == 0)
                timing << "epoch,tick,start_ns,telemetry_ns,input_end_ns,work_end_ns,used_shm,fresh,fused\n";
        }
        while (!g_stop.load()) {
            next_tick += 20000000ULL;  // 50 Hz
            uint64_t t0 = platform::monotonic_now_ns();
            TelemetrySnapshot& snap = *snap_ptr;
            bool got = false;
            if (shm.ptr()) {
                got = ipc::read_snapshot(shm.ptr()->seq, shm.ptr()->latest_telemetry, snap);
            } else {
                if (!tele_cli.is_connected()) tele_cli.connect("tele_svc", 2);
                ipc::WireHeader response;
                got = tele_cli.send_receive(ipc::MsgType::TELEMETRY_SNAPSHOT,
                    static_cast<uint16_t>(ipc::ServiceId::ESTIMATOR), ++seq, nullptr, 0,
                    response, &snap, sizeof(snap), 4);
            }
            const uint64_t input_end = platform::monotonic_now_ns();
            const bool fresh = got && snap.tick_seq != 0 && live_timestamp_is_fresh(snap.monotonic_ns, input_end);
            const bool fuse = fresh && (snap.reset_epoch != last_epoch || snap.tick_seq > last_tick);

            if (fuse) {
                last_tick = snap.tick_seq;
                last_epoch = snap.reset_epoch;
                EstimatedVesselState est = ekf.process_snapshot(snap);
                est.monotonic_ns = platform::monotonic_now_ns();
                {
                    std::lock_guard<std::mutex> lk(est_mu);
                    latest_est = est;
                }
                if (shm.ptr()) shm.ptr()->latest_est = est;
            }
            const uint64_t work_end = platform::monotonic_now_ns();
            double us = static_cast<double>(work_end - t0) / 1000.0;
            hist.record_us(us);
            if (shm.ptr()) {
                auto& hb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::ESTIMATOR)];
                hb.service_id = static_cast<uint8_t>(ipc::ServiceId::ESTIMATOR);
                hb.healthy = fresh;
                hb.service_ready = latest_est.initialized;
                hb.service_ready_ns = ready_ns;
                hb.degraded = !fresh || latest_est.health.gnss_denied_mode || latest_est.health.gnss_corrupted_active;
                hb.pid = platform::current_pid();
                hb.cycles_completed = ++cycles;
                hb.timing = hist.compute_stats(20000.0, 25);
            }
            if (timing) {
                timing << snap.reset_epoch << ',' << snap.tick_seq << ',' << t0 << ','
                    << snap.monotonic_ns << ',' << input_end << ',' << work_end << ','
                    << (shm.ptr() != nullptr) << ',' << fresh << ',' << fuse << '\n';
                timing.flush();
            }
            platform::sleep_until_ns(next_tick);
        }
    });

    uint8_t rx_buf[1024]{};
    while (!g_stop.load()) {
        ipc::WireHeader hdr{};
        int64_t rhandle = -1;
        if (!srv.receive(hdr, rx_buf, sizeof(rx_buf), 100, rhandle)) continue;
        if (hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::SHUTDOWN)) {
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            srv.reply(rhandle, rh, nullptr, 0);
            g_stop.store(true);
            break;
        }
        if (hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::ESTIMATED_STATE)) {
            EstimatedVesselState copy;
            {
                std::lock_guard<std::mutex> lk(est_mu);
                copy = latest_est;
            }
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::ESTIMATED_STATE);
            srv.reply(rhandle, rh, &copy, sizeof(copy));
        } else {
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            srv.reply(rhandle, rh, nullptr, 0);
        }
    }

    if (fusion_thread.joinable()) fusion_thread.join();
    return 0;
}
