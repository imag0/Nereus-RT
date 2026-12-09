#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <atomic>
#include <cmath>
#include <csignal>
#include <cstring>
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
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    std::string scenario = "port_approach";
    uint32_t targets = 6;
    std::string replay_path;
    std::string cfg_path;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--scenario" && i + 1 < argc) scenario = argv[++i];
        else if (a == "--targets" && i + 1 < argc) targets = static_cast<uint32_t>(std::stoi(argv[++i]));
        else if (a == "--replay" && i + 1 < argc) replay_path = argv[++i];
        else if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
    }

    platform::drop_excess_privileges();
    platform::set_realtime_priority(24, true);

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    RuntimeModelConfig& mcfg = *mcfg_ptr;
    if (!cfg_path.empty()) {
        try { mcfg = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}
    }

    platform::SharedStateRegion shm;
    for (int retry = 0; retry < 40 && !shm.open_or_create("state", false); ++retry) {
        platform::sleep_ms(25);
    }

    auto gen_ptr = std::make_unique<MaritimeScenarioGenerator>();
    MaritimeScenarioGenerator& gen = *gen_ptr;
    gen.configure(scenario, mcfg.vessel, targets);
    if (!replay_path.empty()) gen.load_darus_replay(replay_path);
    if (shm.ptr() && shm.ptr()->route_plan.waypoint_count < 2) {
        shm.ptr()->route_plan = gen.route_plan();
    } else if (shm.ptr()) {
        gen.set_route_plan(shm.ptr()->route_plan);
    }

    platform::IpcServer srv;
    if (!srv.bind("tele_svc")) {
        platform::log_rt_event("nereus_telemetry", 2, "Failed to bind tele_svc");
        return 1;
    }

    std::mutex snap_mu;
    auto latest_ptr = std::make_unique<TelemetrySnapshot>();
    gen.step_and_emit_into(0.02, FaultControlState{}, *latest_ptr);
    TelemetrySnapshot& latest = *latest_ptr;
    latest.monotonic_ns = platform::monotonic_now_ns();

    auto hist_ptr = std::make_unique<LatencyHistogram>(20000.0);  // 50 Hz (20 ms deadline)
    LatencyHistogram& hist = *hist_ptr;
    auto thread_snap_ptr = std::make_unique<TelemetrySnapshot>();
    auto reply_copy_ptr = std::make_unique<TelemetrySnapshot>();
    uint64_t cycles = 0;
    uint64_t ready_ns = platform::monotonic_now_ns();
    uint32_t applied_route_seq = shm.ptr() ? shm.ptr()->fault_ctrl.route_edit_seq : 1;
    uint32_t applied_epoch = shm.ptr() ? shm.ptr()->fault_ctrl.reset_epoch : 1;
    std::string applied_scenario = scenario;

    // 50 Hz acquisition simulation thread
    std::thread sim_thread([&]() {
        uint64_t next_tick = platform::monotonic_now_ns();
        CandidateManoeuvrePlan exp_copy{};
        while (!g_stop.load()) {
            next_tick += 20000000ULL;  // 20 ms
            uint64_t t0 = platform::monotonic_now_ns();
            FaultControlState faults{};
            const CandidateManoeuvrePlan* exp_ptr = nullptr;
            if (shm.ptr()) {
                faults = shm.ptr()->fault_ctrl;
                if (faults.route_edit_seq != applied_route_seq) {
                    if (shm.ptr()->route_plan.waypoint_count >= 2) {
                        gen.set_route_plan(shm.ptr()->route_plan);
                    }
                    applied_route_seq = faults.route_edit_seq;
                }
                if (faults.nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE) {
                    for (int tries = 0; tries < 3; ++tries) {
                        uint64_t a1 = __atomic_load_n(&shm.ptr()->avoid_seq, __ATOMIC_ACQUIRE);
                        if (a1 & 1ULL) continue;
                        exp_copy = shm.ptr()->latest_avoidance_plan;
                        uint64_t a2 = __atomic_load_n(&shm.ptr()->avoid_seq, __ATOMIC_ACQUIRE);
                        if (a1 == a2) { exp_ptr = &exp_copy; break; }
                    }
                }
            }

            TelemetrySnapshot& s = *thread_snap_ptr;
            int substeps = 1;
            if (faults.sim_speed_multiplier <= 0.01) {
                substeps = 0;
            } else if (faults.sim_speed_multiplier >= 1.5) {
                substeps = std::min(10, static_cast<int>(std::lround(faults.sim_speed_multiplier)));
            }
            if (substeps > 0) {
                for (int sub = 0; sub < substeps; ++sub) {
                    gen.step_and_emit_into(0.02, faults, s, exp_ptr);
                }
            } else if (faults.reset_epoch != applied_epoch || std::string(faults.scenario_name) != applied_scenario) {
                gen.step_and_emit_into(0.0, faults, s, exp_ptr);
            }
            if (shm.ptr() && (faults.reset_epoch != applied_epoch || std::string(faults.scenario_name) != applied_scenario)) {
                applied_epoch = faults.reset_epoch;
                applied_scenario = faults.scenario_name;
                shm.ptr()->route_plan = gen.route_plan();
                shm.ptr()->latest_avoidance_plan = CandidateManoeuvrePlan{};
            }
            s.monotonic_ns = platform::monotonic_now_ns();
            {
                std::lock_guard<std::mutex> lk(snap_mu);
                latest = s;
            }
            if (shm.ptr()) {
                shm.ptr()->latest_telemetry = s;
                auto& hb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::TELEMETRY)];
                hb.service_id = static_cast<uint8_t>(ipc::ServiceId::TELEMETRY);
                hb.healthy = 1;
                hb.service_ready = 1;
                hb.service_ready_ns = ready_ns;
                hb.pid = platform::current_pid();
                hb.cycles_completed = ++cycles;
                hb.timing = hist.compute_stats(20000.0);
            }
            double us = static_cast<double>(platform::monotonic_now_ns() - t0) / 1000.0;
            hist.record_us(us);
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
        if (hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::TELEMETRY_SNAPSHOT)) {
            TelemetrySnapshot& copy = *reply_copy_ptr;
            {
                std::lock_guard<std::mutex> lk(snap_mu);
                copy = latest;
            }
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::TELEMETRY_SNAPSHOT);
            srv.reply(rhandle, rh, &copy, sizeof(copy));
        } else {
            ipc::WireHeader rh = hdr;
            rh.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            srv.reply(rhandle, rh, nullptr, 0);
        }
    }

    if (sim_thread.joinable()) sim_thread.join();
    return 0;
}
