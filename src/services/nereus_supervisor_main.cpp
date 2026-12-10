#include "nereus_rt/platform.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/supervisor_gateway.hpp"

#include <atomic>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <string>

using namespace nereus_rt;
namespace fs = std::filesystem;

namespace {
std::atomic<bool> g_stop{false};
void on_sig(int) { g_stop.store(true); }

std::string resolve_exe(const std::string& bin_dir, const char* base) {
#ifdef _WIN32
    return (fs::path(bin_dir) / (std::string(base) + ".exe")).string();
#else
    return (fs::path(bin_dir) / base).string();
#endif
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    std::string bin_dir = fs::path(argv[0]).parent_path().string();
    if (bin_dir.empty()) bin_dir = ".";
    std::string asset_root = ".";
    std::string viz_dir = "visualization";
    std::string scenario = "port_approach";
    uint16_t http_port = 8090;
    int duration_s = 0;  // 0 = run indefinitely
    uint32_t initial_targets = 6;
    bool no_http = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--asset-root" && i + 1 < argc) asset_root = argv[++i];
        else if (a == "--viz-dir" && i + 1 < argc) viz_dir = argv[++i];
        else if (a == "--scenario" && i + 1 < argc) scenario = argv[++i];
        else if (a == "--http-port" && i + 1 < argc) http_port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (a == "--duration" && i + 1 < argc) duration_s = std::stoi(argv[++i]);
        else if (a == "--targets" && i + 1 < argc) initial_targets = static_cast<uint32_t>(std::stoi(argv[++i]));
        else if (a == "--no-http") no_http = true;
    }

    if (!platform::drop_excess_privileges() && platform::is_genuine_qnx()) {
        platform::log_rt_event("SUPERVISOR", 1, "QNX ability configuration failed");
    }
    platform::set_realtime_priority(28, true);

    SupervisorContext ctx;
    ctx.init(bin_dir, asset_root, viz_dir);

    if (!ctx.shm.open_or_create("state", true)) {
        std::cerr << "FATAL: Failed to allocate SharedStateRegion\n";
        return 1;
    }
    ctx.shm.ptr()->fault_ctrl.target_vessel_count = initial_targets;
    ctx.shm.ptr()->fault_ctrl.adaptive_scheduling_enabled = 1;
    ctx.shm.ptr()->route_plan = RoutePlanner::build_preset_route(scenario);
    if (scenario == "turning_circle") {
        ctx.shm.ptr()->fault_ctrl.nav_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
    }
    if (scenario == "restricted_vis") {
        ctx.shm.ptr()->fault_ctrl.restricted_visibility_active = 1;
    }

    if (!platform::start_qnx_resource_manager(&ctx.shm) && platform::is_genuine_qnx()) {
        platform::log_rt_event("SUPERVISOR", 1, "QNX resource manager unavailable");
    }

    std::string cfg_file = (fs::path(asset_root) / "models/griffith_runtime_config.json").string();
    std::string weights_file = (fs::path(asset_root) / "models/nereus_griffith.nrtw").string();
    ctx.cfg_file = cfg_file;

    const struct { ipc::ServiceId id; const char* nm; int prio; } specs[5] = {
        {ipc::ServiceId::TELEMETRY, "nereus_telemetry", 24},
        {ipc::ServiceId::ESTIMATOR, "nereus_estimator", 22},
        {ipc::ServiceId::NEURAL, "nereus_neural", 16},
        {ipc::ServiceId::PREDICTOR, "nereus_predictor", 20},
        {ipc::ServiceId::COLLISION, "nereus_collision", 21},
    };
    for (int i = 0; i < 5; ++i) {
        ctx.procs[i] = SupervisedProcessInfo{};
        ctx.procs[i].id = specs[i].id;
        ctx.procs[i].name = specs[i].nm;
        ctx.procs[i].exe_name = specs[i].nm;
        ctx.procs[i].rt_priority = specs[i].prio;
    }

    auto args_for = [&](const SupervisedProcessInfo& p) -> std::string {
        if (p.id == ipc::ServiceId::TELEMETRY) {
            return "--scenario " + scenario + " --targets " + std::to_string(initial_targets) +
                   " --config \"" + cfg_file + "\"";
        }
        if (p.id == ipc::ServiceId::ESTIMATOR || p.id == ipc::ServiceId::PREDICTOR) {
            return "--config \"" + cfg_file + "\"";
        }
        if (p.id == ipc::ServiceId::NEURAL) {
            return "--weights \"" + weights_file + "\" --config \"" + cfg_file + "\"";
        }
        return "";
    };

    for (auto& p : ctx.procs) {
        std::string exe = resolve_exe(bin_dir, p.exe_name);
        if (platform::spawn_service_process(exe, args_for(p), p.handle)) {
            p.alive = true;
            p.awaiting_ready = true;
            ctx.record_event("INFO", "SUPERVISOR", std::string("Spawned ") + p.name + " (PID=" + std::to_string(p.handle.pid) + ")");
        } else {
            ctx.record_event("ERROR", "SUPERVISOR", std::string("Failed to spawn ") + p.name);
        }
    }

    if (!no_http) {
        if (run_http_gateway_thread(&ctx, http_port)) {
            ctx.record_event("INFO", "GATEWAY", "HTTP Maritime Command UI listening on port " + std::to_string(http_port));
            std::cout << "NEREUS RT Supervisor online [" << platform::runtime_platform_name()
                      << "] UI: http://127.0.0.1:" << http_port << std::endl;
        }
    }

    uint64_t t_start_ns = platform::monotonic_now_ns();
    while (!g_stop.load()) {
        platform::sleep_ms(50);
        uint64_t now_ns = platform::monotonic_now_ns();
        if (duration_s > 0 && (now_ns - t_start_ns) >= static_cast<uint64_t>(duration_s) * 1000000000ULL) {
            break;
        }

        double st = ctx.shm.ptr() ? ctx.shm.ptr()->latest_predictions.sim_time_s : 0.0;

        // Handle UI/API process kill injection requests
        {
            std::lock_guard<std::mutex> lk(ctx.mu);
            if (ctx.kill_neural_requested) {
                ctx.kill_neural_requested = false;
                if (ctx.procs[2].alive) {
                    platform::terminate_process_hard(ctx.procs[2].handle);
                    ctx.procs[2].alive = false;
                    ctx.procs[2].last_down_ns = platform::monotonic_now_ns();
                }
            }
            if (ctx.kill_predictor_requested) {
                ctx.kill_predictor_requested = false;
                if (ctx.procs[3].alive) {
                    platform::terminate_process_hard(ctx.procs[3].handle);
                    ctx.procs[3].alive = false;
                    ctx.procs[3].last_down_ns = platform::monotonic_now_ns();
                }
            }
        }

        // Watchdog supervision: track distinct Crash -> Spawn -> Service Ready -> Valid Output Restored stages
        for (auto& p : ctx.procs) {
            int sid = static_cast<int>(p.id);
            bool alive_now = platform::is_process_alive(p.handle);
            if (!alive_now) {
                if (p.alive || p.last_down_ns == 0) {
                    p.last_down_ns = now_ns;
                    p.alive = false;
                    p.service_ready = false;
                    p.valid_output_restored = false;
                    if (ctx.shm.ptr()) {
                        ctx.shm.ptr()->heartbeats[sid].service_ready = 0;
                        ctx.shm.ptr()->heartbeats[sid].healthy = 0;
                        ctx.shm.ptr()->heartbeats[sid].valid_output_ns = 0;
                        if (p.id == ipc::ServiceId::TELEMETRY) {
                            // A new generator starts its simulation clock from zero.
                            ++ctx.shm.ptr()->fault_ctrl.reset_epoch;
                        }
                    }
                    ctx.record_event("ERROR", "WATCHDOG", std::string(p.name) + " termination detected -> deterministic fallback active", st);
                }
                platform::close_process_handle(p.handle);
                std::string exe = resolve_exe(bin_dir, p.exe_name);
                if (platform::spawn_service_process(exe, args_for(p), p.handle)) {
                    uint64_t t_sp = platform::monotonic_now_ns();
                    p.alive = true;
                    p.awaiting_ready = true;
                    p.awaiting_valid_output = (p.id == ipc::ServiceId::NEURAL || p.id == ipc::ServiceId::PREDICTOR);
                    ++p.restart_count;
                    p.last_spawn_ms = static_cast<double>(t_sp - p.last_down_ns) / 1e6;
                    ctx.record_event(
                        "WARN", "WATCHDOG",
                        std::string(p.name) + " process created (PID=" + std::to_string(p.handle.pid) +
                        ", spawn=" + std::to_string(static_cast<int>(p.last_spawn_ms)) + " ms, awaiting readiness)",
                        st
                    );
                }
            } else if (ctx.shm.ptr()) {
                const auto& hb = ctx.shm.ptr()->heartbeats[sid];
                if (p.awaiting_ready && hb.pid == p.handle.pid && hb.service_ready != 0 && hb.service_ready_ns > 0) {
                    p.service_ready = true;
                    p.awaiting_ready = false;
                    if (p.last_down_ns > 0) {
                        p.last_ready_ms = static_cast<double>(hb.service_ready_ns - p.last_down_ns) / 1e6;
                        ctx.record_event(
                            "INFO", "RECOVERY",
                            std::string(p.name) + " service ready (" + std::to_string(static_cast<int>(p.last_ready_ms)) + " ms)",
                            st
                        );
                    }
                }
                if (p.awaiting_valid_output && p.service_ready && hb.valid_output_ns > p.last_down_ns) {
                    p.valid_output_restored = true;
                    p.awaiting_valid_output = false;
                    p.last_recovery_ms = static_cast<double>(hb.valid_output_ns - p.last_down_ns) / 1e6;
                    ctx.record_event(
                        "INFO", "RECOVERY",
                        std::string(p.name) + " valid hybrid output restored (" +
                        std::to_string(static_cast<int>(p.last_recovery_ms)) + " ms total recovery)",
                        st
                    );
                } else if (!p.awaiting_valid_output && p.service_ready) {
                    p.valid_output_restored = true;
                }
            }
        }
    }

    stop_http_gateway(ctx);
    bool waiting_for_workers = false;
    for (auto& p : ctx.procs) {
        waiting_for_workers |= platform::request_process_stop(p.handle);
    }
    const uint64_t stop_deadline = platform::monotonic_now_ns() + 750'000'000;
    while (waiting_for_workers && platform::monotonic_now_ns() < stop_deadline) {
        waiting_for_workers = false;
        for (auto& p : ctx.procs) waiting_for_workers |= platform::is_process_alive(p.handle);
        if (waiting_for_workers) platform::sleep_ms(5);
    }
    bool workers_reaped = true;
    for (auto& p : ctx.procs) {
        if (platform::is_process_alive(p.handle)) {
            platform::log_rt_event("SUPERVISOR", 1, "Worker requires forced termination on shutdown");
            workers_reaped &= platform::terminate_process_hard(p.handle);
        }
        platform::close_process_handle(p.handle);
    }
    platform::stop_qnx_resource_manager();
    return workers_reaped ? 0 : 1;
}
