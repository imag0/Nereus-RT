#include "nereus_rt/platform.hpp"
#include "nereus_rt/paths.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/supervisor_gateway.hpp"
#ifdef NEREUS_PLATFORM_WINDOWS
#include "../../platform/windows/win_model_assets.hpp"
#endif

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdio>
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
    return path_utf8(utf8_path(bin_dir) / (std::string(base) + ".exe"));
#else
    return (fs::path(bin_dir) / base).string();
#endif
}
}  // namespace

int main(int argc, char** argv) {
#ifdef NEREUS_PLATFORM_WINDOWS
    platform::Utf8Arguments utf8_args(argc, argv);
#endif
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    std::string bin_dir = path_utf8(utf8_path(argv[0]).parent_path());
    if (bin_dir.empty()) bin_dir = ".";
    std::string asset_root = ".";
    std::string viz_dir = "visualization";
    std::string scenario = "port_approach";
    std::string nav_mode;
    uint16_t http_port = 8090;
    int duration_s = 0;  // 0 = run indefinitely
    uint32_t initial_targets = 6;
    bool no_http = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--asset-root" && i + 1 < argc) asset_root = argv[++i];
        else if (a == "--viz-dir" && i + 1 < argc) viz_dir = argv[++i];
        else if (a == "--scenario" && i + 1 < argc) scenario = argv[++i];
        else if (a == "--nav-mode" && i + 1 < argc) nav_mode = argv[++i];
        else if (a == "--http-port" && i + 1 < argc) http_port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (a == "--duration" && i + 1 < argc) duration_s = std::stoi(argv[++i]);
        else if (a == "--targets" && i + 1 < argc) initial_targets = static_cast<uint32_t>(std::stoi(argv[++i]));
        else if (a == "--no-http") no_http = true;
    }
#ifdef NEREUS_PLATFORM_WINDOWS
    asset_root = path_utf8(fs::absolute(utf8_path(asset_root)).lexically_normal());
    viz_dir = path_utf8(fs::absolute(utf8_path(viz_dir)).lexically_normal());
    bin_dir = path_utf8(fs::absolute(utf8_path(bin_dir)).lexically_normal());
#endif
    if (!nav_mode.empty() && nav_mode != "route" && nav_mode != "scripted" && nav_mode != "experimental") {
        std::cerr << "Invalid --nav-mode. Use route, scripted or experimental.\n";
        return 2;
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
    auto& controls = ctx.shm.ptr()->fault_ctrl;
    controls.target_vessel_count = initial_targets;
    std::snprintf(controls.scenario_name, sizeof(controls.scenario_name), "%s", scenario.c_str());
    ctx.shm.ptr()->route_plan = RoutePlanner::build_preset_route(scenario);
    if (nav_mode == "route") ctx.startup_nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
    if (nav_mode == "scripted") ctx.startup_nav_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
    controls.nav_mode = nav_mode.empty() && scenario == "turning_circle"
        ? NavOperatingMode::SCRIPTED_ENCOUNTER : ctx.startup_nav_mode;
    if (scenario == "restricted_vis") {
        controls.restricted_visibility_active = 1;
    }

    if (!platform::start_qnx_resource_manager(&ctx.shm) && platform::is_genuine_qnx()) {
        platform::log_rt_event("SUPERVISOR", 1, "QNX resource manager unavailable");
    }

    const auto model_dir = utf8_path(asset_root) / "models";
    const std::string cfg_file = path_utf8(model_dir / "griffith_runtime_config.json");
    const std::string weights_file = path_utf8(model_dir / "nereus_griffith.nrtw");
    ctx.cfg_file = cfg_file;
    std::string physics_cfg_file = cfg_file;
#ifdef NEREUS_PLATFORM_WINDOWS
    ctx.weights_file = weights_file;
    ctx.manifest_file = path_utf8(model_dir / "griffith_manifest.json");
    std::cout << "[NEURAL] config=" << ctx.cfg_file << " weights=" << ctx.weights_file
              << " manifest=" << ctx.manifest_file << std::endl;
    if (!platform::verified_physics_config(ctx.manifest_file, cfg_file)) {
        physics_cfg_file.clear();
        std::cerr << "[SUPERVISOR] Model configuration could not be verified. Using built-in physics defaults.\n";
    }
    const auto publish_process = [&](ipc::NeuralState state, uint32_t pid = 0) {
        __atomic_store_n(&ctx.shm.ptr()->neural_process, ipc::neural_state_word(pid, state), __ATOMIC_RELEASE);
    };
    uint64_t neural_retry_ns = 0;
    uint64_t neural_spawn_ns = 0;
    uint64_t retry_ms = 250;
    const auto back_off_neural = [&](uint64_t now) {
        neural_retry_ns = now + retry_ms * 1'000'000;
        retry_ms = std::min(retry_ms * 2, uint64_t{8000});
    };
#endif

    const struct { ipc::ServiceId id; const char* nm; int prio; } specs[5] = {
        {ipc::ServiceId::TELEMETRY, "nereus_telemetry", 24},
        {ipc::ServiceId::ESTIMATOR, "nereus_estimator", 22},
        {ipc::ServiceId::NEURAL, "nereus_neural", 16},
        {ipc::ServiceId::PREDICTOR, "nereus_predictor", 20},
        {ipc::ServiceId::COLLISION, "nereus_collision", 21},
    };
    std::array<SupervisedProcessInfo, 5> processes{};
    for (size_t i = 0; i < processes.size(); ++i) {
        processes[i].id = specs[i].id;
        processes[i].name = specs[i].nm;
        processes[i].exe_name = specs[i].nm;
        processes[i].rt_priority = specs[i].prio;
    }
    const auto publish_topology = [&] {
        std::lock_guard lock(ctx.topology_mu);
        std::copy(processes.begin(), processes.end(), ctx.procs);
    };

    auto args_for = [&](const SupervisedProcessInfo& p) -> std::string {
        if (p.id == ipc::ServiceId::TELEMETRY) {
            return "--scenario " + scenario + " --targets " + std::to_string(initial_targets) +
                   " --config \"" + physics_cfg_file + "\"";
        }
        if (p.id == ipc::ServiceId::ESTIMATOR || p.id == ipc::ServiceId::PREDICTOR) {
            return "--config \"" + physics_cfg_file + "\"";
        }
        if (p.id == ipc::ServiceId::NEURAL) {
#ifdef NEREUS_PLATFORM_WINDOWS
            return "--weights \"" + weights_file + "\" --config \"" + cfg_file +
                   "\" --manifest \"" + ctx.manifest_file + "\"";
#else
            return "--weights \"" + weights_file + "\" --config \"" + cfg_file + "\"";
#endif
        }
        return "";
    };

    for (auto& p : processes) {
        std::string exe = resolve_exe(bin_dir, p.exe_name);
        if (platform::spawn_service_process(exe, args_for(p), p.handle)) {
            p.alive = true;
            p.awaiting_ready = true;
#ifdef NEREUS_PLATFORM_WINDOWS
            if (p.id == ipc::ServiceId::NEURAL) {
                neural_spawn_ns = platform::monotonic_now_ns();
                publish_process(ipc::NeuralState::STARTING, p.handle.pid);
                p.awaiting_valid_output = true;
            }
#endif
            ctx.record_event("INFO", "SUPERVISOR", std::string("Spawned ") + p.name + " (PID=" + std::to_string(p.handle.pid) + ")");
        } else {
            ctx.record_event("ERROR", "SUPERVISOR", std::string("Failed to spawn ") + p.name);
#ifdef NEREUS_PLATFORM_WINDOWS
            std::cerr << "[SUPERVISOR] Failed to spawn " << exe
                      << " (Win32 error " << p.handle.launch_error << ")\n";
            if (p.id == ipc::ServiceId::NEURAL) {
                publish_process(ipc::NeuralState::SPAWN_FAILED);
                back_off_neural(platform::monotonic_now_ns());
            }
#endif
        }
    }
    publish_topology();

    if (!no_http) {
        if (run_http_gateway_thread(&ctx, http_port)) {
            ctx.record_event("INFO", "GATEWAY", "HTTP Maritime Command UI listening on port " + std::to_string(http_port));
            std::cout << "NEREUS RT Supervisor online [" << platform::runtime_platform_name()
                      << "] UI: http://127.0.0.1:" << http_port << std::endl;
        }
    }

    uint64_t t_start_ns = platform::monotonic_now_ns();
#ifdef NEREUS_PLATFORM_WINDOWS
    ipc::NeuralState last_neural_state = ipc::NeuralState::STARTING;
    ipc::NeuralReason last_neural_reason = ipc::NeuralReason::AWAITING_INPUT;
    ipc::NeuralMode last_neural_mode = ipc::NeuralMode::NO_PREDICTION;
    uint64_t next_summary_ns = t_start_ns + 5'000'000'000ULL;
#endif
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
                if (processes[2].alive) {
                    platform::terminate_process_hard(processes[2].handle);
#ifndef NEREUS_PLATFORM_WINDOWS
                    processes[2].alive = false;
                    processes[2].last_down_ns = platform::monotonic_now_ns();
#endif
                }
            }
            if (ctx.kill_predictor_requested) {
                ctx.kill_predictor_requested = false;
                if (processes[3].alive) {
                    platform::terminate_process_hard(processes[3].handle);
                    processes[3].alive = false;
                    processes[3].last_down_ns = platform::monotonic_now_ns();
                }
            }
        }

        // Watchdog supervision: track distinct Crash -> Spawn -> Service Ready -> Valid Output Restored stages
        for (auto& p : processes) {
            int sid = static_cast<int>(p.id);
#ifdef NEREUS_PLATFORM_WINDOWS
            const bool is_neural = p.id == ipc::ServiceId::NEURAL;
#endif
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
#ifdef NEREUS_PLATFORM_WINDOWS
                    if (is_neural && p.handle.pid != 0) {
                        publish_process(ipc::NeuralState::EXITED);
                        if (now_ns >= neural_spawn_ns + 10'000'000'000ULL) retry_ms = 250;
                        back_off_neural(now_ns);
                        std::cerr << "[NEURAL] NEURAL_PROCESS_EXITED PID=" << p.handle.pid
                                  << " code=0x" << std::hex << p.handle.exit_code << std::dec;
                        if (p.handle.exit_code == 0xC0000135) std::cerr << " (missing runtime DLL)";
                        if (p.handle.exit_code == 0xC000001D) std::cerr << " (illegal CPU instruction)";
                        std::cerr << '\n';
                    }
#endif
                }
                platform::close_process_handle(p.handle);
#ifdef NEREUS_PLATFORM_WINDOWS
                if (is_neural && now_ns < neural_retry_ns) continue;
                if (is_neural) __atomic_store_n(&ctx.shm.ptr()->neural_model, 0, __ATOMIC_RELEASE);
#endif
                std::string exe = resolve_exe(bin_dir, p.exe_name);
                if (platform::spawn_service_process(exe, args_for(p), p.handle)) {
                    uint64_t t_sp = platform::monotonic_now_ns();
                    p.alive = true;
                    p.awaiting_ready = true;
                    p.awaiting_valid_output = (p.id == ipc::ServiceId::NEURAL || p.id == ipc::ServiceId::PREDICTOR);
                    ++p.restart_count;
#ifdef NEREUS_PLATFORM_WINDOWS
                    if (is_neural) {
                        neural_spawn_ns = t_sp;
                        publish_process(ipc::NeuralState::STARTING, p.handle.pid);
                    }
#endif
                    p.last_spawn_ms = static_cast<double>(t_sp - p.last_down_ns) / 1e6;
                    ctx.record_event(
                        "WARN", "WATCHDOG",
                        std::string(p.name) + " process created (PID=" + std::to_string(p.handle.pid) +
                        ", spawn=" + std::to_string(static_cast<int>(p.last_spawn_ms)) + " ms, awaiting readiness)",
                        st
                    );
                }
#ifdef NEREUS_PLATFORM_WINDOWS
                else if (is_neural) {
                    publish_process(ipc::NeuralState::SPAWN_FAILED);
                    back_off_neural(now_ns);
                    std::cerr << "[NEURAL] NEURAL_PROCESS_LAUNCH_FAILED " << exe
                              << " (Win32 error " << p.handle.launch_error << ")\n";
                }
#endif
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
                    if (p.last_down_ns > 0) {
                        p.last_recovery_ms = static_cast<double>(hb.valid_output_ns - p.last_down_ns) / 1e6;
                        ctx.record_event("INFO", "RECOVERY",
                            std::string(p.name) + " valid hybrid output restored (" +
                            std::to_string(static_cast<int>(p.last_recovery_ms)) + " ms total recovery)", st);
                    }
                } else if (!p.awaiting_valid_output && p.service_ready) {
                    p.valid_output_restored = true;
                }
            }
        }
        publish_topology();
#ifdef NEREUS_PLATFORM_WINDOWS
        const auto* shared = ctx.shm.ptr();
        const auto service = ipc::neural_service_status(shared->neural_process, shared->neural_model);
        if (service.state != last_neural_state) {
            std::cerr << "[NEURAL] service=" << ipc::neural_state_name(service.state) << " PID=" << service.pid << '\n';
            last_neural_state = service.state;
        }
        ipc::NeuralMetrics metrics;
        if (shared->neural_metrics.read(metrics) &&
            (metrics.reason != last_neural_reason || metrics.mode != last_neural_mode || now_ns >= next_summary_ns)) {
            ipc::NeuralServiceTiming timing;
            if (!shared->neural_service_timing.read(timing) || timing.pid != service.pid) timing = {};
            std::cerr << "[NEURAL] mode=" << ipc::neural_mode_name(metrics.mode)
                      << " request=" << ipc::neural_mode_name(metrics.last_request_mode)
                      << " reason=" << ipc::neural_reason_name(metrics.reason)
                      << " budget_us=" << metrics.budget_us << " inference_samples=" << timing.samples
                      << " p50_us=" << timing.p50_us << " p95_us=" << timing.p95_us << " p99_us=" << timing.p99_us
                      << " timeouts=" << metrics.ipc_timeouts << " consecutive_failures=" << metrics.failed_requests
                      << " reconnects=" << metrics.reconnections << " restarts=" << processes[2].restart_count
                      << " last_success_seq=" << metrics.last_success_seq
                      << " last_success_mono_ns=" << metrics.last_success_ns << '\n';
            last_neural_reason = metrics.reason;
            last_neural_mode = metrics.mode;
            next_summary_ns = now_ns + 5'000'000'000ULL;
        }
#endif
    }

    stop_http_gateway(ctx);
    bool waiting_for_workers = false;
    for (auto& p : processes) {
        waiting_for_workers |= platform::request_process_stop(p.handle);
    }
    const uint64_t stop_deadline = platform::monotonic_now_ns() + 750'000'000;
    while (waiting_for_workers && platform::monotonic_now_ns() < stop_deadline) {
        waiting_for_workers = false;
        for (auto& p : processes) waiting_for_workers |= platform::is_process_alive(p.handle);
        if (waiting_for_workers) platform::sleep_ms(5);
    }
    bool workers_reaped = true;
    for (auto& p : processes) {
        if (platform::is_process_alive(p.handle)) {
            platform::log_rt_event("SUPERVISOR", 1, "Worker requires forced termination on shutdown");
            workers_reaped &= platform::terminate_process_hard(p.handle);
        }
        platform::close_process_handle(p.handle);
    }
    platform::stop_qnx_resource_manager();
    return workers_reaped ? 0 : 1;
}
