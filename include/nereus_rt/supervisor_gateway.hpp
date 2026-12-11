#pragma once
/**
 * Supervisory Watchdog, Event Timeline & Built-in Cross-Platform HTTP/JSON Gateway.
 * Serves live telemetry, predictions, process topology, and fault injection controls
 * directly from the native C++ runtime (Winsock2 on Windows, POSIX/io-sock on QNX/Linux).
 */

#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace nereus_rt {

struct EncounterRecorderFrame {
    uint32_t id = 0;
    uint32_t reset_epoch = 1;
    uint32_t plan_id = 0;
    double sim_time_s = 0.0;
    double min_cpa_m = 1e6;
    std::string trigger;
    std::string avoid_state;
    std::string env_preset;
    std::string pv_text;
    std::string snapshot_json;
};

struct TimelineEvent {
    uint64_t id = 0;
    double sim_time_s = 0.0;
    uint64_t monotonic_ms = 0;
    char severity[12]{"INFO"};
    char category[24]{"SYSTEM"};
    char message[160]{};
};

struct SupervisedProcessInfo {
    ipc::ServiceId id;
    const char* name;
    const char* exe_name;
    int rt_priority;
    platform::ChildProcessHandle handle;
    bool alive = false;
    bool service_ready = false;
    bool valid_output_restored = false;
    bool awaiting_ready = false;
    bool awaiting_valid_output = false;
    uint32_t restart_count = 0;
    uint64_t last_down_ns = 0;
    double last_spawn_ms = 0.0;
    double last_ready_ms = 0.0;
    double last_recovery_ms = 0.0;  // Full valid-output restoration latency after crash
};

class SupervisorContext {
public:
    static constexpr size_t kMaxEvents = 64;
    static constexpr size_t kMaxRecordedFrames = 140;

    void init(const std::string& bin_dir, const std::string& asset_root, const std::string& viz_dir);
    void record_event(const char* severity, const char* category, const std::string& msg, double sim_time_s = 0.0);

    std::string build_state_json();
    std::string build_world_json();
    std::string build_recorder_json();
    std::string handle_fault_post(const std::string& body, int& status);
    std::string cfg_file;
    NavOperatingMode startup_nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
#ifdef NEREUS_PLATFORM_WINDOWS
    std::string weights_file;
    std::string manifest_file;
#endif

    std::mutex mu;
    std::string bin_dir;
    std::string asset_root;
    std::string viz_dir;
    platform::SharedStateRegion shm;
    std::mutex topology_mu;
    SupervisedProcessInfo procs[5]{};  // telemetry, estimator, neural, predictor, collision
    std::array<TimelineEvent, kMaxEvents> events{};
    size_t event_head = 0;
    size_t event_count = 0;
    uint64_t next_event_id = 1;
    std::atomic<bool> running{true};
    std::mutex gateway_mu;
    std::condition_variable gateway_idle;
    size_t gateway_tasks = 0;
    std::vector<uintptr_t> gateway_clients;
    bool kill_neural_requested = false;
    bool kill_predictor_requested = false;

    bool auto_record_enabled = true;
    uint32_t next_record_id = 1;
    double last_record_sim_s = -1e9;
    std::string last_rec_state = "MONITOR";
    std::vector<EncounterRecorderFrame> recorded_frames;
    std::string cached_world_key;
    std::string cached_world_json;
};

/** Start non-blocking HTTP server thread on bind_port (returns false on socket failure). */
bool run_http_gateway_thread(SupervisorContext* ctx, uint16_t port);
void stop_http_gateway(SupervisorContext& ctx);

}  // namespace nereus_rt
