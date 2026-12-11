#pragma once
/**
 * Platform Runtime Abstraction Layer for NEREUS RT.
 *
 * Implementations:
 * - platform/qnx/:     Native QNX Neutrino 8.0 (MsgSend/Receive/Reply, Pulses,
 *                      name_attach, resmgr_attach /dev/nereus_rt, SCHED_FIFO,
 *                      TimerTimeout, shm_open, procmgr_ability)
 * - platform/linux/:   POSIX/Linux runtime (Unix domain SEQPACKET, clock_nanosleep, shm_open)
 * - platform/windows/: Win32 runtime (Named Pipes, QPC monotonic clock, CreateFileMapping)
 *
 * Note: runtime_platform_name() ALWAYS reports the genuine compiled target OS;
 * host platforms never spoof QNX execution.
 */

#include "nereus_rt/ipc.hpp"

#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace nereus_rt::platform {

inline std::string ipc_namespace_prefix() {
    const char* ns = std::getenv("NEREUS_RT_NS");
    if (!ns || ns[0] == '\0') return "";
    return std::string(ns) + "_";
}

const char* runtime_platform_name();
bool is_genuine_qnx();

/** High-resolution monotonic clock in nanoseconds. */
uint64_t monotonic_now_ns();
void sleep_until_ns(uint64_t target_ns);
void sleep_ms(uint32_t ms);

/** Real-time thread scheduling, priority inheritance mutex, and CPU affinity. */
bool set_realtime_priority(int priority, bool fifo_policy = true);
bool pin_thread_cpu(uint32_t cpu_mask);
bool drop_excess_privileges();
uint32_t current_pid();
double process_rss_mb();

#ifdef NEREUS_PLATFORM_WINDOWS
// The narrow CRT arguments may already have lost characters on legacy code pages.
class Utf8Arguments {
public:
    Utf8Arguments(int& argc, char**& argv);

private:
    std::vector<std::string> strings_;
    std::vector<char*> pointers_;
};

enum class IpcResult { OK, DISCONNECTED, TIMEOUT, INVALID_FRAME };
#endif

/** Emit diagnostic trace/slog event (QNX slogger2 / TraceEvent, stderr fallback on host). */
void log_rt_event(const char* component, int severity, const char* msg);

/** Bounded Synchronous Message Server (QNX ChannelCreate + name_attach; NamedPipe/UnixSocket on host). */
class IpcServer {
public:
    IpcServer() = default;
    ~IpcServer();

    IpcServer(const IpcServer&) = delete;
    IpcServer& operator=(const IpcServer&) = delete;

    bool bind(const std::string& endpoint_name);
    void close();

    /** Wait up to timeout_ms for a request; returns request message type or 0 on timeout/error. */
    bool receive(
        ipc::WireHeader& out_hdr,
        void* payload_buf,
        size_t max_payload,
        uint32_t timeout_ms,
        int64_t& out_reply_handle
    );

    bool reply(
        int64_t reply_handle,
        const ipc::WireHeader& hdr,
        const void* payload,
        size_t payload_bytes
    );

#ifdef NEREUS_PLATFORM_WINDOWS
    bool reply_before(int64_t reply_handle, const ipc::WireHeader& hdr, const void* payload,
                      size_t payload_bytes, uint64_t deadline_ns);
#endif

private:
    struct Impl;
    Impl* impl_ = nullptr;
};

/** Bounded Synchronous Message Client (QNX name_open + MsgSend + TimerTimeout; NamedPipe/UnixSocket on host). */
class IpcClient {
public:
    IpcClient() = default;
    ~IpcClient();

    IpcClient(const IpcClient&) = delete;
    IpcClient& operator=(const IpcClient&) = delete;

    bool connect(const std::string& endpoint_name, uint32_t timeout_ms = 500);
    void disconnect();
    bool is_connected() const;

    bool send_receive(
        ipc::MsgType type,
        uint16_t sender_id,
        uint64_t seq,
        const void* req_payload,
        size_t req_bytes,
        ipc::WireHeader& resp_hdr,
        void* resp_payload,
        size_t max_resp_bytes,
        uint32_t timeout_ms = 50
    );

    bool send_pulse_code(int8_t code, int32_t value);

#ifdef NEREUS_PLATFORM_WINDOWS
    IpcResult last_result() const { return last_result_; }
#endif

private:
    struct Impl;
    Impl* impl_ = nullptr;
#ifdef NEREUS_PLATFORM_WINDOWS
    IpcResult last_result_ = IpcResult::DISCONNECTED;
#endif
};

/** Cross-process Shared Memory Region (shm_open+mmap on QNX/Linux, CreateFileMapping on Windows). */
class SharedStateRegion {
public:
    SharedStateRegion() = default;
    ~SharedStateRegion();

    SharedStateRegion(const SharedStateRegion&) = delete;
    SharedStateRegion& operator=(const SharedStateRegion&) = delete;

    bool open_or_create(const std::string& name, bool create_owner);
    void close();

    ipc::SharedTelemetryState* ptr() { return ptr_; }
    const ipc::SharedTelemetryState* ptr() const { return ptr_; }

private:
    struct Impl;
    Impl* impl_ = nullptr;
    ipc::SharedTelemetryState* ptr_ = nullptr;
};

/** Isolated Process Lifecycle Manager (spawn, health poll, controlled kill, respawn). */
struct ChildProcessHandle {
    uint32_t pid = 0;
    int64_t os_handle = -1;
    bool running = false;
#ifdef NEREUS_PLATFORM_WINDOWS
    uint32_t exit_code = 0;
    uint32_t launch_error = 0;
#endif
};

bool spawn_service_process(
    const std::string& exe_path,
    const std::string& args,
    ChildProcessHandle& out_proc
);

inline std::vector<std::string> split_command_args(const std::string& args) {
    std::vector<std::string> out;
    std::string cur;
    bool in_arg = false;
    char quote = '\0';
    for (char c : args) {
        if (quote != '\0') {
            if (c == quote) {
                quote = '\0';
            } else {
                cur.push_back(c);
            }
        } else if (c == '"' || c == '\'') {
            quote = c;
            in_arg = true;
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            if (in_arg) {
                out.push_back(std::move(cur));
                cur.clear();
                in_arg = false;
            }
        } else {
            cur.push_back(c);
            in_arg = true;
        }
    }
    if (in_arg) out.push_back(std::move(cur));
    return out;
}
bool is_process_alive(ChildProcessHandle& proc);
bool request_process_stop(ChildProcessHandle& proc);
bool terminate_process_hard(ChildProcessHandle& proc);
void close_process_handle(ChildProcessHandle& proc);

/** QNX Resource Manager hook (no-op on non-QNX hosts; exposes /dev/nereus_rt on QNX 8.0). */
bool start_qnx_resource_manager(SharedStateRegion* shm_region);
void stop_qnx_resource_manager();

}  // namespace nereus_rt::platform
