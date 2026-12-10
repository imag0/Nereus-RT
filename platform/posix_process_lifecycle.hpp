#pragma once

#include "nereus_rt/platform.hpp"

#include <cerrno>
#include <signal.h>
#include <sys/wait.h>

namespace nereus_rt::platform {

void close_process_handle(ChildProcessHandle& proc) {
    proc = {};
}

namespace {

// Only an unreaped child of this process can return 0 from waitpid. In
// particular, ECHILD is not permission to signal a possibly reused PID.
int poll_owned_child(ChildProcessHandle& proc) {
    if (!proc.running || proc.pid == 0 || proc.os_handle != proc.pid) return -1;
    const auto pid = static_cast<pid_t>(proc.pid);
    int status;
    pid_t observed;
    do {
        observed = waitpid(pid, &status, WNOHANG);
    } while (observed == -1 && errno == EINTR);
    if (observed == 0) return 0;
    if (observed == pid || errno == ECHILD) {
        close_process_handle(proc);
        return -1;
    }
    log_rt_event("PROCESS", 2, "Could not query owned child state");
    return 1;
}

bool signal_owned_child(ChildProcessHandle& proc, int signal) {
    if (poll_owned_child(proc) != 0) return false;
    return kill(static_cast<pid_t>(proc.pid), signal) == 0;
}

}  // namespace

bool is_process_alive(ChildProcessHandle& proc) {
    return poll_owned_child(proc) >= 0;
}

bool request_process_stop(ChildProcessHandle& proc) {
    return signal_owned_child(proc, SIGTERM);
}

bool terminate_process_hard(ChildProcessHandle& proc) {
    if (!signal_owned_child(proc, SIGKILL)) {
        return poll_owned_child(proc) < 0 && !proc.running;
    }
    const uint64_t deadline = monotonic_now_ns() + 500'000'000;
    while (is_process_alive(proc)) {
        if (monotonic_now_ns() >= deadline) {
            log_rt_event("PROCESS", 2, "Signaled child did not exit within the reap interval");
            return false;
        }
        sleep_ms(1);
    }
    return true;
}

}  // namespace nereus_rt::platform
