#include "nereus_rt/platform.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <string>

namespace nereus_rt::platform {

bool spawn_service_process(
    const std::string& exe_path,
    const std::string& args,
    ChildProcessHandle& out_proc
) {
    STARTUPINFOA si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    std::string cmd = "\"" + exe_path + "\" " + args;
    if (!CreateProcessA(
            nullptr,
            cmd.data(),
            nullptr,
            nullptr,
            FALSE,
            CREATE_NO_WINDOW,
            nullptr,
            nullptr,
            &si,
            &pi)) {
        return false;
    }
    CloseHandle(pi.hThread);
    out_proc.pid = static_cast<uint32_t>(pi.dwProcessId);
    out_proc.os_handle = reinterpret_cast<int64_t>(pi.hProcess);
    out_proc.running = true;
    return true;
}

bool is_process_alive(ChildProcessHandle& proc) {
    if (!proc.running || proc.os_handle == -1) return false;
    const DWORD wait = WaitForSingleObject(reinterpret_cast<HANDLE>(proc.os_handle), 0);
    if (wait == WAIT_OBJECT_0) {
        proc.running = false;
        return false;
    }
    if (wait != WAIT_TIMEOUT) log_rt_event("PROCESS", 2, "Could not query child handle");
    return true;
}

bool request_process_stop(ChildProcessHandle&) {
    // The existing Win32 worker processes do not expose a shutdown signal.
    return false;
}

bool terminate_process_hard(ChildProcessHandle& proc) {
    if (!is_process_alive(proc)) return !proc.running;
    HANDLE h = reinterpret_cast<HANDLE>(proc.os_handle);
    if (GetProcessId(h) != proc.pid) return false;
    if (!TerminateProcess(h, 9)) return !is_process_alive(proc);
    if (WaitForSingleObject(h, 500) != WAIT_OBJECT_0) return false;
    proc.running = false;
    return true;
}

void close_process_handle(ChildProcessHandle& proc) {
    if (proc.os_handle != -1) {
        CloseHandle(reinterpret_cast<HANDLE>(proc.os_handle));
        proc.os_handle = -1;
    }
    proc.running = false;
    proc.pid = 0;
}

}  // namespace nereus_rt::platform
