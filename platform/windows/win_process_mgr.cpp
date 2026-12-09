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
    HANDLE h = reinterpret_cast<HANDLE>(proc.os_handle);
    DWORD code = 0;
    if (!GetExitCodeProcess(h, &code)) {
        proc.running = false;
        return false;
    }
    if (code != STILL_ACTIVE) {
        proc.running = false;
        return false;
    }
    return true;
}

bool terminate_process_hard(ChildProcessHandle& proc) {
    if (proc.os_handle == -1) return false;
    HANDLE h = reinterpret_cast<HANDLE>(proc.os_handle);
    BOOL ok = TerminateProcess(h, 9);
    WaitForSingleObject(h, 500);
    proc.running = false;
    return ok != 0;
}

void close_process_handle(ChildProcessHandle& proc) {
    if (proc.os_handle != -1) {
        CloseHandle(reinterpret_cast<HANDLE>(proc.os_handle));
        proc.os_handle = -1;
    }
    proc.running = false;
}

}  // namespace nereus_rt::platform
