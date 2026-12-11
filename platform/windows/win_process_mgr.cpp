#include "nereus_rt/platform.hpp"
#include "nereus_rt/paths.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>

#include <memory>
#include <stdexcept>
#include <string>

namespace nereus_rt::platform {

Utf8Arguments::Utf8Arguments(int& argc, char**& argv) {
    int count = 0;
    std::unique_ptr<wchar_t*, decltype(&LocalFree)> wide(
        CommandLineToArgvW(GetCommandLineW(), &count), &LocalFree);
    if (!wide) throw std::runtime_error("Cannot read the Windows command line");
    strings_.reserve(count);
    for (int i = 0; i < count; ++i) {
        const auto text = std::wstring_view(wide.get()[i]);
        if (text.empty()) {
            strings_.emplace_back();
            continue;
        }
        const int length = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, text.data(),
            static_cast<int>(text.size()), nullptr, 0, nullptr, nullptr);
        if (length == 0) throw std::runtime_error("Invalid Unicode in the Windows command line");
        auto& value = strings_.emplace_back(length, '\0');
        WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, text.data(),
            static_cast<int>(text.size()), value.data(), length, nullptr, nullptr);
    }
    pointers_.reserve(count + 1);
    for (auto& value : strings_) pointers_.push_back(value.data());
    pointers_.push_back(nullptr);
    argc = count;
    argv = pointers_.data();
}

bool spawn_service_process(
    const std::string& exe_path,
    const std::string& args,
    ChildProcessHandle& out_proc
) {
    out_proc.launch_error = 0;
    out_proc.exit_code = 0;
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    const auto executable = utf8_path(exe_path).native();
    const auto cmd_utf8 = "\"" + exe_path + "\" " + args;
    const int size = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, cmd_utf8.c_str(), -1, nullptr, 0);
    if (size == 0) {
        out_proc.launch_error = GetLastError();
        return false;
    }
    std::wstring cmd(size, L'\0');
    MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, cmd_utf8.c_str(), -1, cmd.data(), size);
    if (!CreateProcessW(
            executable.c_str(),
            cmd.data(),
            nullptr,
            nullptr,
            FALSE,
            CREATE_NO_WINDOW,
            nullptr,
            nullptr,
            &si,
            &pi)) {
        out_proc.launch_error = GetLastError();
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
        DWORD code = 0;
        if (GetExitCodeProcess(reinterpret_cast<HANDLE>(proc.os_handle), &code)) proc.exit_code = code;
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
    proc.exit_code = 9;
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
