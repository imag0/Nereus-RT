#include "nereus_rt/platform.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>

#include <cstdio>

namespace nereus_rt::platform {
namespace {

uint64_t qpc_freq() {
    static const uint64_t freq = []() {
        LARGE_INTEGER f{};
        QueryPerformanceFrequency(&f);
        return static_cast<uint64_t>(f.QuadPart > 0 ? f.QuadPart : 10000000ULL);
    }();
    return freq;
}

}  // namespace

const char* runtime_platform_name() {
    return "windows_x86_64_host_ipc";
}

bool is_genuine_qnx() {
    return false;
}

uint64_t monotonic_now_ns() {
    LARGE_INTEGER cnt{};
    QueryPerformanceCounter(&cnt);
    uint64_t ticks = static_cast<uint64_t>(cnt.QuadPart);
    uint64_t f = qpc_freq();
    uint64_t sec = ticks / f;
    uint64_t rem = ticks % f;
    return sec * 1000000000ULL + (rem * 1000000000ULL) / f;
}

void sleep_until_ns(uint64_t target_ns) {
    uint64_t now = monotonic_now_ns();
    if (now >= target_ns) return;
    uint64_t diff_ms = (target_ns - now) / 1000000ULL;
    if (diff_ms > 1) {
        Sleep(static_cast<DWORD>(diff_ms - 1));
    }
    while (monotonic_now_ns() < target_ns) {
        SwitchToThread();
    }
}

void sleep_ms(uint32_t ms) {
    Sleep(ms);
}

bool set_realtime_priority(int priority, bool fifo_policy) {
    (void)fifo_policy;
    int win_prio = THREAD_PRIORITY_NORMAL;
    if (priority >= 25) win_prio = THREAD_PRIORITY_TIME_CRITICAL;
    else if (priority >= 20) win_prio = THREAD_PRIORITY_HIGHEST;
    else if (priority >= 15) win_prio = THREAD_PRIORITY_ABOVE_NORMAL;
    return SetThreadPriority(GetCurrentThread(), win_prio) != 0;
}

bool pin_thread_cpu(uint32_t cpu_mask) {
    if (cpu_mask == 0) return false;
    return SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(cpu_mask)) != 0;
}

bool drop_excess_privileges() {
    return true;
}

uint32_t current_pid() {
    return static_cast<uint32_t>(GetCurrentProcessId());
}

double process_rss_mb() {
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
        return static_cast<double>(pmc.WorkingSetSize) / (1024.0 * 1024.0);
    }
    return 0.0;
}

void log_rt_event(const char* component, int severity, const char* msg) {
    std::fprintf(stderr, "[%s][sev=%d] %s\n", component ? component : "NEREUS_RT", severity, msg ? msg : "");
}

bool start_qnx_resource_manager(SharedStateRegion* shm_region) {
    (void)shm_region;
    return false;
}

void stop_qnx_resource_manager() {}

}  // namespace nereus_rt::platform
