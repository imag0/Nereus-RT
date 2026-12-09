#include "nereus_rt/platform.hpp"

#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <string>

namespace nereus_rt::platform {

const char* runtime_platform_name() {
    return "linux_x86_64_posix_ipc";
}

bool is_genuine_qnx() {
    return false;
}

uint64_t monotonic_now_ns() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

void sleep_until_ns(uint64_t target_ns) {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
    ts.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
}

void sleep_ms(uint32_t ms) {
    struct timespec ts{};
    ts.tv_sec = ms / 1000U;
    ts.tv_nsec = static_cast<long>(ms % 1000U) * 1000000L;
    nanosleep(&ts, nullptr);
}

bool set_realtime_priority(int priority, bool fifo_policy) {
    struct sched_param sp{};
    int policy = fifo_policy ? SCHED_FIFO : SCHED_RR;
    int min_p = sched_get_priority_min(policy);
    int max_p = sched_get_priority_max(policy);
    if (priority < min_p) priority = min_p;
    if (priority > max_p) priority = max_p;
    sp.sched_priority = priority;
    return pthread_setschedparam(pthread_self(), policy, &sp) == 0;
}

bool pin_thread_cpu(uint32_t cpu_mask) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int i = 0; i < 32; ++i) {
        if (cpu_mask & (1u << i)) CPU_SET(i, &set);
    }
    return pthread_setaffinity_np(pthread_self(), sizeof(set), &set) == 0;
}

bool drop_excess_privileges() {
    return true;
}

uint32_t current_pid() {
    return static_cast<uint32_t>(getpid());
}

double process_rss_mb() {
    std::ifstream ifs("/proc/self/status");
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            double kb = 0.0;
            if (std::sscanf(line.c_str(), "VmRSS: %lf kB", &kb) == 1) {
                return kb / 1024.0;
            }
        }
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
