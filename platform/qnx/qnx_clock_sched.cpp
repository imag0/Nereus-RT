#include "nereus_rt/platform.hpp"

#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/slog2.h>
#include <sys/stat.h>
#include <sys/syspage.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <string>

namespace nereus_rt::platform {
namespace {

slog2_buffer_t g_slog_buf = nullptr;

slog2_buffer_t ensure_slog_buffer() {
    if (g_slog_buf) return g_slog_buf;
    slog2_buffer_set_config_t cfg{};
    cfg.buffer_set_name = "nereus_rt";
    cfg.num_buffers = 1;
    cfg.verbosity_level = SLOG2_INFO;
    cfg.buffer_config[0].buffer_name = "runtime";
    cfg.buffer_config[0].num_pages = 4;
    slog2_register(&cfg, &g_slog_buf, 0);
    return g_slog_buf;
}

}  // namespace

const char* runtime_platform_name() {
    return "qnx_nto_8.0_x86_64";
}

bool is_genuine_qnx() {
    return true;
}

uint64_t monotonic_now_ns() {
    uint64_t t = 0;
    ClockTime(CLOCK_MONOTONIC, nullptr, &t);
    return t;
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
    if (cpu_mask == 0) return false;
    unsigned rmask = cpu_mask;
    return ThreadCtl(_NTO_TCTL_RUNMASK, reinterpret_cast<void*>(static_cast<uintptr_t>(rmask))) == 0;
}

bool drop_excess_privileges() {
    // POSIX shared memory uses an fd-backed mapping. Physical memory access
    // is unnecessary here. Other inherited abilities are outside this policy.
    int rc = procmgr_ability(
        0,
        PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PRIORITY,
        PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PUBLIC_CHANNEL,
        PROCMGR_ADN_ROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AOP_INHERIT_YES | PROCMGR_AID_MEM_PHYS,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PRIORITY,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PUBLIC_CHANNEL,
        PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AOP_INHERIT_YES | PROCMGR_AID_MEM_PHYS,
        PROCMGR_AID_EOL
    );
    return rc == EOK;
}

uint32_t current_pid() {
    return static_cast<uint32_t>(getpid());
}

double process_rss_mb() {
    struct stat st{};
    if (::stat("/proc/self/as", &st) == 0 && st.st_size > 0) {
        return static_cast<double>(st.st_size) / (1024.0 * 1024.0);
    }
    return 0.0;
}

void log_rt_event(const char* component, int severity, const char* msg) {
    slog2_buffer_t buf = ensure_slog_buffer();
    uint8_t qnx_sev = (severity >= 2) ? SLOG2_ERROR : ((severity == 1) ? SLOG2_WARNING : SLOG2_INFO);
    if (buf) {
        slog2f(buf, 0, qnx_sev, "[%s] %s", component ? component : "NEREUS_RT", msg ? msg : "");
    } else {
        std::fprintf(stderr, "[%s] %s\n", component ? component : "NEREUS_RT", msg ? msg : "");
    }
}

}  // namespace nereus_rt::platform
