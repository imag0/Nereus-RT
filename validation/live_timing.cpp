#include "nereus_rt/platform.hpp"

#include <array>
#include <iomanip>
#include <iostream>
#include <memory>

namespace {
using namespace nereus_rt;

struct Event {
    uint32_t epoch;
    uint64_t tick, prediction, timestamp, estimator_stamp;
    double work_us;
};

void emit(char kind, const Event& event) {
    std::cout << kind << ',' << event.epoch << ',' << event.tick << ',' << event.prediction << ','
        << event.timestamp << ',' << event.estimator_stamp << ',' << event.work_us << '\n';
}

template <typename Read>
void observe(char kind, const uint64_t& lock, uint64_t& seen, Read read) {
    const uint64_t before = __atomic_load_n(&lock, __ATOMIC_ACQUIRE);
    if (before == seen || (before & 1ULL)) return;
    const Event event = read();
    __atomic_thread_fence(__ATOMIC_ACQ_REL);
    if (__atomic_load_n(&lock, __ATOMIC_ACQUIRE) != before) return;
    seen = before;
    if (event.timestamp == 0 || event.tick == 0) return;
    emit(kind, event);
}
}

int main(int argc, char** argv) {
    if (argc != 2 || platform::ipc_namespace_prefix().empty()) {
        std::cerr << "usage: NEREUS_RT_NS=validation_namespace nereus_validation_timing SECONDS\n";
        return 2;
    }
    const uint64_t seconds = std::stoull(argv[1]);
    if (seconds == 0 || seconds > 3600) return 2;
    platform::SharedStateRegion region;
    if (!region.open_or_create("state", false)) return 1;
    const auto& shared = *region.ptr();
    std::array<uint64_t, 3> seen{};
    std::cout << "event,epoch,tick,prediction_seq,mono_ns,estimator_ns,work_us\n" << std::setprecision(10);
    const uint64_t end = platform::monotonic_now_ns() + seconds * 1000000000ULL;
    while (platform::monotonic_now_ns() < end) {
        observe('T', shared.seq, seen[2], [&] {
            const auto& s = shared.latest_telemetry;
            return Event{s.reset_epoch, s.tick_seq, 0, s.monotonic_ns, 0, 0};
        });
        observe('P', shared.pred_seq, seen[0], [&] {
            const auto& s = shared.latest_predictions;
            return Event{s.reset_epoch, s.tick_seq, s.prediction_seq, s.monotonic_ns,
                         s.own_est.monotonic_ns, s.cycle_timing.last_us};
        });
        observe('C', shared.risk_seq, seen[1], [&] {
            const auto& s = shared.latest_risks;
            return Event{s.reset_epoch, s.tick_seq, s.prediction_seq, s.monotonic_ns, 0,
                         s.risk_timing.last_us};
        });
        platform::sleep_ms(2);
    }
    return 0;
}
