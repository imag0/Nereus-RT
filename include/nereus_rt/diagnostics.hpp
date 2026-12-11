#pragma once
/**
 * Low-overhead Real-Time Performance & Timing Instrumentation.
 * Uses preallocated fixed circular ring buffer to prevent heap allocations
 * or timing distortion during periodic execution loops.
 */

#include "nereus_rt/types.hpp"

#include <array>
#include <cstdint>

namespace nereus_rt {

// CPU charged to the calling thread. Zero indicates unavailable accounting.
uint64_t thread_cpu_time_ns();
// Windows exposes finer-grained cycle accounting. Other platforms return zero.
uint64_t thread_cpu_cycles();

class LatencyHistogram {
public:
    static constexpr size_t kWindowSize = 4096;

    explicit LatencyHistogram(double deadline_us = 100000.0) : deadline_us_(deadline_us) {}

    void reset(double deadline_us = 100000.0);
    void record_us(double latency_us);
    CycleTimingStats compute_stats(double cycle_period_us = 100000.0, uint64_t quantile_interval = 1) const;

private:
    double deadline_us_ = 100000.0;
    uint64_t total_count_ = 0;
    uint64_t deadline_misses_ = 0;
    double last_us_ = 0.0;
    double min_us_ = 0.0;
    double max_us_ = 0.0;
    double sum_us_ = 0.0;
    size_t head_ = 0;
    size_t filled_ = 0;
    std::array<double, kWindowSize> samples_{};
    mutable std::array<double, kWindowSize> scratch_{};
    mutable std::array<double, 4> quantiles_{};
    mutable uint64_t quantile_count_ = 0;
};

}  // namespace nereus_rt
