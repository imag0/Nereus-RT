#include "nereus_rt/diagnostics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {

void LatencyHistogram::reset(double deadline_us) {
    deadline_us_ = deadline_us;
    total_count_ = 0;
    deadline_misses_ = 0;
    last_us_ = 0.0;
    min_us_ = 0.0;
    max_us_ = 0.0;
    sum_us_ = 0.0;
    head_ = 0;
    filled_ = 0;
    quantile_count_ = 0;
}

void LatencyHistogram::record_us(double latency_us) {
    if (total_count_ == 0) {
        min_us_ = latency_us;
        max_us_ = latency_us;
    } else {
        if (latency_us < min_us_) min_us_ = latency_us;
        if (latency_us > max_us_) max_us_ = latency_us;
    }
    last_us_ = latency_us;
    sum_us_ += latency_us;
    ++total_count_;
    if (latency_us > deadline_us_) ++deadline_misses_;

    samples_[head_] = latency_us;
    head_ = (head_ + 1) % kWindowSize;
    if (filled_ < kWindowSize) ++filled_;
}

CycleTimingStats LatencyHistogram::compute_stats(double cycle_period_us, uint64_t quantile_interval) const {
    CycleTimingStats st;
    st.cycle_count = total_count_;
    st.deadline_misses = deadline_misses_;
    st.last_us = last_us_;
    st.min_us = min_us_;
    st.max_us = max_us_;
    if (total_count_ == 0 || filled_ == 0) return st;

    st.mean_us = sum_us_ / static_cast<double>(total_count_);
    st.cpu_budget_used_pct = (st.mean_us / std::max(1.0, cycle_period_us)) * 100.0;

    if (quantile_count_ == 0 || total_count_ - quantile_count_ >= quantile_interval) {
        std::copy_n(samples_.begin(), filled_, scratch_.begin());
        std::sort(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(filled_));
        const auto q_at = [&](double q) {
            double idx = q * static_cast<double>(filled_ - 1);
            size_t lo = static_cast<size_t>(idx);
            size_t hi = std::min(filled_ - 1, lo + 1);
            double frac = idx - static_cast<double>(lo);
            return scratch_[lo] * (1.0 - frac) + scratch_[hi] * frac;
        };
        quantiles_ = {q_at(0.50), q_at(0.95), q_at(0.99), q_at(0.999)};
        quantile_count_ = total_count_;
    }

    st.median_us = quantiles_[0];
    st.p95_us = quantiles_[1];
    st.p99_us = quantiles_[2];
    st.p999_us = quantiles_[3];

    // Scheduling jitter: P99 - P50 spread
    st.jitter_us = std::max(0.0, st.p99_us - st.median_us);
    return st;
}

}  // namespace nereus_rt
