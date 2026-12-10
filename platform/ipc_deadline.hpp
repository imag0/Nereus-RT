#pragma once

#include "nereus_rt/platform.hpp"

#include <algorithm>
#include <limits>

namespace nereus_rt::platform {

inline uint64_t ipc_deadline_ns(uint32_t timeout_ms) {
    return monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1'000'000;
}

inline int ipc_remaining_ms(uint64_t deadline) {
    const uint64_t now = monotonic_now_ns();
    if (now >= deadline) return 0;
    return static_cast<int>(std::min<uint64_t>((deadline - now + 999'999) / 1'000'000,
        std::numeric_limits<int>::max()));
}

}  // namespace nereus_rt::platform
