#include "nereus_rt/ipc.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt::ipc {

bool valid_neural_reply(const WireHeader& header, const NeuralInferResponse& response, uint64_t expected_seq) {
    if (header.msg_type != static_cast<uint16_t>(MsgType::NEURAL_INFER_RESP) ||
        header.seq != expected_seq || header.payload_bytes != sizeof(response) ||
        response.seq != expected_seq || response.ok != 1 ||
        !(response.ood_gate >= 0.0 && response.ood_gate <= 1.0) ||
        !std::isfinite(response.ood_dk)) return false;
    const auto finite = [](const auto& values) {
        return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
    };
    return finite(response.a5_relax_traj) && finite(response.a5_traj) &&
        finite(response.b3_weights) && finite(response.het_cov) &&
        (!response.e4_op_used || finite(response.e4_op_traj)) &&
        (!response.c4_used || finite(response.c4_fc4));
}

uint32_t crc32_ieee(const void* data, size_t len) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = (crc & 1u) ? 0xEDB88320u : 0u;
            crc = (crc >> 1) ^ mask;
        }
    }
    return ~crc;
}

}  // namespace nereus_rt::ipc
