#pragma once

#include <cstdint>

namespace nereus_rt::ipc {

inline constexpr uint64_t kNeuralRpcMaxNs = 28'000'000;

enum class NeuralState : uint32_t {
    STARTING, EXITED, SPAWN_FAILED, READY_SINGLE, READY_ENSEMBLE,
    MANIFEST_INVALID, CONFIG_INVALID, WEIGHTS_INVALID, MODEL_INIT_FAILED, BIND_FAILED
};

inline bool neural_ready(NeuralState state) {
    return state == NeuralState::READY_SINGLE || state == NeuralState::READY_ENSEMBLE;
}

constexpr uint64_t neural_state_word(uint32_t pid, NeuralState state) {
    return (uint64_t{pid} << 32) | static_cast<uint32_t>(state);
}

struct NeuralServiceStatus {
    uint32_t pid = 0;
    NeuralState state = NeuralState::STARTING;
};

inline NeuralServiceStatus neural_service_status(const uint64_t& process, const uint64_t& model) {
    const uint64_t owner = __atomic_load_n(&process, __ATOMIC_ACQUIRE);
    const auto pid = static_cast<uint32_t>(owner >> 32);
    const uint64_t initialized = __atomic_load_n(&model, __ATOMIC_ACQUIRE);
    return {pid, pid != 0 && pid == (initialized >> 32)
        ? static_cast<NeuralState>(static_cast<uint32_t>(initialized))
        : static_cast<NeuralState>(static_cast<uint32_t>(owner))};
}

enum class NeuralReason : uint64_t {
    NONE, STARTING, PROCESS_EXITED, PROCESS_LAUNCH_FAILED, MODEL_LOAD_FAILED,
    IPC_CONNECT_FAILED, IPC_DISCONNECTED, INFERENCE_TIMEOUT, RESPONSE_INVALID,
    COMPUTE_BUDGET_EXCEEDED, INPUT_EXPIRED, FAULT_INJECTED, AWAITING_INPUT
};

enum class NeuralMode : uint64_t { NO_PREDICTION, PHYSICS, SINGLE, ENSEMBLE };

inline const char* neural_reason_name(NeuralReason reason) {
    switch (reason) {
        case NeuralReason::STARTING: return "NEURAL_SERVICE_STARTING";
        case NeuralReason::PROCESS_EXITED: return "NEURAL_PROCESS_EXITED";
        case NeuralReason::PROCESS_LAUNCH_FAILED: return "NEURAL_PROCESS_LAUNCH_FAILED";
        case NeuralReason::MODEL_LOAD_FAILED: return "NEURAL_MODEL_LOAD_FAILED";
        case NeuralReason::IPC_CONNECT_FAILED: return "NEURAL_IPC_CONNECT_FAILED";
        case NeuralReason::IPC_DISCONNECTED: return "NEURAL_IPC_DISCONNECTED";
        case NeuralReason::INFERENCE_TIMEOUT: return "NEURAL_INFERENCE_TIMEOUT";
        case NeuralReason::RESPONSE_INVALID: return "NEURAL_RESPONSE_INVALID";
        case NeuralReason::COMPUTE_BUDGET_EXCEEDED: return "NEURAL_COMPUTE_BUDGET_EXCEEDED";
        case NeuralReason::INPUT_EXPIRED: return "NEURAL_INPUT_EXPIRED";
        case NeuralReason::FAULT_INJECTED: return "NEURAL_FAULT_INJECTED";
        case NeuralReason::AWAITING_INPUT: return "NEURAL_AWAITING_INPUT";
        default: return "NONE";
    }
}

inline const char* neural_mode_name(NeuralMode mode) {
    switch (mode) {
        case NeuralMode::PHYSICS: return "PHYSICS";
        case NeuralMode::SINGLE: return "SINGLE_SEED";
        case NeuralMode::ENSEMBLE: return "THREE_SEED";
        default: return "NO_PREDICTION";
    }
}

inline const char* neural_state_name(NeuralState state) {
    switch (state) {
        case NeuralState::EXITED: return "PROCESS_EXITED";
        case NeuralState::SPAWN_FAILED: return "PROCESS_LAUNCH_FAILED";
        case NeuralState::READY_SINGLE: return "READY_SINGLE_SEED";
        case NeuralState::READY_ENSEMBLE: return "READY_THREE_SEED";
        case NeuralState::MANIFEST_INVALID: return "MODEL_MANIFEST_INVALID";
        case NeuralState::CONFIG_INVALID: return "MODEL_CONFIG_MISSING_OR_INVALID";
        case NeuralState::WEIGHTS_INVALID: return "MODEL_WEIGHTS_MISSING_OR_INVALID";
        case NeuralState::MODEL_INIT_FAILED: return "MODEL_INITIALIZATION_FAILED";
        case NeuralState::BIND_FAILED: return "IPC_BIND_FAILED";
        default: return "STARTING";
    }
}

struct NeuralMetrics {
    NeuralReason reason = NeuralReason::AWAITING_INPUT;
    NeuralMode mode = NeuralMode::NO_PREDICTION;
    NeuralMode last_request_mode = NeuralMode::NO_PREDICTION;
    uint64_t budget_us = 0;
    uint64_t ipc_timeouts = 0;
    uint64_t failed_requests = 0;
    uint64_t reconnections = 0;
    uint64_t budget_skips = 0;
    uint64_t invalid_responses = 0;
    uint64_t ensemble_cycles = 0;
    uint64_t single_cycles = 0;
    uint64_t physics_cycles = 0;
    uint64_t last_success_ns = 0;
    uint64_t last_success_seq = 0;
};

struct NeuralServiceTiming {
    uint64_t pid = 0;
    uint64_t samples = 0;
    double p50_us = 0.0;
    double p95_us = 0.0;
    double p99_us = 0.0;
};

}  // namespace nereus_rt::ipc
