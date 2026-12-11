#pragma once

#include "nereus_rt/platform.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {

// Synchronous, one window per cycle. A smaller request or a skipped request
// leaves capacity for own-ship fallback and publication to collision assessment.
class WindowsNeuralCycle {
public:
    ipc::NeuralMetrics metrics;

    void begin_cycle() {
        metrics.reason = ipc::NeuralReason::AWAITING_INPUT;
        metrics.mode = ipc::NeuralMode::NO_PREDICTION;
        metrics.budget_us = 0;
    }

    bool infer(const ipc::SharedTelemetryState& shared, const NeuralInputWindow& window,
               uint32_t epoch, uint64_t estimator_ns, uint64_t telemetry_ns,
               uint64_t seq, uint64_t next_tick_ns, bool fault, bool stress,
               ipc::NeuralInferRequest& req, ipc::NeuralInferResponse& resp) {
        using enum ipc::NeuralReason;
        const auto service = ipc::neural_service_status(shared.neural_process, shared.neural_model);
        if (service.pid != pid_) {
            client_.disconnect();
            pid_ = service.pid;
            policy_ = Policy{};
            metrics.failed_requests = 0;
        }
        if (fault) return unavailable(FAULT_INJECTED);
        switch (service.state) {
            case ipc::NeuralState::READY_SINGLE:
            case ipc::NeuralState::READY_ENSEMBLE: break;
            case ipc::NeuralState::STARTING: return unavailable(STARTING);
            case ipc::NeuralState::EXITED: return unavailable(PROCESS_EXITED);
            case ipc::NeuralState::SPAWN_FAILED: return unavailable(PROCESS_LAUNCH_FAILED);
            case ipc::NeuralState::BIND_FAILED: return unavailable(IPC_CONNECT_FAILED);
            default: return unavailable(MODEL_LOAD_FAILED);
        }

        const auto now = platform::monotonic_now_ns();
        constexpr uint64_t publication_reserve_ns = 30'000'000;
        const uint64_t cycle_budget = next_tick_ns > now + publication_reserve_ns
            ? next_tick_ns - now - publication_reserve_ns : 0;
        const uint64_t deadline = now + std::min(cycle_budget, ipc::kNeuralRpcMaxNs);
        metrics.budget_us = (deadline - now) / 1000;
        const bool supports_ensemble = service.state == ipc::NeuralState::READY_ENSEMBLE;
        if (metrics.budget_us < 6'000 || seq < policy_.skip_until) return budget_skip();
        if (stress || (policy_.ensemble_us > 0 && policy_.ensemble_us + 3'000 > metrics.budget_us)) {
            policy_.hold_single(seq);
        }
        const bool ensemble = supports_ensemble && !stress &&
            (!policy_.single_preferred ||
             (seq >= policy_.probe_after && policy_.single_successes >= 20 && metrics.budget_us >= 25'000));

        if (!client_.is_connected()) {
            // Readiness has already been published. A single pipe-open attempt
            // avoids spending a separate timeout waiting for the worker here.
            if (!client_.connect("neural_svc", 0)) return failed(IPC_CONNECT_FAILED);
            if (connected_before_) ++metrics.reconnections;
            connected_before_ = true;
        }

        req.seq = seq;
        req.deadline_ns = deadline;
        req.fast_single_seed = ensemble ? 0 : 1;
        req.window = window;
        const auto send_start = platform::monotonic_now_ns();
        if (send_start + 1'000'000 > deadline) return budget_skip();
        const auto timeout_ms = static_cast<uint32_t>((deadline - send_start) / 1'000'000);
        metrics.last_request_mode = ensemble ? ipc::NeuralMode::ENSEMBLE : ipc::NeuralMode::SINGLE;
        ipc::WireHeader header{};
        const bool got_reply = client_.send_receive(ipc::MsgType::NEURAL_INFER_REQ,
            static_cast<uint16_t>(ipc::ServiceId::PREDICTOR), seq, &req, sizeof(req),
            header, &resp, sizeof(resp), timeout_ms);
        const auto finish = platform::monotonic_now_ns();
        if (!got_reply || finish >= deadline) {
            const bool timed_out = finish >= deadline || client_.last_result() == platform::IpcResult::TIMEOUT;
            if (timed_out) {
                ++metrics.ipc_timeouts;
                if (ensemble) policy_.hold_single(seq);
                else if (++policy_.single_timeouts >= 2) policy_.skip_until = seq + 6;
                return failed(INFERENCE_TIMEOUT);
            }
            if (client_.last_result() == platform::IpcResult::INVALID_FRAME) return invalid_reply();
            return failed(IPC_DISCONNECTED);
        }
        if (!ipc::valid_neural_reply(header, resp, seq) ||
            header.sender_id != static_cast<uint16_t>(ipc::ServiceId::NEURAL) ||
            resp.ens3_used != static_cast<uint8_t>(ensemble) || resp.c4_used != 1 ||
            resp.ood_abstain > 1 || resp.e4_op_used > 1 ||
            !std::isfinite(resp.infer_us) || resp.infer_us < 0 ||
            !valid_intent(resp.steering_intent)) return invalid_reply();
        const auto checked_at = platform::monotonic_now_ns();
        if (checked_at >= deadline) {
            // CRC may have fit while higher-level validation did not.
            return budget_skip();
        }
        const auto current = ipc::neural_service_status(shared.neural_process, shared.neural_model);
        if (current.pid != service.pid || !ipc::neural_ready(current.state)) return failed(IPC_DISCONNECTED);
        if (shared.fault_ctrl.reset_epoch != epoch ||
            !live_timestamp_is_fresh(estimator_ns, checked_at) ||
            !live_timestamp_is_fresh(telemetry_ns, checked_at)) return failed(INPUT_EXPIRED);

        const double rpc_us = static_cast<double>(checked_at - now) / 1000.0;
        policy_.success(ensemble, rpc_us, metrics.budget_us, seq);
        metrics.failed_requests = 0;
        metrics.reason = NONE;
        return true;
    }

    void report_prediction(const VesselPredictionResult& prediction,
                           const ipc::NeuralInferResponse& response, uint64_t now) {
        if (!prediction.valid) return;
        if (prediction.tier_used == PredictionTier::TIER4_HYBRID_PH_V3) {
            metrics.mode = response.ens3_used ? ipc::NeuralMode::ENSEMBLE : ipc::NeuralMode::SINGLE;
            if (response.ens3_used) ++metrics.ensemble_cycles;
            else ++metrics.single_cycles;
            metrics.last_success_ns = now;
            metrics.last_success_seq = prediction.prediction_seq;
        } else if (prediction.tier_used == PredictionTier::TIER3_CALIBRATED_PHYSICS) {
            metrics.mode = ipc::NeuralMode::PHYSICS;
            ++metrics.physics_cycles;
        }
    }

private:
    struct Policy {
        bool single_preferred = false;
        uint64_t probe_after = 0;
        uint64_t skip_until = 0;
        unsigned single_successes = 0;
        unsigned single_timeouts = 0;
        unsigned slow_ensemble = 0;
        double ensemble_us = 0.0;

        void hold_single(uint64_t seq) {
            single_preferred = true;
            probe_after = seq + 50;
            single_successes = 0;
            slow_ensemble = 0;
            ensemble_us = 0.0;
        }

        void success(bool ensemble, double rpc_us, uint64_t budget_us, uint64_t seq) {
            if (ensemble) {
                ensemble_us = ensemble_us == 0 ? rpc_us : 0.8 * ensemble_us + 0.2 * rpc_us;
                if (rpc_us <= 0.75 * budget_us) {
                    single_preferred = false;
                    slow_ensemble = 0;
                } else if (single_preferred || ++slow_ensemble >= 3) {
                    hold_single(seq);
                }
            } else {
                single_timeouts = 0;
                single_successes = rpc_us <= 0.65 * budget_us
                    ? std::min(single_successes + 1, 20u) : 0;
            }
        }
    };

    static bool valid_intent(const C4EventIntent& intent) {
        return intent.valid <= 1 && std::isfinite(intent.onset_prob) &&
            std::isfinite(intent.time_to_onset_s) && std::isfinite(intent.magnitude_rad) &&
            std::isfinite(intent.duration_frac) && std::isfinite(intent.dir_port_prob) &&
            std::isfinite(intent.dir_steady_prob) && std::isfinite(intent.dir_stbd_prob);
    }

    bool unavailable(ipc::NeuralReason reason) {
        metrics.reason = reason;
        return false;
    }

    bool budget_skip() {
        ++metrics.budget_skips;
        return unavailable(ipc::NeuralReason::COMPUTE_BUDGET_EXCEEDED);
    }

    bool failed(ipc::NeuralReason reason) {
        client_.disconnect();
        policy_.single_successes = 0;
        ++metrics.failed_requests;
        return unavailable(reason);
    }

    bool invalid_reply() {
        ++metrics.invalid_responses;
        return failed(ipc::NeuralReason::RESPONSE_INVALID);
    }

    platform::IpcClient client_;
    Policy policy_;
    uint32_t pid_ = 0;
    bool connected_before_ = false;
};

}  // namespace nereus_rt
