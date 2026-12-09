#include "nereus_rt/inference.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {

void OODKnnGate::configure(const OODGateConfig& cfg) {
    cfg_ = cfg;
    scratch_dists_.assign(cfg_.n_ref, 0.0);
}

void OODKnnGate::evaluate(
    const std::array<double, 12>& feats,
    double& gate_out,
    double& dk_out,
    bool& abstain_out
) const {
    if (cfg_.n_ref <= 1 || cfg_.ref_bank_flat.size() < cfg_.n_ref * 12) {
        gate_out = 1.0;
        dk_out = 0.0;
        abstain_out = false;
        return;
    }

    float fs[12];
    for (int c = 0; c < 12; ++c) {
        fs[c] = static_cast<float>((feats[c] - cfg_.mean[c]) / std::max(1e-6, cfg_.std[c]));
    }

    int k = std::max(1, std::min(cfg_.k_nn, static_cast<int>(cfg_.n_ref)));
    if (scratch_dists_.size() != cfg_.n_ref) {
        scratch_dists_.resize(cfg_.n_ref);
    }

    for (size_t r = 0; r < cfg_.n_ref; ++r) {
        const float* row = &cfg_.ref_bank_flat[r * 12];
        double s2 = 0.0;
        for (int c = 0; c < 12; ++c) {
            double d = static_cast<double>(fs[c]) - static_cast<double>(row[c]);
            s2 += d * d;
        }
        scratch_dists_[r] = std::sqrt(s2);
    }

    std::nth_element(scratch_dists_.begin(), scratch_dists_.begin() + (k - 1), scratch_dists_.end());
    dk_out = scratch_dists_[k - 1];
    double g = sigmoid_val((cfg_.d0 - dk_out) / std::max(cfg_.temp, 1e-4));
    if (cfg_.min_gate > 0.0) {
        g = cfg_.min_gate + (1.0 - cfg_.min_gate) * g;
    }
    gate_out = g;
    abstain_out = (dk_out > cfg_.abstain_d);
}

}  // namespace nereus_rt
