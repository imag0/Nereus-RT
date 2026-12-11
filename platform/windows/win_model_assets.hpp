#pragma once

#include "nereus_rt/neural_status.hpp"

#include <string>

namespace nereus_rt::platform {

// Validates the package manifest against the two assets before enabling inference.
ipc::NeuralState verify_model_assets(const std::string& manifest, const std::string& config,
                                    const std::string& weights);
bool verified_physics_config(const std::string& manifest, const std::string& config);

}  // namespace nereus_rt::platform
