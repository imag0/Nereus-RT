#include "win_model_assets.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/paths.hpp"

#include <windows.h>
#include <bcrypt.h>

#include <array>
#include <fstream>
#include <optional>

namespace nereus_rt::platform {
namespace {

bool valid_sha256(const std::string& hex) {
    return hex.size() == 64 && hex.find_first_not_of("0123456789abcdef") == std::string::npos;
}

bool matches_sha256(const std::string& path, const std::string& expected) {
    constexpr std::streamoff max_model_size = 64 * 1024 * 1024;
    std::ifstream input(utf8_path(path), std::ios::binary | std::ios::ate);
    const auto size = input.tellg();
    if (size <= 0 || size > max_model_size) return false;
    input.seekg(0);

    BCRYPT_ALG_HANDLE algorithm{};
    if (BCryptOpenAlgorithmProvider(&algorithm, BCRYPT_SHA256_ALGORITHM, nullptr, 0) < 0) return false;
    BCRYPT_HASH_HANDLE hash{};
    auto result = BCryptCreateHash(algorithm, &hash, nullptr, 0, nullptr, 0, 0);
    std::array<uint8_t, 32768> buffer{};
    if (result >= 0) {
        while (input.read(reinterpret_cast<char*>(buffer.data()), buffer.size()) || input.gcount() > 0) {
            result = BCryptHashData(hash, buffer.data(), static_cast<ULONG>(input.gcount()), 0);
            if (result < 0) break;
        }
    }
    std::array<uint8_t, 32> digest{};
    if (result >= 0 && input.eof() && !input.bad()) {
        result = BCryptFinishHash(hash, digest.data(), static_cast<ULONG>(digest.size()), 0);
    } else {
        result = -1;
    }
    if (hash) BCryptDestroyHash(hash);
    BCryptCloseAlgorithmProvider(algorithm, 0);
    if (result < 0) return false;
    constexpr char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < digest.size(); ++i) {
        if (expected[i * 2] != digits[digest[i] >> 4] || expected[i * 2 + 1] != digits[digest[i] & 15])
            return false;
    }
    return true;
}

struct AssetDigests {
    std::string config;
    std::string weights;
};

std::optional<AssetDigests> read_manifest(const std::string& manifest) {
    std::ifstream input(utf8_path(manifest), std::ios::binary | std::ios::ate);
    const auto size = input.tellg();
    if (size <= 0 || size > 65536) return std::nullopt;
    input.seekg(0);
    std::string text(static_cast<size_t>(size), '\0');
    if (!input.read(text.data(), size)) return std::nullopt;
    json::Value document;
    try { document = json::parse(text); }
    catch (const std::exception&) { return std::nullopt; }
    const auto& config_sha = document.get("config_sha256").as_string();
    const auto& weights_sha = document.get("bundle_sha256").as_string();
    if (!valid_sha256(config_sha) || !valid_sha256(weights_sha)) return std::nullopt;
    return AssetDigests{config_sha, weights_sha};
}

}  // namespace

ipc::NeuralState verify_model_assets(const std::string& manifest, const std::string& config,
                                    const std::string& weights) {
    using ipc::NeuralState;
    const auto digests = read_manifest(manifest);
    if (!digests) return NeuralState::MANIFEST_INVALID;
    if (!matches_sha256(config, digests->config)) return NeuralState::CONFIG_INVALID;
    if (!matches_sha256(weights, digests->weights)) return NeuralState::WEIGHTS_INVALID;
    return NeuralState::STARTING;
}

bool verified_physics_config(const std::string& manifest, const std::string& config) {
    const auto digests = read_manifest(manifest);
    return digests && matches_sha256(config, digests->config);
}

}  // namespace nereus_rt::platform
