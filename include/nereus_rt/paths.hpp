#pragma once

#include <filesystem>
#include <string>

namespace nereus_rt {

inline std::filesystem::path utf8_path(const std::string& path) {
#ifdef _WIN32
    return std::filesystem::path(std::u8string(path.begin(), path.end()));
#else
    return std::filesystem::path(path);
#endif
}

inline std::string path_utf8(const std::filesystem::path& path) {
#ifdef _WIN32
    const auto text = path.u8string();
    return {text.begin(), text.end()};
#else
    return path.string();
#endif
}

}  // namespace nereus_rt
