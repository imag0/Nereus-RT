#include "nereus_rt/inference.hpp"
#include "nereus_rt/paths.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>

namespace nereus_rt {
namespace {

template <typename T>
bool read_le(std::ifstream& ifs, T& out) {
    ifs.read(reinterpret_cast<char*>(&out), sizeof(T));
    return static_cast<bool>(ifs);
}

}  // namespace

bool NrtwWeights::load_from_file(const std::string& path) {
    std::ifstream ifs(utf8_path(path), std::ios::binary);
    if (!ifs) return false;

    char magic[8]{};
    ifs.read(magic, 8);
    if (!ifs || std::memcmp(magic, "NRTW0001", 8) != 0) return false;

    uint32_t count = 0;
    if (!read_le(ifs, count) || count > 4096) return false;

    tensors_.clear();
    for (uint32_t i = 0; i < count; ++i) {
        uint16_t name_len = 0;
        if (!read_le(ifs, name_len) || name_len == 0 || name_len > 512) return false;
        std::string name(name_len, '\0');
        ifs.read(name.data(), name_len);
        if (!ifs) return false;

        StoredTensor st;
        if (!read_le(ifs, st.ndim)) return false;
        for (int d = 0; d < 4; ++d) {
            if (!read_le(ifs, st.dims[d])) return false;
        }
        uint32_t num_elems = 0;
        if (!read_le(ifs, num_elems) || num_elems > 10000000u) return false;
        st.data.resize(num_elems);
        ifs.read(reinterpret_cast<char*>(st.data.data()), static_cast<std::streamsize>(num_elems * sizeof(float)));
        if (!ifs) return false;
        tensors_.emplace(std::move(name), std::move(st));
    }
    loaded_ = true;
    return true;
}

bool NrtwWeights::has(const std::string& name) const {
    return tensors_.find(name) != tensors_.end();
}

TensorView NrtwWeights::get(const std::string& name) const {
    auto it = tensors_.find(name);
    if (it == tensors_.end()) {
        throw std::runtime_error("Missing NRTW tensor: " + name);
    }
    TensorView v;
    v.data = it->second.data.data();
    v.ndim = it->second.ndim;
    for (int d = 0; d < 4; ++d) v.dims[d] = it->second.dims[d];
    v.num_elems = it->second.data.size();
    return v;
}

}  // namespace nereus_rt
