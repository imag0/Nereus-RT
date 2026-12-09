#include "nereus_rt/platform.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <algorithm>
#include <cstring>
#include <new>
#include <vector>

namespace nereus_rt::platform {
namespace {

std::string make_pipe_path(const std::string& ep) {
    return "\\\\.\\pipe\\nereus_rt_" + ipc_namespace_prefix() + ep;
}

std::string make_shm_name(const std::string& name) {
    return "Local\\nereus_rt_shm_" + ipc_namespace_prefix() + name;
}

bool write_exact(HANDLE h, const void* buf, size_t n) {
    const auto* p = static_cast<const uint8_t*>(buf);
    size_t sent = 0;
    while (sent < n) {
        DWORD w = 0;
        DWORD chunk = static_cast<DWORD>(std::min<size_t>(n - sent, 65536));
        if (!WriteFile(h, p + sent, chunk, &w, nullptr) || w == 0) return false;
        sent += w;
    }
    return true;
}

bool read_exact(HANDLE h, void* buf, size_t n, uint32_t timeout_ms) {
    auto* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    while (got < n) {
        DWORD avail = 0;
        if (!PeekNamedPipe(h, nullptr, 0, nullptr, &avail, nullptr)) {
            return false;
        }
        if (avail == 0) {
            if (monotonic_now_ns() >= deadline) return false;
            Sleep(1);
            continue;
        }
        DWORD r = 0;
        DWORD want = static_cast<DWORD>(std::min<size_t>(n - got, avail));
        if (!ReadFile(h, p + got, want, &r, nullptr) || r == 0) return false;
        got += r;
    }
    return true;
}

}  // namespace

struct IpcServer::Impl {
    std::string pipe_name;
    HANDLE listen_pipe = INVALID_HANDLE_VALUE;
    HANDLE client_pipe = INVALID_HANDLE_VALUE;
    std::vector<uint8_t> scratch;

    HANDLE create_instance() const {
        return CreateNamedPipeA(
            pipe_name.c_str(),
            PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED,
            PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT,
            PIPE_UNLIMITED_INSTANCES,
            262144,
            262144,
            100,
            nullptr
        );
    }
};

IpcServer::~IpcServer() {
    close();
}

bool IpcServer::bind(const std::string& endpoint_name) {
    close();
    impl_ = new Impl();
    impl_->pipe_name = make_pipe_path(endpoint_name);
    impl_->listen_pipe = impl_->create_instance();
    if (impl_->listen_pipe == INVALID_HANDLE_VALUE) {
        delete impl_;
        impl_ = nullptr;
        return false;
    }
    return true;
}

void IpcServer::close() {
    if (!impl_) return;
    if (impl_->client_pipe != INVALID_HANDLE_VALUE) {
        DisconnectNamedPipe(impl_->client_pipe);
        CloseHandle(impl_->client_pipe);
    }
    if (impl_->listen_pipe != INVALID_HANDLE_VALUE && impl_->listen_pipe != impl_->client_pipe) {
        CloseHandle(impl_->listen_pipe);
    }
    delete impl_;
    impl_ = nullptr;
}

bool IpcServer::receive(
    ipc::WireHeader& out_hdr,
    void* payload_buf,
    size_t max_payload,
    uint32_t timeout_ms,
    int64_t& out_reply_handle
) {
    if (!impl_) return false;
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;

    if (impl_->client_pipe == INVALID_HANDLE_VALUE) {
        OVERLAPPED ov{};
        ov.hEvent = CreateEventA(nullptr, TRUE, FALSE, nullptr);
        BOOL ok = ConnectNamedPipe(impl_->listen_pipe, &ov);
        if (!ok) {
            DWORD err = GetLastError();
            if (err == ERROR_IO_PENDING) {
                DWORD wait_res = WaitForSingleObject(ov.hEvent, timeout_ms);
                if (wait_res != WAIT_OBJECT_0) {
                    CancelIo(impl_->listen_pipe);
                    CloseHandle(ov.hEvent);
                    return false;
                }
            } else if (err != ERROR_PIPE_CONNECTED) {
                CloseHandle(ov.hEvent);
                return false;
            }
        }
        CloseHandle(ov.hEvent);
        impl_->client_pipe = impl_->listen_pipe;
    }

    uint64_t now = monotonic_now_ns();
    uint32_t rem_ms = (now < deadline) ? static_cast<uint32_t>((deadline - now) / 1000000ULL + 1) : 1;
    if (!read_exact(impl_->client_pipe, &out_hdr, sizeof(out_hdr), rem_ms)) {
        DWORD err = GetLastError();
        if (err == ERROR_BROKEN_PIPE || err == ERROR_NO_DATA) {
            DisconnectNamedPipe(impl_->client_pipe);
            CloseHandle(impl_->client_pipe);
            impl_->client_pipe = INVALID_HANDLE_VALUE;
            impl_->listen_pipe = impl_->create_instance();
        }
        return false;
    }

    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload) {
        return false;
    }
    if (out_hdr.payload_bytes > 0 && payload_buf != nullptr) {
        now = monotonic_now_ns();
        rem_ms = (now < deadline) ? static_cast<uint32_t>((deadline - now) / 1000000ULL + 1) : 1;
        if (!read_exact(impl_->client_pipe, payload_buf, out_hdr.payload_bytes, rem_ms)) {
            return false;
        }
        if (ipc::crc32_ieee(payload_buf, out_hdr.payload_bytes) != out_hdr.crc32) {
            return false;
        }
    }
    out_reply_handle = reinterpret_cast<int64_t>(impl_->client_pipe);
    return true;
}

bool IpcServer::reply(
    int64_t reply_handle,
    const ipc::WireHeader& hdr,
    const void* payload,
    size_t payload_bytes
) {
    HANDLE h = reinterpret_cast<HANDLE>(reply_handle);
    if (h == INVALID_HANDLE_VALUE) return false;
    ipc::WireHeader out = hdr;
    out.magic = ipc::kWireMagic;
    out.payload_bytes = static_cast<uint32_t>(payload_bytes);
    out.crc32 = (payload && payload_bytes > 0) ? ipc::crc32_ieee(payload, payload_bytes) : 0u;
    if (!write_exact(h, &out, sizeof(out))) return false;
    if (payload && payload_bytes > 0) {
        if (!write_exact(h, payload, payload_bytes)) return false;
    }
    return true;
}

struct IpcClient::Impl {
    HANDLE pipe = INVALID_HANDLE_VALUE;
};

IpcClient::~IpcClient() {
    disconnect();
}

bool IpcClient::connect(const std::string& endpoint_name, uint32_t timeout_ms) {
    disconnect();
    std::string pn = make_pipe_path(endpoint_name);
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    while (true) {
        HANDLE h = CreateFileA(
            pn.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            0,
            nullptr
        );
        if (h != INVALID_HANDLE_VALUE) {
            impl_ = new Impl();
            impl_->pipe = h;
            return true;
        }
        if (monotonic_now_ns() >= deadline) return false;
        WaitNamedPipeA(pn.c_str(), 10);
        Sleep(2);
    }
}

void IpcClient::disconnect() {
    if (!impl_) return;
    if (impl_->pipe != INVALID_HANDLE_VALUE) CloseHandle(impl_->pipe);
    delete impl_;
    impl_ = nullptr;
}

bool IpcClient::is_connected() const {
    return impl_ && impl_->pipe != INVALID_HANDLE_VALUE;
}

bool IpcClient::send_receive(
    ipc::MsgType type,
    uint16_t sender_id,
    uint64_t seq,
    const void* req_payload,
    size_t req_bytes,
    ipc::WireHeader& resp_hdr,
    void* resp_payload,
    size_t max_resp_bytes,
    uint32_t timeout_ms
) {
    if (!is_connected()) return false;
    ipc::WireHeader hdr;
    hdr.magic = ipc::kWireMagic;
    hdr.msg_type = static_cast<uint16_t>(type);
    hdr.sender_id = sender_id;
    hdr.payload_bytes = static_cast<uint32_t>(req_bytes);
    hdr.crc32 = (req_payload && req_bytes > 0) ? ipc::crc32_ieee(req_payload, req_bytes) : 0u;
    hdr.seq = seq;
    hdr.monotonic_ns = monotonic_now_ns();

    if (!write_exact(impl_->pipe, &hdr, sizeof(hdr))) {
        disconnect();
        return false;
    }
    if (req_payload && req_bytes > 0) {
        if (!write_exact(impl_->pipe, req_payload, req_bytes)) {
            disconnect();
            return false;
        }
    }

    if (!read_exact(impl_->pipe, &resp_hdr, sizeof(resp_hdr), timeout_ms)) {
        disconnect();
        return false;
    }
    if (resp_hdr.magic != ipc::kWireMagic || resp_hdr.payload_bytes > max_resp_bytes) {
        return false;
    }
    if (resp_hdr.payload_bytes > 0 && resp_payload != nullptr) {
        if (!read_exact(impl_->pipe, resp_payload, resp_hdr.payload_bytes, timeout_ms)) {
            disconnect();
            return false;
        }
        if (ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32) {
            return false;
        }
    }
    return true;
}

bool IpcClient::send_pulse_code(int8_t code, int32_t value) {
    ipc::WireHeader resp{};
    struct { int8_t code; int32_t value; } p{code, value};
    return send_receive(ipc::MsgType::HEARTBEAT_PULSE, 0, static_cast<uint64_t>(value), &p, sizeof(p), resp, nullptr, 0, 20);
}

struct SharedStateRegion::Impl {
    HANDLE mapping = nullptr;
    bool owner = false;
};

SharedStateRegion::~SharedStateRegion() {
    close();
}

bool SharedStateRegion::open_or_create(const std::string& name, bool create_owner) {
    close();
    std::string mname = make_shm_name(name);
    size_t sz = sizeof(ipc::SharedTelemetryState);
    HANDLE h = nullptr;
    if (create_owner) {
        h = CreateFileMappingA(
            INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE,
            0, static_cast<DWORD>(sz), mname.c_str()
        );
    } else {
        h = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, mname.c_str());
    }
    if (!h) return false;
    void* view = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, sz);
    if (!view) {
        CloseHandle(h);
        return false;
    }
    impl_ = new Impl();
    impl_->mapping = h;
    impl_->owner = create_owner;
    ptr_ = static_cast<ipc::SharedTelemetryState*>(view);
    if (create_owner) {
        new (ptr_) ipc::SharedTelemetryState{};
        ptr_->magic = ipc::kShmMagic;
        ptr_->version = 2;
    }
    return true;
}

void SharedStateRegion::close() {
    if (ptr_) {
        UnmapViewOfFile(ptr_);
        ptr_ = nullptr;
    }
    if (impl_) {
        if (impl_->mapping) CloseHandle(impl_->mapping);
        delete impl_;
        impl_ = nullptr;
    }
}

}  // namespace nereus_rt::platform
