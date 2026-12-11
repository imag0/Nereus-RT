#include "../ipc_deadline.hpp"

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

template <typename Start>
bool pipe_operation(HANDLE pipe, uint64_t deadline, DWORD& transferred, Start start, bool accept_existing = false) {
    transferred = 0;
    if (ipc_remaining_ms(deadline) == 0) {
        SetLastError(ERROR_TIMEOUT);
        return false;
    }
    OVERLAPPED operation{};
    operation.hEvent = CreateEventA(nullptr, TRUE, FALSE, nullptr);
    if (!operation.hEvent) return false;

    const bool immediate = start(operation);
    DWORD error = immediate ? ERROR_SUCCESS : GetLastError();
    if (immediate) {
        if (!GetOverlappedResult(pipe, &operation, &transferred, FALSE)) error = GetLastError();
    } else if (error == ERROR_PIPE_CONNECTED && accept_existing) {
        error = ERROR_SUCCESS;
    } else if (error == ERROR_IO_PENDING) {
        const DWORD wait = WaitForSingleObject(operation.hEvent, static_cast<DWORD>(ipc_remaining_ms(deadline)));
        if (wait == WAIT_OBJECT_0) {
            error = GetOverlappedResult(pipe, &operation, &transferred, FALSE) ? ERROR_SUCCESS : GetLastError();
        } else {
            error = wait == WAIT_TIMEOUT ? ERROR_TIMEOUT : GetLastError();
            CancelIoEx(pipe, &operation);
            // Cancellation is asynchronous. Keep the event, OVERLAPPED and buffer
            // alive until the local pipe operation has completed or been canceled.
            GetOverlappedResult(pipe, &operation, &transferred, TRUE);
        }
    }
    CloseHandle(operation.hEvent);
    if (error == ERROR_SUCCESS && monotonic_now_ns() >= deadline) error = ERROR_TIMEOUT;
    SetLastError(error);
    return error == ERROR_SUCCESS;
}

bool write_exact(HANDLE pipe, const void* buffer, size_t size, uint64_t deadline) {
    const auto* bytes = static_cast<const uint8_t*>(buffer);
    size_t sent = 0;
    while (sent < size) {
        DWORD transferred;
        const auto chunk = static_cast<DWORD>(std::min<size_t>(size - sent, 65536));
        if (!pipe_operation(pipe, deadline, transferred, [&](OVERLAPPED& operation) {
                return WriteFile(pipe, bytes + sent, chunk, nullptr, &operation) != FALSE;
            })) return false;
        if (transferred == 0) {
            SetLastError(ERROR_BROKEN_PIPE);
            return false;
        }
        sent += transferred;
    }
    return true;
}

bool read_exact(HANDLE pipe, void* buffer, size_t size, uint64_t deadline, size_t* received = nullptr) {
    auto* bytes = static_cast<uint8_t*>(buffer);
    size_t have = 0;
    while (have < size) {
        DWORD transferred;
        const auto chunk = static_cast<DWORD>(std::min<size_t>(size - have, 65536));
        const bool ok = pipe_operation(pipe, deadline, transferred, [&](OVERLAPPED& operation) {
            return ReadFile(pipe, bytes + have, chunk, nullptr, &operation) != FALSE;
        });
        have += transferred;
        if (received) *received = have;
        if (!ok) return false;
        if (transferred == 0) {
            SetLastError(ERROR_BROKEN_PIPE);
            return false;
        }
    }
    return true;
}

}  // namespace

struct IpcServer::Impl {
    std::string pipe_name;
    HANDLE listen_pipe = INVALID_HANDLE_VALUE;
    HANDLE client_pipe = INVALID_HANDLE_VALUE;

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
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    if (impl_->client_pipe == INVALID_HANDLE_VALUE) {
        DWORD transferred;
        if (!pipe_operation(impl_->listen_pipe, deadline, transferred, [&](OVERLAPPED& operation) {
                return ConnectNamedPipe(impl_->listen_pipe, &operation) != FALSE;
            }, true)) {
            // A client may connect as the overlapped accept is cancelled. Leave
            // a timed-out listener intact so the next receive can accept it.
            if (GetLastError() != ERROR_TIMEOUT) DisconnectNamedPipe(impl_->listen_pipe);
            return false;
        }
        impl_->client_pipe = impl_->listen_pipe;
    }
    const auto discard = [&] {
        DisconnectNamedPipe(impl_->client_pipe);
        impl_->client_pipe = INVALID_HANDLE_VALUE;
        return false;
    };
    size_t header_bytes = 0;
    if (!read_exact(impl_->client_pipe, &out_hdr, sizeof(out_hdr), deadline, &header_bytes)) {
        if (header_bytes == 0 && GetLastError() == ERROR_TIMEOUT) return false;
        return discard();
    }
    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload ||
        (out_hdr.payload_bytes && !payload_buf)) return discard();
    if (out_hdr.payload_bytes != 0 &&
        (!read_exact(impl_->client_pipe, payload_buf, out_hdr.payload_bytes, deadline) ||
         ipc::crc32_ieee(payload_buf, out_hdr.payload_bytes) != out_hdr.crc32)) return discard();
    out_reply_handle = reinterpret_cast<int64_t>(impl_->client_pipe);
    return true;
}

bool IpcServer::reply(
    int64_t reply_handle,
    const ipc::WireHeader& hdr,
    const void* payload,
    size_t payload_bytes
) {
    return reply_before(reply_handle, hdr, payload, payload_bytes, ipc_deadline_ns(50));
}

bool IpcServer::reply_before(
    int64_t reply_handle,
    const ipc::WireHeader& hdr,
    const void* payload,
    size_t payload_bytes,
    uint64_t deadline
) {
    HANDLE h = reinterpret_cast<HANDLE>(reply_handle);
    if (!impl_ || h == INVALID_HANDLE_VALUE || h != impl_->client_pipe ||
        payload_bytes > UINT32_MAX || (payload_bytes && !payload)) return false;
    ipc::WireHeader out = hdr;
    out.magic = ipc::kWireMagic;
    out.payload_bytes = static_cast<uint32_t>(payload_bytes);
    out.crc32 = (payload && payload_bytes > 0) ? ipc::crc32_ieee(payload, payload_bytes) : 0u;
    if (write_exact(h, &out, sizeof(out), deadline) &&
        (!payload_bytes || write_exact(h, payload, payload_bytes, deadline))) return true;
    DisconnectNamedPipe(impl_->client_pipe);
    impl_->client_pipe = INVALID_HANDLE_VALUE;
    return false;
}

struct IpcClient::Impl {
    HANDLE pipe = INVALID_HANDLE_VALUE;
};

IpcClient::~IpcClient() {
    disconnect();
}

bool IpcClient::connect(const std::string& endpoint_name, uint32_t timeout_ms) {
    disconnect();
    last_result_ = IpcResult::DISCONNECTED;
    std::string pn = make_pipe_path(endpoint_name);
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    while (true) {
        HANDLE h = CreateFileA(
            pn.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            FILE_FLAG_OVERLAPPED,
            nullptr
        );
        if (h != INVALID_HANDLE_VALUE) {
            impl_ = new Impl();
            impl_->pipe = h;
            return true;
        }
        const int remaining = ipc_remaining_ms(deadline);
        if (remaining == 0) return false;
        if (GetLastError() == ERROR_PIPE_BUSY) WaitNamedPipeA(pn.c_str(), std::min(remaining, 10));
        else Sleep(std::min(remaining, 2));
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
    resp_hdr = ipc::WireHeader{};
    last_result_ = IpcResult::DISCONNECTED;
    if (!is_connected()) return false;
    const auto fail = [&](IpcResult result) {
        last_result_ = result;
        disconnect();
        return false;
    };
    if (req_bytes > UINT32_MAX || (req_bytes && !req_payload)) return fail(IpcResult::INVALID_FRAME);
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    ipc::WireHeader hdr;
    hdr.magic = ipc::kWireMagic;
    hdr.msg_type = static_cast<uint16_t>(type);
    hdr.sender_id = sender_id;
    hdr.payload_bytes = static_cast<uint32_t>(req_bytes);
    hdr.crc32 = (req_payload && req_bytes > 0) ? ipc::crc32_ieee(req_payload, req_bytes) : 0u;
    hdr.seq = seq;
    hdr.monotonic_ns = monotonic_now_ns();

    const auto io_failure = [&] {
        const DWORD error = GetLastError();
        return fail(error == ERROR_TIMEOUT || monotonic_now_ns() >= deadline
            ? IpcResult::TIMEOUT : IpcResult::DISCONNECTED);
    };
    if (!write_exact(impl_->pipe, &hdr, sizeof(hdr), deadline) ||
        (req_bytes && !write_exact(impl_->pipe, req_payload, req_bytes, deadline)) ||
        !read_exact(impl_->pipe, &resp_hdr, sizeof(resp_hdr), deadline)) return io_failure();
    if (resp_hdr.magic != ipc::kWireMagic || resp_hdr.seq != seq || resp_hdr.payload_bytes > max_resp_bytes ||
        (resp_hdr.payload_bytes && !resp_payload)) return fail(IpcResult::INVALID_FRAME);
    if (resp_hdr.payload_bytes) {
        if (!read_exact(impl_->pipe, resp_payload, resp_hdr.payload_bytes, deadline)) return io_failure();
        if (ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32) {
            return fail(IpcResult::INVALID_FRAME);
        }
    }
    if (monotonic_now_ns() >= deadline) return fail(IpcResult::TIMEOUT);
    last_result_ = IpcResult::OK;
    return true;
}

bool IpcClient::send_pulse_code(int8_t code, int32_t value) {
    ipc::WireHeader resp{};
    struct { int8_t code; int32_t value; } p{code, value};
    return send_receive(ipc::MsgType::HEARTBEAT_PULSE, 0, static_cast<uint64_t>(value), &p, sizeof(p), resp, nullptr, 0, 20);
}

struct SharedStateRegion::Impl {
    HANDLE mapping = nullptr;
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
        if (h && GetLastError() == ERROR_ALREADY_EXISTS) {
            CloseHandle(h);
            return false;
        }
    } else {
        h = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, mname.c_str());
    }
    if (!h) return false;
    void* view = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, sz);
    if (!view) {
        CloseHandle(h);
        return false;
    }
    auto* region = static_cast<ipc::SharedTelemetryState*>(view);
    if (create_owner) {
        new (region) ipc::SharedTelemetryState{};
    } else if (region->magic != ipc::kShmMagic || region->version != ipc::kShmVersion) {
        UnmapViewOfFile(view);
        CloseHandle(h);
        return false;
    }
    impl_ = new Impl{h};
    ptr_ = region;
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
