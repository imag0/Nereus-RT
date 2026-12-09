#include "nereus_rt/platform.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <new>

namespace nereus_rt::platform {
namespace {

std::string make_sock_path(const std::string& ep) {
    return "/tmp/nereus_rt_" + ipc_namespace_prefix() + ep + ".sock";
}

bool write_exact(int fd, const void* buf, size_t n) {
    const auto* p = static_cast<const uint8_t*>(buf);
    size_t sent = 0;
    while (sent < n) {
        ssize_t w = ::send(fd, p + sent, n - sent, MSG_NOSIGNAL);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            return false;
        }
        sent += static_cast<size_t>(w);
    }
    return true;
}

bool read_exact(int fd, void* buf, size_t n, uint32_t timeout_ms) {
    auto* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    while (got < n) {
        uint64_t now = monotonic_now_ns();
        int rem = (now < deadline) ? static_cast<int>((deadline - now) / 1000000ULL + 1) : 0;
        if (rem <= 0) return false;
        struct pollfd pfd{fd, POLLIN, 0};
        int pr = ::poll(&pfd, 1, rem);
        if (pr <= 0) return false;
        ssize_t r = ::recv(fd, p + got, n - got, 0);
        if (r <= 0) return false;
        got += static_cast<size_t>(r);
    }
    return true;
}

}  // namespace

struct IpcServer::Impl {
    std::string sock_path;
    int listen_fd = -1;
    int client_fd = -1;
};

IpcServer::~IpcServer() {
    close();
}

bool IpcServer::bind(const std::string& endpoint_name) {
    close();
    std::string sp = make_sock_path(endpoint_name);
    ::unlink(sp.c_str());

    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return false;

    struct sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sp.c_str());
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0 ||
        ::listen(fd, 4) != 0) {
        ::close(fd);
        return false;
    }
    impl_ = new Impl();
    impl_->sock_path = sp;
    impl_->listen_fd = fd;
    return true;
}

void IpcServer::close() {
    if (!impl_) return;
    if (impl_->client_fd >= 0) ::close(impl_->client_fd);
    if (impl_->listen_fd >= 0) ::close(impl_->listen_fd);
    if (!impl_->sock_path.empty()) ::unlink(impl_->sock_path.c_str());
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
    if (!impl_ || impl_->listen_fd < 0) return false;
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;

    if (impl_->client_fd < 0) {
        struct pollfd pfd{impl_->listen_fd, POLLIN, 0};
        if (::poll(&pfd, 1, static_cast<int>(timeout_ms)) <= 0) return false;
        impl_->client_fd = ::accept(impl_->listen_fd, nullptr, nullptr);
        if (impl_->client_fd < 0) return false;
    }

    uint64_t now = monotonic_now_ns();
    uint32_t rem_ms = (now < deadline) ? static_cast<uint32_t>((deadline - now) / 1000000ULL + 1) : 1;
    if (!read_exact(impl_->client_fd, &out_hdr, sizeof(out_hdr), rem_ms)) {
        ::close(impl_->client_fd);
        impl_->client_fd = -1;
        return false;
    }
    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload) return false;
    if (out_hdr.payload_bytes > 0 && payload_buf != nullptr) {
        now = monotonic_now_ns();
        rem_ms = (now < deadline) ? static_cast<uint32_t>((deadline - now) / 1000000ULL + 1) : 1;
        if (!read_exact(impl_->client_fd, payload_buf, out_hdr.payload_bytes, rem_ms)) {
            ::close(impl_->client_fd);
            impl_->client_fd = -1;
            return false;
        }
        if (ipc::crc32_ieee(payload_buf, out_hdr.payload_bytes) != out_hdr.crc32) return false;
    }
    out_reply_handle = static_cast<int64_t>(impl_->client_fd);
    return true;
}

bool IpcServer::reply(
    int64_t reply_handle,
    const ipc::WireHeader& hdr,
    const void* payload,
    size_t payload_bytes
) {
    int fd = static_cast<int>(reply_handle);
    if (fd < 0) return false;
    ipc::WireHeader out = hdr;
    out.magic = ipc::kWireMagic;
    out.payload_bytes = static_cast<uint32_t>(payload_bytes);
    out.crc32 = (payload && payload_bytes > 0) ? ipc::crc32_ieee(payload, payload_bytes) : 0u;
    if (!write_exact(fd, &out, sizeof(out))) return false;
    if (payload && payload_bytes > 0) {
        if (!write_exact(fd, payload, payload_bytes)) return false;
    }
    return true;
}

struct IpcClient::Impl {
    int fd = -1;
};

IpcClient::~IpcClient() {
    disconnect();
}

bool IpcClient::connect(const std::string& endpoint_name, uint32_t timeout_ms) {
    disconnect();
    std::string sp = make_sock_path(endpoint_name);
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    while (true) {
        int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd >= 0) {
            struct sockaddr_un addr{};
            addr.sun_family = AF_UNIX;
            std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sp.c_str());
            if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0) {
                impl_ = new Impl();
                impl_->fd = fd;
                return true;
            }
            ::close(fd);
        }
        if (monotonic_now_ns() >= deadline) return false;
        sleep_ms(2);
    }
}

void IpcClient::disconnect() {
    if (!impl_) return;
    if (impl_->fd >= 0) ::close(impl_->fd);
    delete impl_;
    impl_ = nullptr;
}

bool IpcClient::is_connected() const {
    return impl_ && impl_->fd >= 0;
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

    if (!write_exact(impl_->fd, &hdr, sizeof(hdr))) { disconnect(); return false; }
    if (req_payload && req_bytes > 0) {
        if (!write_exact(impl_->fd, req_payload, req_bytes)) { disconnect(); return false; }
    }
    if (!read_exact(impl_->fd, &resp_hdr, sizeof(resp_hdr), timeout_ms)) { disconnect(); return false; }
    if (resp_hdr.magic != ipc::kWireMagic || resp_hdr.payload_bytes > max_resp_bytes) return false;
    if (resp_hdr.payload_bytes > 0 && resp_payload != nullptr) {
        if (!read_exact(impl_->fd, resp_payload, resp_hdr.payload_bytes, timeout_ms)) { disconnect(); return false; }
        if (ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32) return false;
    }
    return true;
}

bool IpcClient::send_pulse_code(int8_t code, int32_t value) {
    ipc::WireHeader resp{};
    struct { int8_t code; int32_t value; } p{code, value};
    return send_receive(ipc::MsgType::HEARTBEAT_PULSE, 0, static_cast<uint64_t>(value), &p, sizeof(p), resp, nullptr, 0, 20);
}

struct SharedStateRegion::Impl {
    int fd = -1;
    std::string shm_name;
    bool owner = false;
};

SharedStateRegion::~SharedStateRegion() {
    close();
}

bool SharedStateRegion::open_or_create(const std::string& name, bool create_owner) {
    close();
    std::string path = "/nereus_rt_" + ipc_namespace_prefix() + name;
    int flags = create_owner ? (O_CREAT | O_RDWR) : O_RDWR;
    int fd = shm_open(path.c_str(), flags, 0666);
    if (fd < 0) return false;
    size_t sz = sizeof(ipc::SharedTelemetryState);
    if (create_owner) {
        if (ftruncate(fd, static_cast<off_t>(sz)) != 0) { ::close(fd); return false; }
    }
    void* addr = mmap(nullptr, sz, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (addr == MAP_FAILED) { ::close(fd); return false; }
    impl_ = new Impl();
    impl_->fd = fd;
    impl_->shm_name = path;
    impl_->owner = create_owner;
    ptr_ = static_cast<ipc::SharedTelemetryState*>(addr);
    if (create_owner) {
        new (ptr_) ipc::SharedTelemetryState{};
        ptr_->magic = ipc::kShmMagic;
        ptr_->version = 2;
    }
    return true;
}

void SharedStateRegion::close() {
    if (ptr_) {
        munmap(ptr_, sizeof(ipc::SharedTelemetryState));
        ptr_ = nullptr;
    }
    if (impl_) {
        if (impl_->fd >= 0) ::close(impl_->fd);
        if (impl_->owner && !impl_->shm_name.empty()) shm_unlink(impl_->shm_name.c_str());
        delete impl_;
        impl_ = nullptr;
    }
}

}  // namespace nereus_rt::platform
