#include "../ipc_deadline.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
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

bool wait_ready(int fd, short events, uint64_t deadline) {
    for (int remaining; (remaining = ipc_remaining_ms(deadline)) > 0;) {
        pollfd waiter{fd, events, 0};
        const int ready = poll(&waiter, 1, remaining);
        if (ready > 0) return (waiter.revents & (events | POLLHUP | POLLERR)) != 0;
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0) return false;
        break;
    }
    errno = ETIMEDOUT;
    return false;
}

bool write_exact(int fd, const void* buffer, size_t size, uint64_t deadline) {
    const auto* bytes = static_cast<const uint8_t*>(buffer);
    size_t sent = 0;
    while (sent < size && ipc_remaining_ms(deadline) > 0) {
        const ssize_t count = send(fd, bytes + sent, size - sent, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (count > 0) {
            sent += static_cast<size_t>(count);
        } else if (count < 0 && errno == EINTR) {
            continue;
        } else if (count >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK) || !wait_ready(fd, POLLOUT, deadline)) {
            return false;
        }
    }
    return sent == size && monotonic_now_ns() < deadline;
}

bool read_exact(int fd, void* buffer, size_t size, uint64_t deadline, size_t* received = nullptr) {
    auto* bytes = static_cast<uint8_t*>(buffer);
    size_t have = 0;
    while (have < size && wait_ready(fd, POLLIN, deadline)) {
        const ssize_t count = recv(fd, bytes + have, size - have, MSG_DONTWAIT);
        if (count > 0) {
            have += static_cast<size_t>(count);
            if (received) *received = have;
        } else if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        } else {
            if (count == 0) errno = ECONNRESET;
            return false;
        }
    }
    return have == size && monotonic_now_ns() < deadline;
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

    int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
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
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    if (impl_->client_fd < 0) {
        if (!wait_ready(impl_->listen_fd, POLLIN, deadline)) return false;
        impl_->client_fd = accept4(impl_->listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
        if (impl_->client_fd < 0) return false;
    }

    const auto discard = [&] {
        ::close(impl_->client_fd);
        impl_->client_fd = -1;
        return false;
    };
    size_t header_bytes = 0;
    if (!read_exact(impl_->client_fd, &out_hdr, sizeof(out_hdr), deadline, &header_bytes)) {
        if (header_bytes == 0 && errno == ETIMEDOUT) return false;
        return discard();
    }
    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload ||
        (out_hdr.payload_bytes && !payload_buf)) return discard();
    if (out_hdr.payload_bytes != 0 &&
        (!read_exact(impl_->client_fd, payload_buf, out_hdr.payload_bytes, deadline) ||
         ipc::crc32_ieee(payload_buf, out_hdr.payload_bytes) != out_hdr.crc32)) return discard();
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
    if (!impl_ || fd < 0 || fd != impl_->client_fd || payload_bytes > UINT32_MAX || (payload_bytes && !payload)) return false;
    const uint64_t deadline = ipc_deadline_ns(50);
    ipc::WireHeader out = hdr;
    out.magic = ipc::kWireMagic;
    out.payload_bytes = static_cast<uint32_t>(payload_bytes);
    out.crc32 = (payload && payload_bytes > 0) ? ipc::crc32_ieee(payload, payload_bytes) : 0u;
    if (write_exact(fd, &out, sizeof(out), deadline) &&
        (!payload_bytes || write_exact(fd, payload, payload_bytes, deadline))) return true;
    ::close(impl_->client_fd);
    impl_->client_fd = -1;
    return false;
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
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    while (true) {
        int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (fd >= 0) {
            struct sockaddr_un addr{};
            addr.sun_family = AF_UNIX;
            std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sp.c_str());
            bool connected = ::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0;
            if (!connected && (errno == EINPROGRESS || errno == EINTR) && wait_ready(fd, POLLOUT, deadline)) {
                int error = 0;
                socklen_t size = sizeof(error);
                connected = getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size) == 0 && error == 0;
            }
            if (connected) {
                impl_ = new Impl();
                impl_->fd = fd;
                return true;
            }
            ::close(fd);
        }
        const int remaining = ipc_remaining_ms(deadline);
        if (remaining == 0) return false;
        sleep_ms(std::min(remaining, 2));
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
    if (!is_connected() || req_bytes > UINT32_MAX || (req_bytes && !req_payload)) return false;
    const uint64_t deadline = ipc_deadline_ns(timeout_ms);
    ipc::WireHeader hdr;
    hdr.magic = ipc::kWireMagic;
    hdr.msg_type = static_cast<uint16_t>(type);
    hdr.sender_id = sender_id;
    hdr.payload_bytes = static_cast<uint32_t>(req_bytes);
    hdr.crc32 = (req_payload && req_bytes > 0) ? ipc::crc32_ieee(req_payload, req_bytes) : 0u;
    hdr.seq = seq;
    hdr.monotonic_ns = monotonic_now_ns();

    if (!write_exact(impl_->fd, &hdr, sizeof(hdr), deadline) ||
        (req_bytes && !write_exact(impl_->fd, req_payload, req_bytes, deadline)) ||
        !read_exact(impl_->fd, &resp_hdr, sizeof(resp_hdr), deadline) ||
        resp_hdr.magic != ipc::kWireMagic || resp_hdr.seq != seq || resp_hdr.payload_bytes > max_resp_bytes ||
        (resp_hdr.payload_bytes && !resp_payload) ||
        (resp_hdr.payload_bytes &&
         (!read_exact(impl_->fd, resp_payload, resp_hdr.payload_bytes, deadline) ||
          ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32))) {
        disconnect();
        return false;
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
    const std::string path = "/nereus_rt_" + ipc_namespace_prefix() + name;
    const int flags = O_RDWR | (create_owner ? O_CREAT | O_EXCL : 0);
    const int fd = shm_open(path.c_str(), flags, 0600);
    if (fd < 0) return false;

    const auto abandon = [&] {
        ::close(fd);
        if (create_owner) shm_unlink(path.c_str());
        return false;
    };
    const size_t size = sizeof(ipc::SharedTelemetryState);
    if (create_owner) {
        if (ftruncate(fd, static_cast<off_t>(size)) != 0) return abandon();
    } else {
        struct stat state{};
        if (fstat(fd, &state) != 0 || state.st_size != static_cast<off_t>(size)) return abandon();
    }
    void* view = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (view == MAP_FAILED) return abandon();
    auto* region = static_cast<ipc::SharedTelemetryState*>(view);
    if (create_owner) {
        new (region) ipc::SharedTelemetryState{};
    } else if (region->magic != ipc::kShmMagic || region->version != ipc::kShmVersion) {
        munmap(view, size);
        return abandon();
    }
    impl_ = new Impl{fd, path, create_owner};
    ptr_ = region;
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
