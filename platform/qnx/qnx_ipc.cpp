#include "nereus_rt/platform.hpp"

#include <errno.h>
#include <fcntl.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <new>
#include <vector>

namespace nereus_rt::platform {
namespace {

struct QnxMsgPacket {
    ipc::WireHeader hdr;
    uint8_t payload[1];  // variable tail in iov
};

}  // namespace

struct IpcServer::Impl {
    name_attach_t* attach = nullptr;
    std::vector<uint8_t> rx_buf;
};

IpcServer::~IpcServer() {
    close();
}

bool IpcServer::bind(const std::string& endpoint_name) {
    close();
    impl_ = new Impl();
    std::string full_ep = ipc_namespace_prefix() + endpoint_name;
    impl_->attach = name_attach(nullptr, full_ep.c_str(), 0);
    if (!impl_->attach) {
        delete impl_;
        impl_ = nullptr;
        return false;
    }
    impl_->rx_buf.resize(sizeof(ipc::WireHeader) + 262144);
    return true;
}

void IpcServer::close() {
    if (!impl_) return;
    if (impl_->attach) {
        name_detach(impl_->attach, 0);
        impl_->attach = nullptr;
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
    if (!impl_ || !impl_->attach) return false;
    uint64_t t_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &t_ns, nullptr);

    struct _msg_info info{};
    size_t cap = sizeof(ipc::WireHeader) + max_payload;
    if (impl_->rx_buf.size() < cap) impl_->rx_buf.resize(cap);

    int rcvid = MsgReceive(impl_->attach->chid, impl_->rx_buf.data(), cap, &info);
    if (rcvid == -1) {
        return false;  // ETIMEDOUT or interrupted
    }
    if (rcvid == 0) {
        // Kernel pulse received (disconnect or timer/watchdog pulse)
        const auto* pulse = reinterpret_cast<const struct _pulse*>(impl_->rx_buf.data());
        if (pulse->code == _PULSE_CODE_DISCONNECT) {
            ConnectDetach(pulse->scoid);
            return false;
        }
        out_hdr = ipc::WireHeader{};
        out_hdr.magic = ipc::kWireMagic;
        out_hdr.msg_type = static_cast<uint16_t>(ipc::MsgType::HEARTBEAT_PULSE);
        out_hdr.seq = static_cast<uint64_t>(pulse->value.sival_int);
        out_hdr.monotonic_ns = monotonic_now_ns();
        out_reply_handle = 0;
        return true;
    }

    if (static_cast<size_t>(info.msglen) < sizeof(ipc::WireHeader)) {
        MsgError(rcvid, EBADMSG);
        return false;
    }
    std::memcpy(&out_hdr, impl_->rx_buf.data(), sizeof(ipc::WireHeader));
    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload) {
        MsgError(rcvid, EBADMSG);
        return false;
    }
    size_t avail_payload = static_cast<size_t>(info.msglen) - sizeof(ipc::WireHeader);
    if (avail_payload < out_hdr.payload_bytes) {
        MsgError(rcvid, EBADMSG);
        return false;
    }
    if (out_hdr.payload_bytes > 0 && payload_buf != nullptr) {
        std::memcpy(payload_buf, impl_->rx_buf.data() + sizeof(ipc::WireHeader), out_hdr.payload_bytes);
        if (ipc::crc32_ieee(payload_buf, out_hdr.payload_bytes) != out_hdr.crc32) {
            MsgError(rcvid, EBADMSG);
            return false;
        }
    }
    out_reply_handle = static_cast<int64_t>(rcvid);
    return true;
}

bool IpcServer::reply(
    int64_t reply_handle,
    const ipc::WireHeader& hdr,
    const void* payload,
    size_t payload_bytes
) {
    if (reply_handle <= 0) return true;
    ipc::WireHeader out = hdr;
    out.magic = ipc::kWireMagic;
    out.payload_bytes = static_cast<uint32_t>(payload_bytes);
    out.crc32 = (payload && payload_bytes > 0) ? ipc::crc32_ieee(payload, payload_bytes) : 0u;

    iov_t iov[2];
    SETIOV(&iov[0], &out, sizeof(out));
    int n_iov = 1;
    if (payload && payload_bytes > 0) {
        SETIOV(&iov[1], const_cast<void*>(payload), payload_bytes);
        n_iov = 2;
    }
    return MsgReplyv(static_cast<int>(reply_handle), EOK, iov, n_iov) == 0;
}

struct IpcClient::Impl {
    int coid = -1;
};

IpcClient::~IpcClient() {
    disconnect();
}

bool IpcClient::connect(const std::string& endpoint_name, uint32_t timeout_ms) {
    disconnect();
    uint64_t deadline = monotonic_now_ns() + static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    std::string full_ep = ipc_namespace_prefix() + endpoint_name;
    while (true) {
        int coid = name_open(full_ep.c_str(), 0);
        if (coid != -1) {
            impl_ = new Impl();
            impl_->coid = coid;
            return true;
        }
        if (monotonic_now_ns() >= deadline) return false;
        sleep_ms(2);
    }
}

void IpcClient::disconnect() {
    if (!impl_) return;
    if (impl_->coid != -1) name_close(impl_->coid);
    delete impl_;
    impl_ = nullptr;
}

bool IpcClient::is_connected() const {
    return impl_ && impl_->coid != -1;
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
    ipc::WireHeader req_hdr;
    req_hdr.magic = ipc::kWireMagic;
    req_hdr.msg_type = static_cast<uint16_t>(type);
    req_hdr.sender_id = sender_id;
    req_hdr.payload_bytes = static_cast<uint32_t>(req_bytes);
    req_hdr.crc32 = (req_payload && req_bytes > 0) ? ipc::crc32_ieee(req_payload, req_bytes) : 0u;
    req_hdr.seq = seq;
    req_hdr.monotonic_ns = monotonic_now_ns();

    iov_t siov[2], riov[2];
    SETIOV(&siov[0], &req_hdr, sizeof(req_hdr));
    int s_cnt = 1;
    if (req_payload && req_bytes > 0) {
        SETIOV(&siov[1], const_cast<void*>(req_payload), req_bytes);
        s_cnt = 2;
    }
    SETIOV(&riov[0], &resp_hdr, sizeof(resp_hdr));
    int r_cnt = 1;
    if (resp_payload && max_resp_bytes > 0) {
        SETIOV(&riov[1], resp_payload, max_resp_bytes);
        r_cnt = 2;
    }

    uint64_t t_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &t_ns, nullptr);
    long rc = MsgSendv(impl_->coid, siov, s_cnt, riov, r_cnt);
    if (rc < 0) {
        if (errno == ESRCH || errno == EBADF || errno == ECONNRESET) disconnect();
        return false;
    }
    if (resp_hdr.magic != ipc::kWireMagic || resp_hdr.payload_bytes > max_resp_bytes) return false;
    if (resp_hdr.payload_bytes > 0 && resp_payload != nullptr) {
        if (ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32) return false;
    }
    return true;
}

bool IpcClient::send_pulse_code(int8_t code, int32_t value) {
    if (!is_connected()) return false;
    return MsgSendPulse(impl_->coid, SIGEV_PULSE_PRIO_INHERIT, code, value) == 0;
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
        if (ftruncate(fd, static_cast<off_t>(sz)) != 0) {
            ::close(fd);
            return false;
        }
    }
    void* addr = mmap(nullptr, sz, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (addr == MAP_FAILED) {
        ::close(fd);
        return false;
    }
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
