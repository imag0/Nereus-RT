#include "nereus_rt/platform.hpp"

#include <errno.h>
#include <fcntl.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <limits>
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
    dispatch_t* dispatch = nullptr;
    name_attach_t* attach = nullptr;
    std::vector<uint8_t> rx_buf;
};

IpcServer::~IpcServer() {
    close();
}

bool IpcServer::bind(const std::string& endpoint_name) {
    close();
    impl_ = new Impl();
    // The implicit name_attach channel enables _NTO_CHF_UNBLOCK, which
    // delegates reply-phase cancellation to the server. These workers need
    // their callers to time out even when a server cannot service pulses.
    const int channel = ChannelCreate(_NTO_CHF_COID_DISCONNECT | _NTO_CHF_DISCONNECT);
    if (channel == -1) {
        close();
        return false;
    }
    impl_->dispatch = dispatch_create_channel(channel, 0);
    if (!impl_->dispatch) {
        ChannelDestroy(channel);
        close();
        return false;
    }
    std::string full_ep = ipc_namespace_prefix() + endpoint_name;
    impl_->attach = name_attach(impl_->dispatch, full_ep.c_str(), 0);
    if (!impl_->attach) {
        close();
        return false;
    }
    impl_->rx_buf.resize(sizeof(ipc::WireHeader) + 262144);
    return true;
}

void IpcServer::close() {
    if (!impl_) return;
    if (impl_->attach) {
        name_detach(impl_->attach, NAME_FLAG_DETACH_SAVEDPP);
        impl_->attach = nullptr;
    }
    if (impl_->dispatch) dispatch_destroy(impl_->dispatch);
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
    struct _msg_info info{};
    size_t cap = sizeof(ipc::WireHeader) + max_payload;
    if (impl_->rx_buf.size() < cap) impl_->rx_buf.resize(cap);

    const uint64_t t_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &t_ns, nullptr) < 0) return false;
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
    if (out_hdr.magic != ipc::kWireMagic || out_hdr.payload_bytes > max_payload ||
        (out_hdr.payload_bytes && !payload_buf)) {
        MsgError(rcvid, EBADMSG);
        return false;
    }
    const size_t frame_bytes = sizeof(ipc::WireHeader) + out_hdr.payload_bytes;
    if (static_cast<size_t>(info.srcmsglen) != frame_bytes || static_cast<size_t>(info.msglen) != frame_bytes) {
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
    if (payload_bytes > static_cast<size_t>(std::numeric_limits<int>::max()) - sizeof(ipc::WireHeader) ||
        (payload_bytes && !payload)) {
        MsgError(static_cast<int>(reply_handle), EBADMSG);
        return false;
    }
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
    const auto frame_bytes = static_cast<int>(sizeof(out) + payload_bytes);
    return MsgReplyv(static_cast<int>(reply_handle), frame_bytes, iov, n_iov) == 0;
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
    if (!is_connected() || req_bytes > UINT32_MAX || (req_bytes && !req_payload)) return false;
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

    const uint64_t t_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
    if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                     nullptr, &t_ns, nullptr) < 0) return false;
    long rc = MsgSendv(impl_->coid, siov, s_cnt, riov, r_cnt);
    if (rc < 0) {
        if (errno == ESRCH || errno == EBADF || errno == ECONNRESET) disconnect();
        return false;
    }
    if (rc < static_cast<long>(sizeof(resp_hdr)) || resp_hdr.magic != ipc::kWireMagic || resp_hdr.seq != seq ||
        resp_hdr.payload_bytes > max_resp_bytes || (resp_hdr.payload_bytes && !resp_payload) ||
        static_cast<uint64_t>(rc) != sizeof(resp_hdr) + resp_hdr.payload_bytes) {
        disconnect();
        return false;
    }
    if (resp_hdr.payload_bytes > 0 && resp_payload != nullptr) {
        if (ipc::crc32_ieee(resp_payload, resp_hdr.payload_bytes) != resp_hdr.crc32) {
            disconnect();
            return false;
        }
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
