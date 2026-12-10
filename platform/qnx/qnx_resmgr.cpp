#include "nereus_rt/platform.hpp"

#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/resmgr.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <new>
#include <string>
#include <system_error>
#include <thread>

namespace nereus_rt::platform {
namespace {

SharedStateRegion* g_shm = nullptr;
std::atomic<bool> g_resmgr_running{false};
std::thread g_resmgr_thread;
dispatch_t* g_dpp = nullptr;
int g_resmgr_id = -1;
std::mutex g_resmgr_lifecycle;

struct ReadContext {
    iofunc_ocb_t ocb{};
    char content[512]{};
    size_t size = 0;
};

iofunc_ocb_t* allocate_read_context(resmgr_context_t*, iofunc_attr_t* attr) {
    auto* reader = new (std::nothrow) ReadContext;
    if (!reader) {
        errno = ENOMEM;
        return nullptr;
    }
    reader->ocb.attr = attr;
    return &reader->ocb;
}

void free_read_context(iofunc_ocb_t* ocb) {
    delete reinterpret_cast<ReadContext*>(ocb);
}

void capture_status(ReadContext& reader) {
    ipc::ResourceStatus status{};
    const bool available = g_shm && g_shm->ptr() && g_shm->ptr()->resource_status.read(status);
    const bool fresh = available && live_timestamp_is_fresh(status.monotonic_ns, monotonic_now_ns());
    constexpr auto header = "{\"service\":\"nereus_rt\",\"platform\":\"qnx_nto_8.0\"";
    int len;
    if (fresh && std::isfinite(status.sim_time_s) && std::isfinite(status.cycle_p99_us)) {
        len = std::snprintf(reader.content, sizeof(reader.content),
            "%s,\"snapshot_status\":\"fresh\",\"tick_seq\":%llu,\"sim_time_s\":%.6f,"
            "\"target_count\":%llu,\"gnss_denied\":%llu,\"neural_fault\":%llu,\"cycle_p99_us\":%.6f}\n",
            header, static_cast<unsigned long long>(status.tick_seq), status.sim_time_s,
            static_cast<unsigned long long>(status.target_count), static_cast<unsigned long long>(status.gnss_denied),
            static_cast<unsigned long long>(status.neural_fault), status.cycle_p99_us);
    } else {
        len = std::snprintf(reader.content, sizeof(reader.content), "%s,\"snapshot_status\":\"%s\"}\n",
            header, available && !fresh ? "stale" : "unavailable");
    }
    reader.size = (len > 0 && static_cast<size_t>(len) < sizeof(reader.content)) ? static_cast<size_t>(len) : 0;
}

void release_registration() {
    if (g_resmgr_id != -1) {
        resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
        g_resmgr_id = -1;
    }
    if (g_dpp) {
        dispatch_destroy(g_dpp);
        g_dpp = nullptr;
    }
    g_shm = nullptr;
}

int io_read_handler(resmgr_context_t* ctp, io_read_t* msg, RESMGR_OCB_T* ocb_raw) {
    auto* ocb = static_cast<iofunc_ocb_t*>(ocb_raw);
    int status = iofunc_read_verify(ctp, msg, ocb, nullptr);
    if (status != EOK) return status;

    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    if (ocb->offset < 0) return EINVAL;
    auto& reader = *reinterpret_cast<ReadContext*>(ocb);
    if (ocb->offset == 0) capture_status(reader);
    const auto offset = static_cast<size_t>(ocb->offset);
    const size_t remaining = offset < reader.size ? reader.size - offset : 0;
    const size_t nbytes = std::min<size_t>(_IO_READ_GET_NBYTES(msg), remaining);
    if (nbytes != 0 && MsgReply(ctp->rcvid, static_cast<int>(nbytes), reader.content + offset, nbytes) == 0) {
        ocb->offset += static_cast<off_t>(nbytes);
    } else if (nbytes == 0) {
        MsgReply(ctp->rcvid, 0, nullptr, 0);
    }
    return _RESMGR_NOREPLY;
}

}  // namespace

bool start_qnx_resource_manager(SharedStateRegion* shm_region) {
    std::lock_guard lock(g_resmgr_lifecycle);
    if (g_resmgr_thread.joinable()) return g_resmgr_running.load() && g_shm == shm_region;

    auto prefix = ipc_namespace_prefix();
    if (prefix.find('/') != std::string::npos) return false;
    const std::string path = prefix.empty() ? "/dev/nereus_rt" : "/dev/nereus_rt_" + prefix.substr(0, prefix.size() - 1);
    g_dpp = dispatch_create();
    if (!g_dpp) return false;

    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    static iofunc_attr_t io_attr;
    static iofunc_mount_t mount;
    static iofunc_funcs_t mount_funcs{_IOFUNC_NFUNCS, allocate_read_context, free_read_context, nullptr, nullptr, nullptr};

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read_handler;
    iofunc_attr_init(&io_attr, S_IFCHR | 0444, nullptr, nullptr);
    iofunc_mount_init(&mount, sizeof(mount));
    mount.funcs = &mount_funcs;
    io_attr.mount = &mount;

    resmgr_attr_t rattr{};
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    g_resmgr_id = resmgr_attach(g_dpp, &rattr, path.c_str(), _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &io_attr);
    // A receive timeout also covers a stop requested just before dispatch_block().
    timespec receive_limit{0, 50'000'000};
    if (g_resmgr_id == -1 || dispatch_timeout(g_dpp, &receive_limit) == -1) {
        release_registration();
        return false;
    }
    auto* context = dispatch_context_alloc(g_dpp);
    if (!context) {
        release_registration();
        return false;
    }

    g_shm = shm_region;
    g_resmgr_running.store(true);
    try {
        g_resmgr_thread = std::thread([context]() mutable {
            while (g_resmgr_running.load()) {
                auto* received = dispatch_block(context);
                if (!received) {
                    if (errno == EINTR || errno == ETIMEDOUT) continue;
                    break;
                }
                context = received;
                if (context->message_context.rcvid >= 0) dispatch_handler(context);
            }
            dispatch_context_free(context);
            g_resmgr_running.store(false);
        });
    } catch (const std::system_error&) {
        g_resmgr_running.store(false);
        dispatch_context_free(context);
        release_registration();
        return false;
    }
    log_rt_event("qnx_resmgr", 0, path.c_str());
    return true;
}

void stop_qnx_resource_manager() {
    std::lock_guard lock(g_resmgr_lifecycle);
    g_resmgr_running.store(false);
    if (g_resmgr_thread.joinable()) g_resmgr_thread.join();
    release_registration();
}

}  // namespace nereus_rt::platform
