#include "nereus_rt/platform.hpp"
#include "nereus_rt/json.hpp"

#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/resmgr.h>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <string>
#include <thread>

namespace nereus_rt::platform {
namespace {

SharedStateRegion* g_shm = nullptr;
std::atomic<bool> g_resmgr_running{false};
std::thread g_resmgr_thread;
dispatch_t* g_dpp = nullptr;
int g_resmgr_id = -1;

int io_read_handler(resmgr_context_t* ctp, io_read_t* msg, RESMGR_OCB_T* ocb_raw) {
    auto* ocb = static_cast<iofunc_ocb_t*>(ocb_raw);
    int status = iofunc_read_verify(ctp, msg, ocb, nullptr);
    if (status != EOK) return status;

    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    std::string payload = "{\"service\":\"nereus_rt\",\"platform\":\"qnx_nto_8.0\"";
    if (g_shm && g_shm->ptr()) {
        const auto* st = g_shm->ptr();
        payload += ",\"tick_seq\":" + std::to_string(st->latest_predictions.tick_seq);
        payload += ",\"sim_time_s\":" + std::to_string(st->latest_predictions.sim_time_s);
        payload += ",\"target_count\":" + std::to_string(st->latest_predictions.target_count);
        payload += ",\"gnss_denied\":" + std::to_string(st->fault_ctrl.gnss_denied);
        payload += ",\"neural_fault\":" + std::to_string(st->fault_ctrl.neural_fault);
        payload += ",\"cycle_p99_us\":" + std::to_string(st->latest_predictions.cycle_timing.p99_us);
    }
    payload += "}\n";

    size_t nleft = (ocb->offset < static_cast<off_t>(payload.size()))
                       ? (payload.size() - static_cast<size_t>(ocb->offset))
                       : 0;
    size_t nbytes = std::min<size_t>(_IO_READ_GET_NBYTES(msg), nleft);
    if (nbytes > 0) {
        MsgReply(ctp->rcvid, static_cast<int>(nbytes), payload.data() + ocb->offset, nbytes);
        ocb->offset += static_cast<off_t>(nbytes);
    } else {
        MsgReply(ctp->rcvid, 0, nullptr, 0);
    }
    return _RESMGR_NOREPLY;
}

}  // namespace

bool start_qnx_resource_manager(SharedStateRegion* shm_region) {
    if (g_resmgr_running.load()) return true;
    g_shm = shm_region;

    g_dpp = dispatch_create();
    if (!g_dpp) return false;

    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    static iofunc_attr_t io_attr;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read_handler;
    iofunc_attr_init(&io_attr, S_IFCHR | 0444, nullptr, nullptr);

    resmgr_attr_t rattr{};
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    g_resmgr_id = resmgr_attach(g_dpp, &rattr, "/dev/nereus_rt", _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &io_attr);
    if (g_resmgr_id == -1) {
        dispatch_destroy(g_dpp);
        g_dpp = nullptr;
        return false;
    }

    g_resmgr_running.store(true);
    g_resmgr_thread = std::thread([]() {
        dispatch_context_t* ctp = dispatch_context_alloc(g_dpp);
        while (g_resmgr_running.load() && ctp) {
            if (dispatch_block(ctp) == nullptr) break;
            dispatch_handler(ctp);
        }
        if (ctp) dispatch_context_free(ctp);
    });
    log_rt_event("qnx_resmgr", 0, "Registered QNX resource manager at /dev/nereus_rt");
    return true;
}

void stop_qnx_resource_manager() {
    g_resmgr_running.store(false);
    if (g_dpp && g_resmgr_id != -1) {
        resmgr_detach(g_dpp, g_resmgr_id, _RESMGR_DETACH_ALL);
        g_resmgr_id = -1;
    }
    if (g_resmgr_thread.joinable()) g_resmgr_thread.join();
    if (g_dpp) {
        dispatch_destroy(g_dpp);
        g_dpp = nullptr;
    }
}

}  // namespace nereus_rt::platform
