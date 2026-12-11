#include "nereus_rt/supervisor_gateway.hpp"
#include "nereus_rt/paths.hpp"
#include "nereus_rt/colreg.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/strategic_planner.hpp"
#include "nereus_rt/telemetry.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
using sock_t = SOCKET;
#define CLOSE_SOCK closesocket
#define SHUT_WRITE SD_SEND
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <csignal>
#include <sys/socket.h>
#include <unistd.h>
using sock_t = int;
#define INVALID_SOCKET (-1)
#define CLOSE_SOCK ::close
#define SHUT_WRITE SHUT_WR
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <thread>

namespace nereus_rt {
namespace {

template <typename Work>
bool start_gateway_thread(Work work) {
#ifdef _WIN32
    try {
        std::thread(std::move(work)).detach();
        return true;
    } catch (const std::system_error&) {
        return false;
    }
#else
    // State and SSE serialization use the same large JSON builder. Give both
    // paths explicit headroom on POSIX libraries with small thread stacks.
    constexpr size_t stack_bytes = 512 * 1024;
    auto task = std::make_unique<Work>(std::move(work));
    pthread_attr_t attributes;
    if (pthread_attr_init(&attributes) != 0) return false;
    int status = pthread_attr_setstacksize(&attributes, stack_bytes);
    if (status == 0) status = pthread_attr_setdetachstate(&attributes, PTHREAD_CREATE_DETACHED);
    if (status == 0) {
        pthread_t thread;
        auto* pending = task.release();
        status = pthread_create(&thread, &attributes, [](void* data) -> void* {
            std::unique_ptr<Work> runnable(static_cast<Work*>(data));
            (*runnable)();
            return nullptr;
        }, pending);
        if (status != 0) task.reset(pending);
    }
    pthread_attr_destroy(&attributes);
    return status == 0;
#endif
}

template <typename Work>
bool start_gateway_task(SupervisorContext* ctx, Work work) {
    {
        std::lock_guard lock(ctx->gateway_mu);
        if (!ctx->running.load()) return false;
        ++ctx->gateway_tasks;
    }
    auto done = [ctx] {
        std::lock_guard lock(ctx->gateway_mu);
        if (--ctx->gateway_tasks == 0) ctx->gateway_idle.notify_all();
    };
    if (start_gateway_thread([work = std::move(work), done]() mutable {
        work();
        done();
    })) return true;
    done();
    return false;
}

void close_gateway_client(SupervisorContext* ctx, sock_t socket) {
    std::lock_guard lock(ctx->gateway_mu);
    std::erase(ctx->gateway_clients, static_cast<uintptr_t>(socket));
    CLOSE_SOCK(socket);
}

const char* tier_str(PredictionTier t) {
    switch (t) {
        case PredictionTier::TIER0_KINEMATIC_CV: return "TIER0_CV";
        case PredictionTier::TIER1_KINEMATIC_CTRV: return "TIER1_CTRV";
        case PredictionTier::TIER2_COARSE_PHYSICS_MMG: return "TIER2_MMG_COARSE";
        case PredictionTier::TIER3_CALIBRATED_PHYSICS: return "TIER3_PHYSICS_IMEX";
        case PredictionTier::TIER4_HYBRID_PH_V3: return "TIER4_HYBRID_V4";
    }
    return "UNKNOWN";
}

const char* risk_str(RiskTier r) {
    switch (r) {
        case RiskTier::CRITICAL: return "CRITICAL";
        case RiskTier::HIGH: return "HIGH";
        case RiskTier::MODERATE: return "MODERATE";
        case RiskTier::LOW: return "LOW";
    }
    return "LOW";
}

const char* nav_mode_str(NavOperatingMode m) {
    switch (m) {
        case NavOperatingMode::SCRIPTED_ENCOUNTER: return "SCRIPTED_ENCOUNTER";
        case NavOperatingMode::EXPERIMENTAL_AVOIDANCE: return "EXPERIMENTAL_AVOIDANCE";
        default: return "ROUTE_FOLLOWING";
    }
}

const char* traffic_behavior_str(TrafficBehaviorPreset p) {
    switch (p) {
        case TrafficBehaviorPreset::COOPERATIVE_COLREG: return "COOPERATIVE_COLREG";
        case TrafficBehaviorPreset::NON_COOPERATIVE: return "NON_COOPERATIVE";
        case TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE: return "DELAYED_OR_INAPPROPRIATE";
        case TrafficBehaviorPreset::DETERMINISTIC_STRESS: return "DETERMINISTIC_STRESS";
        default: return "INDEPENDENT_COMMERCIAL";
    }
}

const char* vis_str(VisibilityRegime v) {
    return (v == VisibilityRegime::RESTRICTED_VISIBILITY) ? "RESTRICTED_VISIBILITY" : "IN_SIGHT";
}

const char* waterway_str(WaterwayType w) {
    switch (w) {
        case WaterwayType::NARROW_CHANNEL: return "NARROW_CHANNEL";
        case WaterwayType::TSS: return "TSS";
        default: return "OPEN_SEA";
    }
}

const char* vessel_class_str(VesselClass vc) {
    switch (vc) {
        case VesselClass::SAILING: return "SAILING";
        case VesselClass::FISHING: return "FISHING";
        case VesselClass::RAM: return "RAM";
        case VesselClass::NUC: return "NUC";
        case VesselClass::CBD: return "CBD";
        case VesselClass::PILOT: return "PILOT";
        case VesselClass::UNKNOWN_CLASS: return "UNKNOWN";
        default: return "POWER_DRIVEN";
    }
}

const char* nav_status_str(VesselNavStatus st) {
    switch (st) {
        case VesselNavStatus::AT_ANCHOR: return "AT_ANCHOR";
        case VesselNavStatus::NOT_UNDER_COMMAND: return "NOT_UNDER_COMMAND";
        case VesselNavStatus::RESTRICTED_MANOEUVRABILITY: return "RAM";
        case VesselNavStatus::CONSTRAINED_BY_DRAUGHT: return "CONSTRAINED_BY_DRAUGHT";
        case VesselNavStatus::MOORED: return "MOORED";
        case VesselNavStatus::AGROUND: return "AGROUND";
        case VesselNavStatus::ENGAGED_IN_FISHING: return "ENGAGED_IN_FISHING";
        case VesselNavStatus::UNDERWAY_SAILING: return "UNDERWAY_SAILING";
        case VesselNavStatus::UNKNOWN_STATUS: return "UNKNOWN";
        default: return "UNDERWAY_USING_ENGINE";
    }
}

const char* encounter_str(EncounterType e) {
    return ColregEngine::encounter_name(e);
}

std::string read_static_file(const std::string& path) {
    std::ifstream ifs(utf8_path(path), std::ios::binary);
    if (!ifs) return "";
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

const char* mime_type_for(const std::string& path) {
    if (path.ends_with(".html")) return "text/html; charset=utf-8";
    if (path.ends_with(".js")) return "application/javascript; charset=utf-8";
    if (path.ends_with(".css")) return "text/css; charset=utf-8";
    if (path.ends_with(".json")) return "application/json; charset=utf-8";
    return "text/plain; charset=utf-8";
}

bool send_raw(sock_t client, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        int n = ::send(client, data + sent, static_cast<int>(len - sent), 0);
#else
        ssize_t n = ::send(client, data + sent, len - sent, MSG_NOSIGNAL);
#endif
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

void send_http_response(sock_t client, int code, const char* status, const char* ctype, const std::string& body) {
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << code << " " << status << "\r\n"
        << "Content-Type: " << ctype << "\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Access-Control-Allow-Origin: *\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n";
    std::string h = hdr.str();
    if (send_raw(client, h.data(), h.size()) && !body.empty()) {
        send_raw(client, body.data(), body.size());
    }
}

json::Value timing_to_json(const CycleTimingStats& st) {
    json::Object o;
    o["cycle_count"] = json::Value(st.cycle_count);
    o["deadline_misses"] = json::Value(st.deadline_misses);
    o["last_us"] = json::Value(st.last_us);
    o["min_us"] = json::Value(st.min_us);
    o["median_us"] = json::Value(st.median_us);
    o["mean_us"] = json::Value(st.mean_us);
    o["p95_us"] = json::Value(st.p95_us);
    o["p99_us"] = json::Value(st.p99_us);
    o["p999_us"] = json::Value(st.p999_us);
    o["max_us"] = json::Value(st.max_us);
    o["jitter_us"] = json::Value(st.jitter_us);
    o["cpu_budget_used_pct"] = json::Value(st.cpu_budget_used_pct);
    return json::Value(std::move(o));
}

json::Array traj_subset_json(const Trajectory120& traj, const int* indices, size_t n_idx) {
    json::Array arr;
    for (size_t k = 0; k < n_idx; ++k) {
        int s_idx = indices[k];
        json::Object pt;
        pt["t"] = json::Value(s_idx + 1);
        pt["e"] = json::Value(traj[s_idx * 6 + 0]);
        pt["n"] = json::Value(traj[s_idx * 6 + 1]);
        pt["psi"] = json::Value(traj[s_idx * 6 + 2]);
        arr.push_back(json::Value(std::move(pt)));
    }
    return arr;
}

}  // namespace

void SupervisorContext::init(const std::string& bd, const std::string& ar, const std::string& vd) {
    bin_dir = bd;
    asset_root = ar;
    viz_dir = vd;
}

void SupervisorContext::record_event(const char* severity, const char* category, const std::string& msg, double sim_time_s) {
    std::lock_guard<std::mutex> lk(mu);
    // Deduplicate identical consecutive messages within 1s to prevent event flooding
    if (event_count > 0) {
        size_t last_idx = (event_head + kMaxEvents - 1) % kMaxEvents;
        const auto& prev = events[last_idx];
        if (std::string(prev.message) == msg && std::abs(sim_time_s - prev.sim_time_s) < 1.0) {
            return;
        }
    }
    TimelineEvent ev;
    ev.id = next_event_id++;
    ev.sim_time_s = sim_time_s;
    ev.monotonic_ms = platform::monotonic_now_ns() / 1000000ULL;
    std::snprintf(ev.severity, sizeof(ev.severity), "%s", severity ? severity : "INFO");
    std::snprintf(ev.category, sizeof(ev.category), "%s", category ? category : "SYSTEM");
    std::snprintf(ev.message, sizeof(ev.message), "%s", msg.c_str());
    events[event_head] = ev;
    event_head = (event_head + 1) % kMaxEvents;
    if (event_count < kMaxEvents) ++event_count;
}

std::string SupervisorContext::build_state_json() {
    const auto* s = shm.ptr();
    if (!s) {
        json::Object root;
        root["status"] = json::Value("INITIALIZING");
        root["runtime_platform"] = json::Value(platform::runtime_platform_name());
        root["genuine_qnx"] = json::Value(platform::is_genuine_qnx());
        root["supervisor_pid"] = json::Value(platform::current_pid());
        return json::dump(json::Value(std::move(root)));
    }

    // Lock-free coherent seqlock read into thread-local heap buffers
    thread_local auto pred_buf = std::make_unique<ipc::PredictionBundle>();
    thread_local auto pred_incoming = std::make_unique<ipc::PredictionBundle>();
    thread_local auto risk_buf = std::make_unique<ipc::CollisionRiskBundle>();
    thread_local auto risk_incoming = std::make_unique<ipc::CollisionRiskBundle>();
    thread_local auto tele_buf = std::make_unique<TelemetrySnapshot>();
    thread_local auto tele_incoming = std::make_unique<TelemetrySnapshot>();
    thread_local CandidateManoeuvrePlan avoid_buf{};
    CandidateManoeuvrePlan avoid_incoming{};
    if (ipc::read_snapshot(s->pred_seq, s->latest_predictions, *pred_incoming)) pred_buf.swap(pred_incoming);
    if (ipc::read_snapshot(s->risk_seq, s->latest_risks, *risk_incoming)) risk_buf.swap(risk_incoming);
    if (ipc::read_snapshot(s->seq, s->latest_telemetry, *tele_incoming)) tele_buf.swap(tele_incoming);
    if (ipc::read_snapshot(s->avoid_seq, s->latest_avoidance_plan, avoid_incoming)) avoid_buf = avoid_incoming;

    const auto& pred = *pred_buf;
    const auto& rsk = *risk_buf;
    const auto& est = pred.own_est;
    const auto& fc = s->fault_ctrl;
    const auto& tele = *tele_buf;
    const auto& rplan = s->route_plan;
    const auto& rprog = pred.route_progress;

    std::lock_guard<std::mutex> lk(mu);
    json::Object root;
    root["runtime_platform"] = json::Value(platform::runtime_platform_name());
    root["genuine_qnx"] = json::Value(platform::is_genuine_qnx());
    root["supervisor_pid"] = json::Value(platform::current_pid());

    uint64_t now_ns = platform::monotonic_now_ns();
    double pred_age_ms = (pred.monotonic_ns > 0 && now_ns >= pred.monotonic_ns)
                             ? static_cast<double>(now_ns - pred.monotonic_ns) / 1e6
                             : 9999.0;
    bool stale = pred.reset_epoch != fc.reset_epoch || !live_timestamp_is_fresh(pred.monotonic_ns, now_ns) ||
        (pred.own_pred.validity_bits & ValidityBit::STALE_OUTPUT) != 0;
    if (stale || !pred.own_pred.valid || rsk.reset_epoch != pred.reset_epoch ||
        !live_timestamp_is_fresh(rsk.monotonic_ns, now_ns)) {
        risk_buf->target_count = 0;
    }
    if (stale || avoid_buf.reset_epoch != fc.reset_epoch) {
        avoid_buf.snapshot_valid = 0;
        avoid_buf.manoeuvre_active = 0;
        avoid_buf.emergency_action_active = 0;
        avoid_buf.returning_to_route = 0;
    }

    root["sim_time_s"] = json::Value(pred.sim_time_s);
    root["tick_seq"] = json::Value(pred.tick_seq);
    root["prediction_seq"] = json::Value(pred.prediction_seq);
    root["reset_epoch"] = json::Value(pred.reset_epoch);
    root["continuity_rmse_m"] = json::Value(pred.continuity_rmse_m);
    root["overall_continuity_rmse_m"] = json::Value(pred.overall_continuity_rmse_m);
    root["tier_switch_count"] = json::Value(pred.tier_switch_count);
    root["risk_oscillation_count"] = json::Value(rsk.risk_oscillation_count);
    root["encounter_oscillation_count"] = json::Value(rsk.encounter_oscillation_count);
    root["nav_mode"] = json::Value(nav_mode_str(pred.nav_mode));
    root["traffic_behavior"] = json::Value(traffic_behavior_str(fc.traffic_behavior));
    root["plan_cond_preview_enabled"] = json::Value(fc.enable_plan_conditioned_preview != 0);
    root["visibility"] = json::Value(vis_str(pred.visibility));
    root["waterway"] = json::Value(waterway_str(pred.waterway));
    EnvironmentPreset ep = (pred.tracked_vessel_count > 0) ? pred.env_preset : tele.env_preset;
    uint64_t wseed = (pred.tracked_vessel_count > 0) ? pred.world_seed : tele.world_seed;
    uint32_t sim_cnt = (pred.simulated_vessel_count > 0) ? pred.simulated_vessel_count : tele.simulated_vessel_count;
    uint32_t trk_cnt = (pred.tracked_vessel_count > 0) ? pred.tracked_vessel_count : tele.tracked_vessel_count;
    uint32_t mmg_cnt = (pred.tracked_vessel_count > 0) ? pred.mmg_active_count : tele.mmg_active_count;
    uint32_t swm_cnt = (pred.tracked_vessel_count > 0) ? pred.swarm_active_count : tele.swarm_active_count;
    uint32_t spw_cnt = (pred.spawn_events_total > 0) ? pred.spawn_events_total : tele.spawn_events_total;
    uint32_t dsp_cnt = (pred.despawn_events_total > 0) ? pred.despawn_events_total : tele.despawn_events_total;
    uint32_t dir_cnt = (pred.director_encounters_total > 0) ? pred.director_encounters_total : tele.director_encounters_total;
    uint32_t bg_cnt = std::min<uint32_t>(pred.bg_marker_count, static_cast<uint32_t>(kMaxBgMarkers));
    uint32_t rend_cnt = std::min<uint32_t>(pred.target_count, static_cast<uint32_t>(kMaxVessels)) + bg_cnt;

    root["env_preset"] = json::Value(MaritimeScenarioGenerator::environment_preset_name(ep));
    root["world_seed"] = json::Value(wseed);
    root["simulated_vessel_count"] = json::Value(sim_cnt);
    root["tracked_vessel_count"] = json::Value(trk_cnt);
    root["collision_evaluated_count"] = json::Value(rsk.target_count);
    root["collision_prediction_seq"] = json::Value(rsk.prediction_seq);
    root["mmg_active_count"] = json::Value(mmg_cnt);
    root["neural_active_count"] = json::Value(pred.neural_active_count);
    root["swarm_active_count"] = json::Value(swm_cnt);
    root["ui_rendered_count"] = json::Value(rend_cnt);
    root["spawn_events_total"] = json::Value(spw_cnt);
    root["despawn_events_total"] = json::Value(dsp_cnt);
    root["director_encounters_total"] = json::Value(dir_cnt);
    root["current_e"] = json::Value(tele.current_en[0]);
    root["current_n"] = json::Value(tele.current_en[1]);
    root["wind_e"] = json::Value(tele.wind_en[0]);
    root["wind_n"] = json::Value(tele.wind_en[1]);
    root["snapshot_ts_ms"] = json::Value(static_cast<double>(now_ns) / 1e6);
    root["prediction_mono_ms"] = json::Value(static_cast<double>(pred.monotonic_ns) / 1e6);
    root["prediction_age_ms"] = json::Value(pred_age_ms);
    root["stale_output"] = json::Value(stale);

    // Fault & scenario control state
    json::Object fobj;
    fobj["gnss_denied"] = json::Value(fc.gnss_denied != 0);
    fobj["gnss_corrupted"] = json::Value(fc.gnss_corrupted != 0);
    fobj["radar_denied"] = json::Value(fc.radar_denied != 0);
    fobj["neural_fault"] = json::Value(fc.neural_fault != 0);
    fobj["cpu_stress_active"] = json::Value(fc.cpu_stress_active != 0);
    fobj["telemetry_delay_active"] = json::Value(fc.telemetry_delay_active != 0);
    fobj["adaptive_scheduling_enabled"] = json::Value(fc.adaptive_scheduling_enabled != 0);
    fobj["restricted_visibility_active"] = json::Value(fc.restricted_visibility_active != 0);
    fobj["enable_plan_conditioned_preview"] = json::Value(fc.enable_plan_conditioned_preview != 0);
    fobj["nav_mode"] = json::Value(nav_mode_str(fc.nav_mode));
    fobj["traffic_behavior"] = json::Value(traffic_behavior_str(fc.traffic_behavior));
    fobj["helmfish_profile"] = json::Value(StrategicNavigator::profile_name(fc.helmfish_profile));
    fobj["helmfish_eco_enabled"] = json::Value(fc.helmfish_eco_enabled != 0);
    fobj["target_vessel_count"] = json::Value(fc.target_vessel_count);
    fobj["world_seed"] = json::Value(fc.world_seed);
    fobj["encounter_director_enabled"] = json::Value(fc.encounter_director_enabled != 0);
    fobj["swarm_enabled"] = json::Value(fc.swarm_enabled != 0);
    fobj["swarm_ratio_pct"] = json::Value(fc.swarm_ratio_pct);
    fobj["sim_speed_multiplier"] = json::Value(fc.sim_speed_multiplier);
    fobj["scenario_name"] = json::Value(fc.scenario_name);
    fobj["reset_epoch"] = json::Value(fc.reset_epoch);
    root["fault_controls"] = json::Value(std::move(fobj));

    // ECDIS Voyage Plan & Live Progress
    json::Object rp_obj;
    rp_obj["version"] = json::Value(rplan.version);
    rp_obj["name"] = json::Value(rplan.route_name);
    rp_obj["active"] = json::Value(rplan.active != 0);
    rp_obj["reversed"] = json::Value(rplan.reversed != 0);
    rp_obj["active_leg_idx"] = json::Value(rplan.active_leg_idx);
    json::Array wp_arr;
    for (uint32_t i = 0; i < rplan.waypoint_count && i < kMaxWaypoints; ++i) {
        const auto& wp = rplan.waypoints[i];
        json::Object wo;
        wo["id"] = json::Value(wp.id);
        wo["label"] = json::Value(wp.label);
        wo["e"] = json::Value(wp.east_m);
        wo["n"] = json::Value(wp.north_m);
        wo["speed_mps"] = json::Value(wp.planned_speed_mps);
        wo["turn_radius_m"] = json::Value(wp.turn_radius_m);
        wo["arrival_radius_m"] = json::Value(wp.arrival_radius_m);
        wo["xtd_limit_m"] = json::Value(wp.xtd_limit_m);
        wp_arr.push_back(json::Value(std::move(wo)));
    }
    rp_obj["waypoints"] = json::Value(std::move(wp_arr));
    root["route_plan"] = json::Value(std::move(rp_obj));

    json::Object pg_obj;
    pg_obj["active_leg_idx"] = json::Value(rprog.active_leg_idx);
    pg_obj["active_wp_id"] = json::Value(rprog.active_wp_id);
    pg_obj["active_wp_label"] = json::Value(rprog.active_wp_label);
    pg_obj["final_dest_label"] = json::Value(rprog.final_dest_label);
    pg_obj["leg_course_rad"] = json::Value(rprog.leg_course_rad);
    pg_obj["leg_length_m"] = json::Value(rprog.leg_length_m);
    pg_obj["along_track_m"] = json::Value(rprog.along_track_m);
    pg_obj["xtd_m"] = json::Value(rprog.cross_track_error_m);
    pg_obj["xtd_limit_m"] = json::Value(rprog.xtd_limit_m);
    pg_obj["dist_to_next_wp_m"] = json::Value(rprog.dist_to_next_wp_m);
    pg_obj["total_remaining_m"] = json::Value(rprog.total_remaining_m);
    pg_obj["progress_frac"] = json::Value(rprog.route_progress_frac);
    pg_obj["wo_e"] = json::Value(rprog.wheel_over_e);
    pg_obj["wo_n"] = json::Value(rprog.wheel_over_n);
    pg_obj["turn_radius_m"] = json::Value(rprog.turn_radius_m);
    pg_obj["arrival_radius_m"] = json::Value(rprog.arrival_radius_m);
    pg_obj["planned_speed_mps"] = json::Value(rprog.planned_speed_mps);
    pg_obj["eta_next_s"] = json::Value(rprog.eta_next_s);
    pg_obj["eta_dest_s"] = json::Value(rprog.eta_dest_s);
    pg_obj["heading_setpoint_rad"] = json::Value(rprog.heading_setpoint_rad);
    pg_obj["route_completed"] = json::Value(rprog.route_completed != 0);
    pg_obj["xtd_exceeded"] = json::Value(rprog.xtd_exceeded != 0);
    pg_obj["exp_avoidance_active"] = json::Value(rprog.exp_avoidance_active != 0);
    pg_obj["returning_to_route"] = json::Value(rprog.returning_to_route != 0);
    root["route_progress"] = json::Value(std::move(pg_obj));

    // Experimental Simulation-Only Candidate Manoeuvre Plan (NEVER merged into own_pred!)
    json::Object exp_obj;
    exp_obj["enabled"] = json::Value(avoid_buf.experimental_enabled != 0);
    exp_obj["plan_id"] = json::Value(avoid_buf.plan_id);
    exp_obj["plan_generation"] = json::Value(avoid_buf.plan_generation);
    exp_obj["state_snapshot_id"] = json::Value(avoid_buf.state_snapshot_id);
    exp_obj["source_sim_time_s"] = json::Value(avoid_buf.source_sim_time_s);
    exp_obj["snapshot_valid"] = json::Value(avoid_buf.snapshot_valid != 0);
    exp_obj["heading_mode"] = json::Value(heading_ref_mode_name(avoid_buf.active_heading_mode));
    exp_obj["ref_heading_rad"] = json::Value(avoid_buf.ref_heading_rad);
    exp_obj["recovery_feasible"] = json::Value(avoid_buf.recovery_feasible != 0);
    exp_obj["corridor_exceeded"] = json::Value(avoid_buf.corridor_exceeded != 0);
    exp_obj["search_budget_exhausted"] = json::Value(avoid_buf.search_budget_exhausted != 0);
    exp_obj["intercept_e_m"] = json::Value(avoid_buf.intercept_e_m);
    exp_obj["intercept_n_m"] = json::Value(avoid_buf.intercept_n_m);
    exp_obj["max_route_deviation_m"] = json::Value(avoid_buf.max_route_deviation_m);
    exp_obj["expected_recovery_time_s"] = json::Value(avoid_buf.expected_recovery_time_s);
    exp_obj["state"] = json::Value(StrategicNavigator::state_name(avoid_buf.avoidance_state));
    exp_obj["search_profile"] = json::Value(StrategicNavigator::profile_name(avoid_buf.search_profile));
    exp_obj["termination_reason"] = json::Value(StrategicNavigator::termination_name(avoid_buf.termination_reason));
    exp_obj["manoeuvre_active"] = json::Value(avoid_buf.manoeuvre_active != 0);
    exp_obj["infeasible"] = json::Value(avoid_buf.infeasible != 0);
    exp_obj["emergency_action_active"] = json::Value(avoid_buf.emergency_action_active != 0);
    exp_obj["conflicting_obligations"] = json::Value(avoid_buf.conflicting_obligations != 0);
    exp_obj["speed_reduction"] = json::Value(avoid_buf.speed_reduction_selected != 0);
    exp_obj["returning_to_route"] = json::Value(avoid_buf.returning_to_route != 0);
    exp_obj["segment_count"] = json::Value(avoid_buf.segment_count);
    exp_obj["current_segment_idx"] = json::Value(avoid_buf.current_segment_idx);
    exp_obj["requested_depth"] = json::Value(avoid_buf.requested_depth);
    exp_obj["completed_depth"] = json::Value(avoid_buf.completed_depth);
    exp_obj["beam_width_used"] = json::Value(avoid_buf.beam_width_used);
    exp_obj["refinement_level"] = json::Value(avoid_buf.refinement_level);
    exp_obj["relevant_target_count"] = json::Value(avoid_buf.relevant_target_count);
    exp_obj["escape_corridor_count"] = json::Value(avoid_buf.escape_corridor_count);
    exp_obj["candidates_generated"] = json::Value(avoid_buf.candidates_generated);
    exp_obj["candidates_rejected"] = json::Value(avoid_buf.candidates_rejected);
    exp_obj["completed_rollouts"] = json::Value(avoid_buf.completed_rollouts);
    exp_obj["course_offset_deg"] = json::Value(avoid_buf.course_offset_rad * (180.0 / kPi));
    exp_obj["speed_scale"] = json::Value(avoid_buf.speed_scale);
    exp_obj["cmd_heading_rad"] = json::Value(avoid_buf.cmd_heading_rad);
    exp_obj["cmd_speed_mps"] = json::Value(avoid_buf.cmd_speed_mps);
    exp_obj["min_cpa_m"] = json::Value(avoid_buf.min_predicted_cpa_m);
    exp_obj["min_hull_clearance_m"] = json::Value(avoid_buf.min_hull_clearance_m);
    exp_obj["no_action_cpa_m"] = json::Value(avoid_buf.no_action_cpa_m);
    exp_obj["worst_hyp_cpa_m"] = json::Value(avoid_buf.worst_hypothesis_cpa_m);
    exp_obj["secondary_risk_score"] = json::Value(avoid_buf.secondary_risk_score);
    exp_obj["remaining_manoeuvrability"] = json::Value(avoid_buf.remaining_manoeuvrability);
    exp_obj["entrapment_risk"] = json::Value(avoid_buf.entrapment_risk);
    exp_obj["horizon_s"] = json::Value(avoid_buf.horizon_s);
    exp_obj["search_us"] = json::Value(avoid_buf.search_us);
    exp_obj["search_budget_us"] = json::Value(avoid_buf.search_budget_us);
    exp_obj["segment_elapsed_s"] = json::Value(avoid_buf.segment_elapsed_s);
    exp_obj["segment_remaining_s"] = json::Value(avoid_buf.segment_remaining_s);
    exp_obj["nodes_evaluated"] = json::Value(avoid_buf.nodes_evaluated);
    exp_obj["replan_count"] = json::Value(avoid_buf.replan_count);
    exp_obj["plan_switch_count"] = json::Value(avoid_buf.plan_switch_count);
    exp_obj["unnecessary_interventions"] = json::Value(avoid_buf.unnecessary_interventions);
    exp_obj["replan_reason"] = json::Value(avoid_buf.replan_reason);
    exp_obj["diagnostic_text"] = json::Value(avoid_buf.diagnostic_text);
    exp_obj["pv_text"] = json::Value(avoid_buf.pv_text);
    exp_obj["blocking_target_id"] = json::Value(avoid_buf.blocking_target_id);
    exp_obj["summary"] = json::Value(avoid_buf.summary_text);
    // Read-only anytime incumbent-challenger telemetry (display diagnostics only)
    static constexpr const char* kStratNames[6] = {"NONE", "COURSE", "SPEED", "MULTISTAGE", "RECOVERY", "NOMINAL"};
    uint8_t c_idx = (avoid_buf.challenger_strategy <= 5) ? avoid_buf.challenger_strategy : 0;
    exp_obj["incumbent_age_s"] = json::Value(avoid_buf.incumbent_age_s);
    exp_obj["incumbent_score"] = json::Value(avoid_buf.incumbent_score);
    exp_obj["best_challenger_score"] = json::Value(avoid_buf.best_challenger_score);
    exp_obj["best_challenger_cpa_m"] = json::Value(avoid_buf.best_challenger_cpa_m);
    exp_obj["best_challenger_max_xte_m"] = json::Value(avoid_buf.best_challenger_max_xte_m);
    exp_obj["best_challenger_recovery_s"] = json::Value(avoid_buf.best_challenger_recovery_s);
    exp_obj["best_challenger_offset_deg"] = json::Value(avoid_buf.best_challenger_offset_rad * (180.0 / kPi));
    exp_obj["best_challenger_speed_mps"] = json::Value(avoid_buf.best_challenger_speed_mps);
    exp_obj["challenger_count"] = json::Value(avoid_buf.challenger_count);
    exp_obj["challenger_strategy"] = json::Value(kStratNames[c_idx]);
    exp_obj["challenger_accepted"] = json::Value(avoid_buf.challenger_accepted != 0);
    exp_obj["safety_margin_satisfied"] = json::Value(avoid_buf.safety_margin_satisfied != 0);
    exp_obj["challenger_reason"] = json::Value(avoid_buf.challenger_reason);
    exp_obj["maintain_reason"] = json::Value(avoid_buf.maintain_reason);
    {
        json::Object se;
        se["course"] = json::Value(avoid_buf.strategy_evals[0]);
        se["speed"] = json::Value(avoid_buf.strategy_evals[1]);
        se["multistage"] = json::Value(avoid_buf.strategy_evals[2]);
        se["recovery"] = json::Value(avoid_buf.strategy_evals[3]);
        se["nominal"] = json::Value(avoid_buf.strategy_evals[4]);
        exp_obj["strategy_evals"] = json::Value(std::move(se));
    }
    json::Array segs_arr;
    for (uint8_t si = 0; si < avoid_buf.segment_count && si < kMaxPlanSegments; ++si) {
        const auto& sg = avoid_buf.segments[si];
        json::Object so;
        so["course_offset_deg"] = json::Value(sg.course_offset_rad * (180.0 / kPi));
        so["abs_heading_rad"] = json::Value(sg.abs_heading_rad);
        so["ref_heading_rad"] = json::Value(sg.ref_heading_rad);
        so["heading_mode"] = json::Value(heading_ref_mode_name(sg.heading_mode));
        so["use_abs_heading"] = json::Value(sg.use_abs_heading != 0);
        so["speed_mps"] = json::Value(sg.speed_mps);
        so["duration_s"] = json::Value(sg.duration_s);
        so["action_kind"] = json::Value(sg.action_kind);
        so["completed"] = json::Value(sg.completed != 0);
        segs_arr.push_back(json::Value(std::move(so)));
    }
    exp_obj["segments"] = json::Value(std::move(segs_arr));
    json::Array corr_arr;
    for (int ci = 0; ci < kMaxCorridorOverlays; ++ci) {
        const auto& c = avoid_buf.corridors[ci];
        if (c.width_deg <= 0.1) continue;
        json::Object co;
        co["bearing_rel_rad"] = json::Value(c.bearing_rel_rad);
        co["abs_bearing_rad"] = json::Value(c.abs_bearing_rad);
        co["width_deg"] = json::Value(c.width_deg);
        co["start_t_s"] = json::Value(c.start_t_s);
        co["open_until_s"] = json::Value(c.open_until_s);
        co["clear_dist_m"] = json::Value(c.clear_dist_m);
        co["reachable"] = json::Value(c.reachable != 0);
        co["selected"] = json::Value(c.selected != 0);
        corr_arr.push_back(json::Value(std::move(co)));
    }
    exp_obj["corridors"] = json::Value(std::move(corr_arr));
    json::Array alt_arr;
    for (int ai = 0; ai < kMaxAltContinuations; ++ai) {
        const auto& al = avoid_buf.alt_plans[ai];
        if (!al.valid) continue;
        json::Object ao;
        ao["min_cpa_m"] = json::Value(al.min_cpa_m);
        ao["score"] = json::Value(al.score);
        ao["pv_short"] = json::Value(al.pv_short);
        json::Array ap;
        for (int pt_i = 0; pt_i < kAltPts; ++pt_i) {
            if (al.t[pt_i] <= 0.0) continue;
            json::Object po;
            po["t"] = json::Value(al.t[pt_i]);
            po["e"] = json::Value(al.e[pt_i]);
            po["n"] = json::Value(al.n[pt_i]);
            ap.push_back(json::Value(std::move(po)));
        }
        ao["trajectory"] = json::Value(std::move(ap));
        alt_arr.push_back(json::Value(std::move(ao)));
    }
    exp_obj["alt_plans"] = json::Value(std::move(alt_arr));
    json::Array cand_pts;
    if (avoid_buf.experimental_enabled) {
        for (int k = 0; k < CandidateManoeuvrePlan::kCandPts; ++k) {
            if (avoid_buf.cand_t[k] <= 0.0) continue;
            json::Object pt;
            pt["t"] = json::Value(avoid_buf.cand_t[k]);
            pt["e"] = json::Value(avoid_buf.cand_e[k]);
            pt["n"] = json::Value(avoid_buf.cand_n[k]);
            cand_pts.push_back(json::Value(std::move(pt)));
        }
    }
    exp_obj["trajectory"] = json::Value(std::move(cand_pts));
    root["experimental_plan"] = json::Value(std::move(exp_obj));
    HelmfishWorkStatus hw;
    const bool work_fresh = s->helmfish_work.read(hw) && live_timestamp_is_fresh(hw.monotonic_ns, now_ns) &&
        hw.reset_epoch == fc.reset_epoch && hw.control_seq == fc.helmfish_control_seq;
    const bool strategic_requested = fc.nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    const bool strategic_enabled = strategic_requested && work_fresh && !stale && hw.enabled;
    const bool eco_requested = fc.helmfish_eco_enabled != 0;
    const bool plan_available = strategic_enabled && avoid_buf.snapshot_valid;
    const bool eco_active = eco_requested && plan_available && hw.active;
    const char* effective_search = !strategic_requested ? "DISABLED"
        : (!plan_available ? "WAITING" : StrategicNavigator::profile_name(avoid_buf.search_profile));
    json::Object helmfish;
    helmfish["requested_profile"] = json::Value(StrategicNavigator::profile_name(fc.helmfish_profile));
    helmfish["effective_profile"] = json::Value(eco_active ? "ECO" : effective_search);
    helmfish["effective_search_profile"] = json::Value(effective_search);
    helmfish["enabled"] = json::Value(strategic_enabled);
    helmfish["eco_requested"] = json::Value(eco_requested);
    helmfish["eco_eligible"] = json::Value(strategic_enabled && eco_requested && hw.eligible);
    helmfish["eco_active"] = json::Value(eco_active);
    helmfish["reason"] = json::Value(eco_reason_name(!strategic_requested ? EcoReason::DISABLED
        : (!strategic_enabled ? EcoReason::INVALID_INPUT : hw.reason)));
    helmfish["last_transition"] = json::Value(eco_reason_name(hw.last_transition));
    helmfish["searches_executed"] = json::Value(hw.searches_executed);
    helmfish["searches_avoided"] = json::Value(hw.searches_avoided);
    helmfish["plan_reuses"] = json::Value(hw.plan_reuses);
    helmfish["plan_invalidations"] = json::Value(hw.plan_invalidations);
    helmfish["safety_overrides"] = json::Value(hw.safety_overrides);
    helmfish["discarded_results"] = json::Value(hw.stale_results);
    helmfish["last_execution_us"] = json::Value(hw.last_wall_us);
    helmfish["p95_execution_us"] = json::Value(hw.wall_p95_us);
    helmfish["planner_cpu_ms"] = hw.planner_cpu_samples
        ? json::Value(static_cast<double>(hw.planner_cpu_ns) / 1e6) : json::Value{};
    helmfish["eco_gate_cpu_ms"] = hw.gate_cpu_samples
        ? json::Value(static_cast<double>(hw.gate_cpu_ns) / 1e6) : json::Value{};
    helmfish["planner_cpu_cycles"] = json::Value(hw.planner_cpu_cycles);
    helmfish["eco_gate_cpu_cycles"] = json::Value(hw.gate_cpu_cycles);
    // Sampled CPU cost difference between a verified monitor call and a cached check.
    helmfish["sampled_cpu_delta_us"] = hw.verified_monitor_samples && hw.reuse_gate_samples && hw.verified_monitor_cpu_ns
        ? json::Value((static_cast<double>(hw.verified_monitor_cpu_ns) / hw.verified_monitor_samples -
                       static_cast<double>(hw.reuse_gate_cpu_ns) / hw.reuse_gate_samples) / 1e3)
        : json::Value{};
    helmfish["sampled_cpu_delta_cycles"] = hw.verified_monitor_cycle_samples && hw.reuse_gate_cycle_samples
        ? json::Value(static_cast<double>(hw.verified_monitor_cycles) / hw.verified_monitor_cycle_samples -
                      static_cast<double>(hw.reuse_gate_cycles) / hw.reuse_gate_cycle_samples)
        : json::Value{};
    root["helmfish"] = json::Value(std::move(helmfish));

    // Ownship estimated state & validity
    auto v_en = body_to_earth_vel({est.state9[3], est.state9[4]}, est.state9[2]);
    double sog = std::hypot(v_en[0], v_en[1]);
    double cog = wrap_pi(std::atan2(v_en[0], v_en[1]));
    double pos_std_m = std::sqrt(std::max(0.0, 0.5 * (est.pos_cov_2x2[0] + est.pos_cov_2x2[3])));

    json::Object own;
    own["e"] = json::Value(est.state9[0]);
    own["n"] = json::Value(est.state9[1]);
    own["psi"] = json::Value(est.state9[2]);
    own["u"] = json::Value(est.state9[3]);
    own["v"] = json::Value(est.state9[4]);
    own["r"] = json::Value(est.state9[5]);
    own["sog"] = json::Value(sog);
    own["cog"] = json::Value(cog);
    own["rps"] = json::Value(est.actuators[1]);
    own["az_l"] = json::Value(est.actuators[2]);
    own["az_r"] = json::Value(est.actuators[3]);
    own["control_leg"] = json::Value(pred.control_leg);
    own["d_u"] = json::Value(est.state9[6]);
    own["d_v"] = json::Value(est.state9[7]);
    own["d_r"] = json::Value(est.state9[8]);
    own["uncertainty_scale"] = json::Value(est.uncertainty_scale);
    own["pos_std_m"] = json::Value(pos_std_m);
    own["est_cov_xx"] = json::Value(est.pos_cov_2x2[0]);
    own["est_cov_xy"] = json::Value(est.pos_cov_2x2[1]);
    own["est_cov_yy"] = json::Value(est.pos_cov_2x2[3]);
    own["prediction_valid"] = json::Value(pred.own_pred.valid != 0);
    own["model_tier"] = json::Value(tier_str(pred.own_pred.tier_used));
    own["dominant_tier"] = json::Value(tier_str(pred.own_pred.dominant_contributor));
    own["configured_model"] = json::Value(pred.own_pred.configured_model);
    own["requested_model"] = json::Value(pred.own_pred.requested_model);
    own["executed_model"] = json::Value(pred.own_pred.executed_model);
    own["actual_contributing_model"] = json::Value(pred.own_pred.actual_contributing_model);
    own["fallback_model"] = json::Value(pred.own_pred.fallback_model);
    own["degradation_reason"] = json::Value(pred.own_pred.degradation_reason);
    own["neural_gate_weight"] = json::Value(pred.own_pred.neural_gate_weight);
    own["validity_bits"] = json::Value(pred.own_pred.validity_bits);
    own["ood_dk"] = json::Value(pred.own_pred.ood_dk);
    own["ood_gate"] = json::Value(pred.own_pred.ood_gate);
    own["ood_abstain"] = json::Value(pred.own_pred.ood_abstain != 0);

    json::Object stev;
    stev["valid"] = json::Value(pred.own_pred.steering_intent.valid != 0);
    stev["onset_prob"] = json::Value(pred.own_pred.steering_intent.onset_prob);
    stev["time_to_onset_s"] = json::Value(pred.own_pred.steering_intent.time_to_onset_s);
    stev["magnitude_deg"] = json::Value(pred.own_pred.steering_intent.magnitude_rad * (180.0 / kPi));
    stev["duration_frac"] = json::Value(pred.own_pred.steering_intent.duration_frac);
    stev["dir_port_prob"] = json::Value(pred.own_pred.steering_intent.dir_port_prob);
    stev["dir_steady_prob"] = json::Value(pred.own_pred.steering_intent.dir_steady_prob);
    stev["dir_stbd_prob"] = json::Value(pred.own_pred.steering_intent.dir_stbd_prob);
    own["steering_intent"] = json::Value(std::move(stev));

    json::Object b3s;
    b3s["cv"] = json::Value(pred.own_pred.b3_model_shares[0]);
    b3s["ctrv"] = json::Value(pred.own_pred.b3_model_shares[1]);
    b3s["cacc"] = json::Value(pred.own_pred.b3_model_shares[2]);
    b3s["physics"] = json::Value(pred.own_pred.b3_model_shares[3]);
    b3s["ph_v3"] = json::Value(pred.own_pred.b3_model_shares[4]);
    b3s["ph_v4"] = json::Value(pred.own_pred.b3_model_shares[4]);
    own["b3_shares"] = json::Value(std::move(b3s));

    // Ground truth + raw sensor measurement for transparent scientific comparison
    json::Object tr;
    tr["e"] = json::Value(pred.own_truth[0]);
    tr["n"] = json::Value(pred.own_truth[1]);
    tr["psi"] = json::Value(pred.own_truth[2]);
    tr["u"] = json::Value(pred.own_truth[3]);
    tr["v"] = json::Value(pred.own_truth[4]);
    tr["r"] = json::Value(pred.own_truth[5]);
    own["truth"] = json::Value(std::move(tr));

    json::Object rgnss;
    rgnss["valid"] = json::Value(pred.raw_gnss_valid != 0);
    rgnss["e"] = json::Value(pred.raw_gnss_pos[0]);
    rgnss["n"] = json::Value(pred.raw_gnss_pos[1]);
    own["raw_gnss"] = json::Value(std::move(rgnss));

    std::string op_mode = "NOMINAL_HYBRID";
    if (stale || pred.own_pred.valid == 0) op_mode = "STALE_INVALID";
    else if (pred.own_pred.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) op_mode = "DEGRADED_PHYSICS_FALLBACK";
    else if (est.health.gnss_denied_mode) op_mode = "DEGRADED_GNSS_DENIED_RADAR_DR";
    else if (est.health.gnss_corrupted_active || est.health.sensor_disagreement) op_mode = "DEGRADED_GNSS_QUARANTINED";
    else if (pred.own_pred.ood_abstain) op_mode = "OOD_CONSERVATIVE_PHYSICS";
    else if (pred.own_pred.tier_used == PredictionTier::TIER1_KINEMATIC_CTRV) op_mode = "WARMUP_KINEMATIC_CTRV";
    else if (pred.own_pred.tier_used == PredictionTier::TIER0_KINEMATIC_CV) op_mode = "WARMUP_KINEMATIC_CV";
    else if (pred.own_pred.tier_used == PredictionTier::TIER2_COARSE_PHYSICS_MMG ||
             pred.own_pred.tier_used == PredictionTier::TIER3_CALIBRATED_PHYSICS) op_mode = "DEGRADED_PHYSICS_FALLBACK";
    root["operational_mode"] = json::Value(op_mode);

    // Rich ownship trajectory ONLY when prediction is genuinely valid and non-stale
    static constexpr int kOwnIdx[] = {0, 1, 2, 4, 6, 9, 11, 14, 17, 19, 23, 29, 35, 41, 47, 53, 59, 69, 79, 89, 99, 109, 119};
    json::Array own_traj;
    if (pred.own_pred.valid && !stale) {
        for (int s_idx : kOwnIdx) {
            json::Object pt;
            pt["t"] = json::Value(s_idx + 1);
            pt["e"] = json::Value(pred.own_pred.trajectory[s_idx * 6 + 0]);
            pt["n"] = json::Value(pred.own_pred.trajectory[s_idx * 6 + 1]);
            pt["psi"] = json::Value(pred.own_pred.trajectory[s_idx * 6 + 2]);
            pt["a"] = json::Value(pred.own_pred.ellipses_p3[s_idx].semi_major_m);
            pt["b"] = json::Value(pred.own_pred.ellipses_p3[s_idx].semi_minor_m);
            pt["ang"] = json::Value(pred.own_pred.ellipses_p3[s_idx].angle_rad);
            pt["p3"] = json::Value(pred.own_pred.p3_radii[s_idx]);
            pt["cov_xx"] = json::Value(pred.own_pred.cov_xy[s_idx * 4 + 0]);
            pt["cov_xy"] = json::Value(pred.own_pred.cov_xy[s_idx * 4 + 1]);
            pt["cov_yy"] = json::Value(pred.own_pred.cov_xy[s_idx * 4 + 3]);
            own_traj.push_back(json::Value(std::move(pt)));
        }
    }
    own["trajectory"] = json::Value(std::move(own_traj));

    if (pred.has_layer_trajs && pred.own_pred.valid && !stale) {
        static constexpr int kLayerIdx[] = {4, 9, 14, 19, 29, 44, 59, 74, 89, 104, 119};
        json::Object layers;
        layers["cv"] = json::Value(traj_subset_json(pred.own_cv_traj, kLayerIdx, 11));
        layers["ctrv"] = json::Value(traj_subset_json(pred.own_ctrv_traj, kLayerIdx, 11));
        layers["physics"] = json::Value(traj_subset_json(pred.own_physics_traj, kLayerIdx, 11));
        layers["hybrid_raw"] = json::Value(traj_subset_json(pred.own_hybrid_raw_traj, kLayerIdx, 11));
        if (pred.has_plan_cond_traj) {
            layers["plan_cond"] = json::Value(traj_subset_json(pred.own_plan_cond_traj, kLayerIdx, 11));
        }
        own["layers"] = json::Value(std::move(layers));
    }
    root["ownship"] = json::Value(std::move(own));

    // Sensor health
    json::Object sh;
    sh["gnss_available"] = json::Value(est.health.gnss_available != 0);
    sh["radar_available"] = json::Value(est.health.radar_available != 0);
    sh["gnss_denied_mode"] = json::Value(est.health.gnss_denied_mode != 0);
    sh["gnss_corrupted_active"] = json::Value(est.health.gnss_corrupted_active != 0);
    sh["sensor_disagreement"] = json::Value(est.health.sensor_disagreement != 0);
    sh["do_surge_saturated"] = json::Value(est.health.do_surge_saturated != 0);
    sh["do_sway_saturated"] = json::Value(est.health.do_sway_saturated != 0);
    sh["do_yaw_saturated"] = json::Value(est.health.do_yaw_saturated != 0);
    sh["gnss_reliability"] = json::Value(est.health.gnss_reliability);
    sh["radar_reliability"] = json::Value(est.health.radar_reliability);
    sh["gyro_reliability"] = json::Value(est.health.gyro_reliability);
    sh["log_reliability"] = json::Value(est.health.log_reliability);
    sh["gnss_nis"] = json::Value(est.health.gnss_nis);
    sh["radar_nis"] = json::Value(est.health.radar_nis);
    sh["vel_disagreement_mps"] = json::Value(est.health.vel_disagreement_mps);
    sh["radar_fixes_accepted"] = json::Value(est.health.radar_fixes_accepted);
    sh["gnss_rejected_count"] = json::Value(est.health.gnss_rejected_count);
    root["sensor_health"] = json::Value(std::move(sh));

    // Coastal landmarks
    json::Array lms;
    for (uint32_t i = 0; i < tele.landmark_count && i < kMaxLandmarks; ++i) {
        json::Object lo;
        lo["label"] = json::Value(tele.landmarks[i].label);
        lo["e"] = json::Value(tele.landmarks[i].east_m);
        lo["n"] = json::Value(tele.landmarks[i].north_m);
        lo["racon"] = json::Value(std::string(1, tele.landmarks[i].racon_code ? tele.landmarks[i].racon_code : 'X'));
        lms.push_back(json::Value(std::move(lo)));
    }
    root["landmarks"] = json::Value(std::move(lms));

    // Surrounding vessels + collision risk + smooth multi-point trajectories + COLREG attribution
    static constexpr int kTgtFullIdx[] = {2, 6, 14, 29, 44, 59, 89, 119};
    static constexpr int kTgtLightIdx[] = {5, 14, 29, 59, 119};
    bool light_traj = (pred.target_count > 48);

    uint32_t crit_cnt = 0, high_cnt = 0, gw_cnt = 0, so_cnt = 0, bo_cnt = 0, ho_cnt = 0, perm_cnt = 0, emerg_cnt = 0;

    json::Array tgts;
    for (uint32_t i = 0; i < pred.target_count && i < kMaxVessels; ++i) {
        const auto& tv = pred.targets[i];
        const auto& tp = pred.target_preds[i];
        json::Object to;
        to["id"] = json::Value(tv.vessel_id);
        to["name"] = json::Value(tv.name);
        to["e"] = json::Value(tv.state[0]);
        to["n"] = json::Value(tv.state[1]);
        to["psi"] = json::Value(tv.state[2]);
        to["u"] = json::Value(tv.state[3]);
        to["r"] = json::Value(tv.state[5]);
        to["sog"] = json::Value(tv.sog_mps);
        to["cog"] = json::Value(tv.cog_rad);
        to["loa"] = json::Value(tv.loa_m);
        to["beam"] = json::Value(tv.beam_m);
        to["vessel_class"] = json::Value(vessel_class_str(tv.vessel_class));
        to["nav_status"] = json::Value(nav_status_str(tv.nav_status));
        to["archetype"] = json::Value(MaritimeScenarioGenerator::archetype_name(tv.archetype));
        to["behavior_policy"] = json::Value(MaritimeScenarioGenerator::policy_name(tv.behavior_policy));
        to["is_swarm"] = json::Value(tv.is_swarm != 0);
        to["sim_fidelity"] = json::Value(tv.sim_fidelity);
        to["pos_std_m"] = json::Value(tv.pos_std_m);
        to["ts_s"] = json::Value(tv.timestamp_s);
        to["model_tier"] = json::Value(tier_str(tp.tier_used));
        to["risk_tier"] = json::Value(risk_str(tp.risk_tier));
        to["pred_seq"] = json::Value(tp.prediction_seq);
        to["freshness_age_s"] = json::Value(tp.freshness_age_s);
        to["eval_hz"] = json::Value(tp.eval_cadence_hz);
        to["is_shifted_cache"] = json::Value(tp.is_shifted_cache != 0);

        for (uint32_t r_i = 0; r_i < rsk.target_count; ++r_i) {
            if (rsk.risks[r_i].target_id == tv.vessel_id) {
                const auto& rk = rsk.risks[r_i];
                to["encounter"] = json::Value(encounter_str(rk.encounter));
                to["own_role"] = json::Value(ColregEngine::role_name(rk.own_role));
                to["tgt_role"] = json::Value(ColregEngine::role_name(rk.tgt_role));
                to["phase"] = json::Value(ColregEngine::phase_name(rk.phase));
                to["rules"] = json::Value(ColregEngine::rules_summary(rk.colreg_rule_mask));
                to["confidence"] = json::Value(rk.classification_confidence);
                to["range_m"] = json::Value(rk.range_now_m);
                to["brg_rel_rad"] = json::Value(rk.bearing_rel_rad);
                to["brg_rate_rps"] = json::Value(rk.bearing_rate_rps);
                to["tgt_aspect_rad"] = json::Value(rk.tgt_aspect_rad);
                to["closing_mps"] = json::Value(rk.closing_speed_mps);
                to["linear_cpa_m"] = json::Value(rk.linear_cpa_m);
                to["linear_tcpa_s"] = json::Value(rk.linear_tcpa_s);
                to["nonlinear_cpa_m"] = json::Value(rk.nonlinear_cpa_m);
                to["nonlinear_tcpa_s"] = json::Value(rk.nonlinear_tcpa_s);
                to["own_cpa_e"] = json::Value(rk.own_cpa_e);
                to["own_cpa_n"] = json::Value(rk.own_cpa_n);
                to["tgt_cpa_e"] = json::Value(rk.tgt_cpa_e);
                to["tgt_cpa_n"] = json::Value(rk.tgt_cpa_n);
                to["cpa_unc_m"] = json::Value(rk.cpa_uncertainty_m);
                to["intrusion_prob"] = json::Value(rk.domain_intrusion_prob);
                to["breach"] = json::Value(rk.domain_breach_predicted != 0);
                to["risk_score"] = json::Value(rk.risk_score);
                to["risk_tier"] = json::Value(risk_str(rk.risk_tier));
                to["latched_overtaking"] = json::Value(rk.latched_overtaking != 0);
                to["intervention_permitted"] = json::Value(rk.intervention_permitted != 0);
                to["intervention_required"] = json::Value(rk.intervention_required != 0);
                to["tgt_manoeuvre_obs"] = json::Value(rk.target_manoeuvre_observed != 0);
                to["ais_uncertain"] = json::Value(rk.ais_uncertain != 0);
                to["reason"] = json::Value(rk.reason_text);
                to["limitations"] = json::Value(rk.limitations_text);

                if (rk.risk_tier == RiskTier::CRITICAL) ++crit_cnt;
                else if (rk.risk_tier == RiskTier::HIGH) ++high_cnt;
                if (rk.own_role == ColregRole::GIVE_WAY || rk.own_role == ColregRole::UNCERTAIN_CONSERVATIVE) ++gw_cnt;
                else if (rk.own_role == ColregRole::STAND_ON) ++so_cnt;
                if (rk.encounter == EncounterType::BEING_OVERTAKEN) ++bo_cnt;
                if (rk.encounter == EncounterType::HEAD_ON) ++ho_cnt;
                if (rk.intervention_permitted) ++perm_cnt;
                if (rk.intervention_required) ++emerg_cnt;
                break;
            }
        }

        const int* tidx = (light_traj && tp.risk_tier != RiskTier::CRITICAL && tp.risk_tier != RiskTier::HIGH)
                              ? kTgtLightIdx
                              : kTgtFullIdx;
        size_t n_tidx = (tidx == kTgtLightIdx) ? 5 : 8;
        json::Array t_traj;
        if (tp.valid && !stale) {
            for (size_t k = 0; k < n_tidx; ++k) {
                int s_idx = tidx[k];
                json::Object pt;
                pt["t"] = json::Value(s_idx + 1);
                pt["e"] = json::Value(tp.trajectory[s_idx * 6 + 0]);
                pt["n"] = json::Value(tp.trajectory[s_idx * 6 + 1]);
                pt["a"] = json::Value(tp.ellipses_p3[s_idx].semi_major_m);
                t_traj.push_back(json::Value(std::move(pt)));
            }
        }
        to["trajectory"] = json::Value(std::move(t_traj));
        tgts.push_back(json::Value(std::move(to)));
    }
    root["targets"] = json::Value(std::move(tgts));

    // Compact background markers for regional Shadow Clone Jutsu radar view ([east, north, psi, archetype, is_swarm])
    json::Array bg_arr;
    for (uint32_t b = 0; b < pred.bg_marker_count && b < static_cast<uint32_t>(kMaxBgMarkers); ++b) {
        const auto& m = pred.bg_markers[b];
        json::Array row;
        row.push_back(json::Value(static_cast<double>(m.east_m)));
        row.push_back(json::Value(static_cast<double>(m.north_m)));
        row.push_back(json::Value(static_cast<double>(m.psi_rad)));
        row.push_back(json::Value(static_cast<int>(m.archetype)));
        row.push_back(json::Value(m.is_swarm != 0 ? 1 : 0));
        bg_arr.push_back(json::Value(std::move(row)));
    }
    root["bg_markers"] = json::Value(std::move(bg_arr));

    json::Object eov;
    eov["critical"] = json::Value(crit_cnt);
    eov["high"] = json::Value(high_cnt);
    eov["give_way"] = json::Value(gw_cnt);
    eov["stand_on"] = json::Value(so_cnt);
    eov["being_overtaken"] = json::Value(bo_cnt);
    eov["head_on"] = json::Value(ho_cnt);
    eov["intervention_permitted"] = json::Value(perm_cnt);
    eov["emergency_required"] = json::Value(emerg_cnt);
    root["encounter_overview"] = json::Value(std::move(eov));

    // Process topology & distinct recovery latency breakdown
    std::array<SupervisedProcessInfo, 5> topology{};
    {
        std::lock_guard lock(topology_mu);
        std::copy(std::begin(procs), std::end(procs), topology.begin());
    }
    json::Array parr;
    for (const auto& p : topology) {
        int sid = static_cast<int>(p.id);
        const auto& hb = s->heartbeats[sid];
        json::Object po;
        po["name"] = json::Value(p.name);
        po["pid"] = json::Value(p.handle.pid);
        po["alive"] = json::Value(p.alive);
        po["service_ready"] = json::Value(p.service_ready && hb.service_ready != 0);
        po["valid_output_restored"] = json::Value(p.valid_output_restored);
        po["rt_priority"] = json::Value(p.rt_priority);
        po["restarts"] = json::Value(p.restart_count);
#ifdef NEREUS_PLATFORM_WINDOWS
        po["exit_code"] = json::Value(p.handle.exit_code);
        po["launch_error"] = json::Value(p.handle.launch_error);
#endif
        po["last_spawn_ms"] = json::Value(p.last_spawn_ms);
        po["last_ready_ms"] = json::Value(p.last_ready_ms);
        po["last_recovery_ms"] = json::Value(p.last_recovery_ms);
        po["cycles"] = json::Value(hb.cycles_completed);
        po["degraded"] = json::Value(hb.degraded != 0);
        po["timing"] = timing_to_json(hb.timing);
        parr.push_back(json::Value(std::move(po)));
    }
    root["processes"] = json::Value(std::move(parr));
#ifdef NEREUS_PLATFORM_WINDOWS
    const auto service = ipc::neural_service_status(s->neural_process, s->neural_model);
    ipc::NeuralMetrics metrics;
    s->neural_metrics.read(metrics);
    ipc::NeuralServiceTiming timing;
    if (!s->neural_service_timing.read(timing) || timing.pid != service.pid) timing = {};
    json::Object neural;
    neural["pid"] = json::Value(service.pid);
    neural["ready"] = json::Value(ipc::neural_ready(service.state));
    neural["service_state"] = json::Value(ipc::neural_state_name(service.state));
    neural["reason"] = json::Value(ipc::neural_reason_name(metrics.reason));
    neural["active_mode"] = json::Value(ipc::neural_mode_name(metrics.mode));
    neural["last_request_mode"] = json::Value(ipc::neural_mode_name(metrics.last_request_mode));
    neural["uncertainty_profile"] = json::Value(
        service.state == ipc::NeuralState::READY_ENSEMBLE && metrics.mode == ipc::NeuralMode::SINGLE
            ? "SINGLE_SEED_UNVALIDATED_FOR_ENSEMBLE" : ipc::neural_mode_name(metrics.mode));
    neural["prediction_budget_us"] = json::Value(metrics.budget_us);
    neural["inference_samples"] = json::Value(timing.samples);
    neural["inference_p50_us"] = json::Value(timing.p50_us);
    neural["inference_p95_us"] = json::Value(timing.p95_us);
    neural["inference_p99_us"] = json::Value(timing.p99_us);
    neural["ipc_timeouts"] = json::Value(metrics.ipc_timeouts);
    neural["consecutive_failed_requests"] = json::Value(metrics.failed_requests);
    neural["reconnections"] = json::Value(metrics.reconnections);
    neural["watchdog_restarts"] = json::Value(topology[2].restart_count);
    neural["budget_skips"] = json::Value(metrics.budget_skips);
    neural["invalid_responses"] = json::Value(metrics.invalid_responses);
    neural["ensemble_cycles"] = json::Value(metrics.ensemble_cycles);
    neural["single_cycles"] = json::Value(metrics.single_cycles);
    neural["physics_cycles"] = json::Value(metrics.physics_cycles);
    neural["last_success_seq"] = json::Value(metrics.last_success_seq);
    neural["last_success_age_ms"] = metrics.last_success_ns && now_ns >= metrics.last_success_ns
        ? json::Value(static_cast<double>(now_ns - metrics.last_success_ns) / 1e6) : json::Value{};
    neural["config_path"] = json::Value(cfg_file);
    neural["weights_path"] = json::Value(weights_file);
    neural["manifest_path"] = json::Value(manifest_file);
    root["neural_diagnostics"] = json::Value(std::move(neural));
#endif
    root["predictor_timing"] = timing_to_json(pred.cycle_timing);

    // Event timeline
    json::Array ev_arr;
    size_t start = (event_count < kMaxEvents) ? 0 : event_head;
    for (size_t i = 0; i < event_count; ++i) {
        const auto& ev = events[(start + i) % kMaxEvents];
        json::Object eo;
        eo["id"] = json::Value(ev.id);
        eo["sim_time_s"] = json::Value(ev.sim_time_s);
        eo["monotonic_ms"] = json::Value(ev.monotonic_ms);
        eo["severity"] = json::Value(ev.severity);
        eo["category"] = json::Value(ev.category);
        eo["message"] = json::Value(ev.message);
        ev_arr.push_back(json::Value(std::move(eo)));
    }
    root["events"] = json::Value(std::move(ev_arr));
    root["auto_record"] = json::Value(auto_record_enabled);
    root["recorder_count"] = json::Value(static_cast<int>(recorded_frames.size()));

    // Automatic Encounter Recorder (event-triggered ring buffer storing compact replay frames)
    std::string st_name = StrategicNavigator::state_name(avoid_buf.avoidance_state);
    double min_cpa_live = avoid_buf.experimental_enabled ? avoid_buf.min_predicted_cpa_m : 1e6;
    for (uint32_t r_i = 0; r_i < rsk.target_count && r_i < 16U; ++r_i) {
        min_cpa_live = std::min(min_cpa_live, std::min(rsk.risks[r_i].linear_cpa_m, rsk.risks[r_i].nonlinear_cpa_m));
    }
    bool manual_capture_armed = (last_rec_state == "__MANUAL__");
    bool interesting = manual_capture_armed ||
                       (crit_cnt > 0) ||
                       (st_name == "COMMIT" || st_name == "PLAN" || st_name == "RECOVER") ||
                       (avoid_buf.infeasible != 0) ||
                       (st_name != last_rec_state);
    if ((manual_capture_armed || auto_record_enabled) && interesting &&
        (manual_capture_armed || std::abs(pred.sim_time_s - last_record_sim_s) >= 0.48 || st_name != last_rec_state)) {
        last_record_sim_s = pred.sim_time_s;
        last_rec_state = st_name;

        json::Object rf;
        rf["sim_time_s"] = json::Value(pred.sim_time_s);
        rf["nav_mode"] = json::Value(nav_mode_str(pred.nav_mode));
        rf["env_preset"] = json::Value(MaritimeScenarioGenerator::environment_preset_name(ep));
        rf["own"] = json::Value(json::Object{
            {"e", json::Value(est.state9[0])},
            {"n", json::Value(est.state9[1])},
            {"psi", json::Value(est.state9[2])},
            {"sog", json::Value(sog)},
            {"cog", json::Value(cog)},
            {"u", json::Value(est.state9[3])}
        });
        json::Array top_t;
        for (uint32_t i = 0; i < pred.target_count && top_t.size() < 16U; ++i) {
            const auto& tv = pred.targets[i];
            RiskTier rt = pred.target_preds[i].risk_tier;
            if (top_t.size() < 12U || rt == RiskTier::CRITICAL || rt == RiskTier::HIGH) {
                json::Object tt;
                tt["id"] = json::Value(tv.vessel_id);
                tt["name"] = json::Value(tv.name);
                tt["e"] = json::Value(tv.state[0]);
                tt["n"] = json::Value(tv.state[1]);
                tt["psi"] = json::Value(tv.state[2]);
                tt["sog"] = json::Value(tv.sog_mps);
                tt["risk_tier"] = json::Value(risk_str(rt));
                top_t.push_back(json::Value(std::move(tt)));
            }
        }
        rf["targets"] = json::Value(std::move(top_t));
        json::Array cand_pts_r;
        for (int k = 0; k < CandidateManoeuvrePlan::kCandPts; ++k) {
            if (avoid_buf.cand_t[k] <= 0.0) continue;
            cand_pts_r.push_back(json::Value(json::Object{
                {"t", json::Value(avoid_buf.cand_t[k])},
                {"e", json::Value(avoid_buf.cand_e[k])},
                {"n", json::Value(avoid_buf.cand_n[k])}
            }));
        }
        rf["exp"] = json::Value(json::Object{
            {"state", json::Value(st_name)},
            {"plan_id", json::Value(avoid_buf.plan_id)},
            {"offset_deg", json::Value(avoid_buf.course_offset_rad * (180.0 / kPi))},
            {"no_action_cpa_m", json::Value(avoid_buf.no_action_cpa_m)},
            {"min_cpa_m", json::Value(min_cpa_live)},
            {"pv", json::Value(avoid_buf.pv_text)},
            {"traj", json::Value(std::move(cand_pts_r))}
        });

        EncounterRecorderFrame rec;
        rec.id = next_record_id++;
        rec.reset_epoch = pred.reset_epoch;
        rec.plan_id = avoid_buf.plan_id;
        rec.sim_time_s = pred.sim_time_s;
        rec.min_cpa_m = min_cpa_live;
        rec.trigger = avoid_buf.infeasible ? "INFEASIBLE" : (crit_cnt > 0 ? "CRITICAL_CPA" : st_name);
        rec.avoid_state = st_name;
        rec.env_preset = MaritimeScenarioGenerator::environment_preset_name(ep);
        rec.pv_text = avoid_buf.pv_text;
        rec.snapshot_json = json::dump(json::Value(std::move(rf)));
        if (recorded_frames.size() >= kMaxRecordedFrames) {
            recorded_frames.erase(recorded_frames.begin());
        }
        recorded_frames.push_back(std::move(rec));
    }

    return json::dump(json::Value(std::move(root)));
}

std::string SupervisorContext::build_world_json() {
    const auto* s = shm.ptr();
    std::string preset = "port_approach";
    uint64_t seed = 20261215ULL;
    if (s) {
        const auto& pred = s->latest_predictions;
        const auto& tele = s->latest_telemetry;
        EnvironmentPreset ep = (pred.tracked_vessel_count > 0) ? pred.env_preset : tele.env_preset;
        preset = MaritimeScenarioGenerator::environment_preset_name(ep);
        seed = (pred.tracked_vessel_count > 0) ? pred.world_seed : tele.world_seed;
        if (seed == 0ULL) seed = (s->fault_ctrl.world_seed != 0ULL) ? s->fault_ctrl.world_seed : 20261215ULL;
    }
    std::string key = preset + ":" + std::to_string(seed);
    std::lock_guard<std::mutex> lk(mu);
    if (key == cached_world_key && !cached_world_json.empty()) return cached_world_json;

    std::vector<CorridorSegment> cors;
    std::vector<WorldPolygonZone> zones;
    MaritimeScenarioGenerator::describe_world_features(preset, seed, cors, zones);

    json::Object root;
    root["preset"] = json::Value(preset);
    root["seed"] = json::Value(seed);

    json::Array carr;
    for (const auto& c : cors) {
        carr.push_back(json::Value(json::Object{
            {"id", json::Value(c.id)},
            {"label", json::Value(c.label)},
            {"e0", json::Value(c.e0)},
            {"n0", json::Value(c.n0)},
            {"e1", json::Value(c.e1)},
            {"n1", json::Value(c.n1)},
            {"half_width_m", json::Value(c.half_width_m)},
            {"bidirectional", json::Value(c.bidirectional != 0)}
        }));
    }
    root["corridors"] = json::Value(std::move(carr));

    json::Array zarr;
    for (const auto& z : zones) {
        const char* ztype = (z.type == HazardZoneType::ANCHORAGE_BASIN) ? "ANCHORAGE"
            : (z.type == HazardZoneType::COAST_SHOAL ? "SHOAL"
            : (z.type == HazardZoneType::CHANNEL_BOUNDARY ? "CHANNEL" : "FISHING"));
        json::Array pts;
        for (uint32_t i = 0; i < z.vert_count && i < WorldPolygonZone::kMaxVerts; ++i) {
            pts.push_back(json::Value(json::Array{json::Value(z.vert_e[i]), json::Value(z.vert_n[i])}));
        }
        zarr.push_back(json::Value(json::Object{
            {"id", json::Value(z.id)},
            {"type", json::Value(ztype)},
            {"label", json::Value(z.label)},
            {"ce", json::Value(z.center_e)},
            {"cn", json::Value(z.center_n)},
            {"pts", json::Value(std::move(pts))}
        }));
    }
    root["zones"] = json::Value(std::move(zarr));
    cached_world_key = key;
    cached_world_json = json::dump(json::Value(std::move(root)));
    return cached_world_json;
}

std::string SupervisorContext::build_recorder_json() {
    std::lock_guard<std::mutex> lk(mu);
    std::string out = "{\"auto_record\":";
    out += (auto_record_enabled ? "true" : "false");
    out += ",\"frame_count\":";
    out += std::to_string(recorded_frames.size());
    out += ",\"frames\":[";
    for (size_t i = 0; i < recorded_frames.size(); ++i) {
        if (i > 0) out += ',';
        const auto& r = recorded_frames[i];
        json::Object meta;
        meta["id"] = json::Value(r.id);
        meta["epoch"] = json::Value(r.reset_epoch);
        meta["plan_id"] = json::Value(r.plan_id);
        meta["sim_time_s"] = json::Value(r.sim_time_s);
        meta["min_cpa_m"] = json::Value(r.min_cpa_m);
        meta["trigger"] = json::Value(r.trigger);
        meta["state"] = json::Value(r.avoid_state);
        meta["env"] = json::Value(r.env_preset);
        meta["pv"] = json::Value(r.pv_text);
        std::string ms = json::dump(json::Value(std::move(meta)));
        out += "{\"meta\":" + ms + ",\"snapshot\":" + r.snapshot_json + "}";
    }
    out += "]}";
    return out;
}

std::string SupervisorContext::handle_fault_post(const std::string& body, int& status) {
    try {
        auto j = json::parse(body);
        std::string action = j.get("action").as_string();
        double st = 0.0;
        std::string detail;
        {
            std::lock_guard<std::mutex> lk(mu);
            auto* s = shm.ptr();
            if (s) {
                st = s->latest_predictions.sim_time_s;
                auto& fc = s->fault_ctrl;
                if (action == "gnss_denied") fc.gnss_denied = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "gnss_corrupted") fc.gnss_corrupted = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "radar_denied") fc.radar_denied = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "neural_fault") fc.neural_fault = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "cpu_stress") fc.cpu_stress_active = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "telemetry_delay") fc.telemetry_delay_active = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "adaptive_scheduling") fc.adaptive_scheduling_enabled = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "restricted_visibility") fc.restricted_visibility_active = j.get("enabled").as_bool() ? 1 : 0;
                else if (action == "nav_mode") {
                    const auto previous = fc.nav_mode;
                    std::string nm = j.get("mode").is_string() ? j.get("mode").as_string() : "route";
                    if (nm == "scripted" || nm == "SCRIPTED_ENCOUNTER") fc.nav_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
                    else if (nm == "experimental" || nm == "EXPERIMENTAL_AVOIDANCE") fc.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
                    else fc.nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
                    if (previous != fc.nav_mode) ++fc.helmfish_control_seq;
                    detail = " -> " + nm;
                } else if (action == "traffic_behavior") {
                    std::string tb = j.get("behavior").is_string() ? j.get("behavior").as_string() : "independent";
                    if (tb == "cooperative" || tb == "COOPERATIVE_COLREG") fc.traffic_behavior = TrafficBehaviorPreset::COOPERATIVE_COLREG;
                    else if (tb == "non_cooperative" || tb == "NON_COOPERATIVE") fc.traffic_behavior = TrafficBehaviorPreset::NON_COOPERATIVE;
                    else if (tb == "delayed" || tb == "DELAYED_OR_INAPPROPRIATE") fc.traffic_behavior = TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE;
                    else if (tb == "stress" || tb == "DETERMINISTIC_STRESS") fc.traffic_behavior = TrafficBehaviorPreset::DETERMINISTIC_STRESS;
                    else fc.traffic_behavior = TrafficBehaviorPreset::INDEPENDENT_COMMERCIAL;
                    detail = " -> " + tb;
                } else if (action == "plan_cond_preview") {
                    fc.enable_plan_conditioned_preview = j.get("enabled").as_bool(true) ? 1 : 0;
                    detail = fc.enable_plan_conditioned_preview ? " enabled" : " disabled";
                } else if (action == "route_add_wp") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    std::string lbl = j.get("label").is_string() ? j.get("label").as_string() : "";
                    if (rp.add_waypoint(j.get("e").as_double(0.0), j.get("n").as_double(1000.0), j.get("speed").as_double(6.0), lbl)) {
                        s->route_plan = rp.plan();
                        ++fc.route_edit_seq;
                    }
                } else if (action == "route_move_wp") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    if (rp.move_waypoint(static_cast<uint32_t>(j.get("id").as_int(1)), j.get("e").as_double(0.0), j.get("n").as_double(0.0))) {
                        s->route_plan = rp.plan();
                        ++fc.route_edit_seq;
                    }
                } else if (action == "route_delete_wp") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    if (rp.delete_waypoint(static_cast<uint32_t>(j.get("id").as_int(s->route_plan.waypoint_count)))) {
                        s->route_plan = rp.plan();
                        ++fc.route_edit_seq;
                    }
                } else if (action == "route_set_speed") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    if (rp.set_planned_speed(j.get("speed").as_double(6.0), static_cast<uint32_t>(j.get("id").as_int(0)))) {
                        s->route_plan = rp.plan();
                        ++fc.route_edit_seq;
                    }
                } else if (action == "route_reverse") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    rp.reverse_route();
                    s->route_plan = rp.plan();
                    ++fc.route_edit_seq;
                } else if (action == "route_activate") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    rp.set_active(j.get("enabled").as_bool(true));
                    s->route_plan = rp.plan();
                    ++fc.route_edit_seq;
                } else if (action == "route_reset") {
                    RoutePlanner rp; rp.set_plan(s->route_plan);
                    rp.reset_voyage();
                    s->route_plan = rp.plan();
                    ++fc.route_edit_seq;
                } else if (action == "route_preset") {
                    std::string p = j.get("preset").is_string() ? j.get("preset").as_string() : "port_approach";
                    s->route_plan = RoutePlanner::build_preset_route(p);
                    ++fc.route_edit_seq;
                    detail = " -> " + p;
                } else if (action == "target_count") {
                    int n = std::max(1, std::min(10000, j.get("count").as_int(6)));
                    fc.target_vessel_count = static_cast<uint32_t>(n);
                    detail = " -> " + std::to_string(n) + " targets";
                } else if (action == "world_seed") {
                    uint64_t sd = static_cast<uint64_t>(std::max<int64_t>(1, j.get("seed").as_int(20261215)));
                    fc.world_seed = sd;
                    ++fc.reset_epoch;
                    ++fc.route_edit_seq;
                    detail = " -> seed " + std::to_string(sd);
                } else if (action == "encounter_director") {
                    fc.encounter_director_enabled = j.get("enabled").as_bool(true) ? 1 : 0;
                    detail = fc.encounter_director_enabled ? " enabled" : " disabled";
                } else if (action == "swarm_mode") {
                    fc.swarm_enabled = j.get("enabled").as_bool(false) ? 1 : 0;
                    if (j.contains("ratio_pct")) {
                        int r = std::max(0, std::min(100, j.get("ratio_pct").as_int(0)));
                        fc.swarm_ratio_pct = static_cast<uint8_t>(r);
                    }
                    detail = " -> " + std::string(fc.swarm_enabled ? "ON " : "OFF ") + std::to_string(fc.swarm_ratio_pct) + "%";
                } else if (action == "sim_speed") {
                    double sp = j.get("multiplier").as_double(1.0);
                    fc.sim_speed_multiplier = clamp_val(sp, 0.0, 10.0);
                    detail = " -> " + std::to_string(fc.sim_speed_multiplier) + "x";
                } else if (action == "helmfish_eco") {
                    if (!j.get("enabled").is_bool()) {
                        status = 400;
                        return "{\"ok\":false,\"error\":\"invalid_helmfish_eco_setting\"}";
                    }
                    const uint8_t enabled = j.get("enabled").as_bool() ? 1 : 0;
                    if (enabled != fc.helmfish_eco_enabled) ++fc.helmfish_control_seq;
                    fc.helmfish_eco_enabled = enabled;
                    detail = enabled ? " enabled" : " disabled";
                } else if (action == "helmfish_profile") {
                    const auto& hp = j.get("profile").as_string();
                    SearchProfile requested = fc.helmfish_profile;
                    if (hp == "auto" || hp == "AUTO") requested = SearchProfile::AUTO;
                    else if (hp == "eco" || hp == "ECO") {
                        // Keep the previous review's ECO request compatible with the independent toggle.
                        if (!fc.helmfish_eco_enabled) ++fc.helmfish_control_seq;
                        fc.helmfish_eco_enabled = 1;
                        detail = " -> ECO enabled";
                    }
                    else if (hp == "normal" || hp == "NORMAL") requested = SearchProfile::NORMAL;
                    else if (hp == "deep" || hp == "DEEP") requested = SearchProfile::DEEP;
                    else if (hp == "emergency" || hp == "EMERGENCY") requested = SearchProfile::EMERGENCY;
                    else if (hp == "swarm" || hp == "SWARM_SURVIVAL") requested = SearchProfile::SWARM_SURVIVAL;
                    else {
                        status = 400;
                        return "{\"ok\":false,\"error\":\"invalid_helmfish_profile\"}";
                    }
                    if (requested != fc.helmfish_profile) ++fc.helmfish_control_seq;
                    fc.helmfish_profile = requested;
                    if (detail.empty()) detail = " -> " + std::string(StrategicNavigator::profile_name(requested));
                } else if (action == "set_scenario") {
                    std::string sc = j.get("scenario").as_string();
                    if (!sc.empty()) {
                        uint32_t saved_targets = fc.target_vessel_count;
                        uint8_t saved_adap = fc.adaptive_scheduling_enabled;
                        NavOperatingMode saved_nm = fc.nav_mode;
                        TrafficBehaviorPreset saved_tb = fc.traffic_behavior;
                        uint8_t saved_pcp = fc.enable_plan_conditioned_preview;
                        uint64_t saved_seed = fc.world_seed;
                        uint8_t saved_dir = fc.encounter_director_enabled;
                        uint8_t saved_sw = fc.swarm_enabled;
                        uint8_t saved_swp = fc.swarm_ratio_pct;
                        double saved_spd = fc.sim_speed_multiplier;
                        SearchProfile saved_hp = fc.helmfish_profile;
                        uint8_t saved_eco = fc.helmfish_eco_enabled;
                        uint32_t next_ep = fc.reset_epoch + 1;
                        uint32_t next_rseq = fc.route_edit_seq + 1;
                        fc = FaultControlState{};
                        fc.target_vessel_count = (sc == "stress_density_128") ? 128 : saved_targets;
                        fc.adaptive_scheduling_enabled = saved_adap;
                        fc.nav_mode = (sc == "turning_circle") ? NavOperatingMode::SCRIPTED_ENCOUNTER : saved_nm;
                        fc.traffic_behavior = saved_tb;
                        fc.enable_plan_conditioned_preview = saved_pcp;
                        fc.world_seed = saved_seed;
                        fc.encounter_director_enabled = saved_dir;
                        fc.swarm_enabled = saved_sw;
                        fc.swarm_ratio_pct = saved_swp;
                        fc.sim_speed_multiplier = saved_spd;
                        fc.helmfish_profile = saved_hp;
                        fc.helmfish_eco_enabled = saved_eco;
                        fc.reset_epoch = next_ep;
                        fc.route_edit_seq = next_rseq;
                        if (sc == "restricted_vis") fc.restricted_visibility_active = 1;
                        s->route_plan = RoutePlanner::build_preset_route(sc);
                        std::snprintf(fc.scenario_name, sizeof(fc.scenario_name), "%s", sc.c_str());
                        detail = " -> " + sc + " (epoch=" + std::to_string(next_ep) + ")";
                    }
                } else if (action == "kill_neural") {
                    kill_neural_requested = true;
                } else if (action == "kill_predictor") {
                    kill_predictor_requested = true;
                } else if (action == "recorder_toggle") {
                    auto_record_enabled = j.get("enabled").as_bool(true);
                    detail = auto_record_enabled ? " auto ON" : " auto OFF";
                } else if (action == "recorder_clear") {
                    recorded_frames.clear();
                    last_record_sim_s = -1e9;
                    detail = " cleared";
                } else if (action == "recorder_capture") {
                    last_record_sim_s = -1e9;  // Force immediate capture on next build_state_json
                    last_rec_state = "__MANUAL__";
                    detail = " manual snapshot armed";
                } else if (action == "reset_all") {
                    uint32_t next_ep = fc.reset_epoch + 1;
                    uint32_t next_rseq = fc.route_edit_seq + 1;
                    uint32_t saved_targets = fc.target_vessel_count;
                    TrafficBehaviorPreset saved_tb = fc.traffic_behavior;
                    uint8_t saved_pcp = fc.enable_plan_conditioned_preview;
                    std::string cur_sc(fc.scenario_name);
                    fc = FaultControlState{};
                    fc.nav_mode = startup_nav_mode;
                    fc.target_vessel_count = saved_targets;
                    fc.traffic_behavior = saved_tb;
                    fc.enable_plan_conditioned_preview = saved_pcp;
                    fc.reset_epoch = next_ep;
                    fc.route_edit_seq = next_rseq;
                    if (!cur_sc.empty()) {
                        std::snprintf(fc.scenario_name, sizeof(fc.scenario_name), "%s", cur_sc.c_str());
                        if (cur_sc == "turning_circle") fc.nav_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
                        if (cur_sc == "restricted_vis") fc.restricted_visibility_active = 1;
                        s->route_plan = RoutePlanner::build_preset_route(cur_sc);
                    }
                    detail = " (epoch=" + std::to_string(next_ep) + ")";
                }
            }
        }
        record_event(
            (action == "reset_all" || action == "set_scenario") ? "INFO" : "WARN",
            "FAULT_INJECT",
            "Control action: " + action + detail,
            st
        );
        return "{\"ok\":true,\"action\":\"" + action + "\"}";
    } catch (...) {
        return "{\"ok\":false,\"error\":\"invalid_json\"}";
    }
}

bool run_http_gateway_thread(SupervisorContext* ctx, uint16_t port) {
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
#else
    std::signal(SIGPIPE, SIG_IGN);
#endif
    sock_t srv = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv == INVALID_SOCKET) return false;

    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);
    if (::bind(srv, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0 ||
        ::listen(srv, 32) != 0) {
        CLOSE_SOCK(srv);
        return false;
    }

    static std::atomic<int> active_sse{0};

    if (!start_gateway_task(ctx, [ctx, srv]() {
        while (ctx->running.load()) {
            fd_set fds;
            FD_ZERO(&fds);
            FD_SET(srv, &fds);
            timeval tv{0, 200000};
            int sel = ::select(static_cast<int>(srv) + 1, &fds, nullptr, nullptr, &tv);
            if (sel <= 0) continue;

            sock_t cl = ::accept(srv, nullptr, nullptr);
            if (cl == INVALID_SOCKET) continue;
            {
                std::lock_guard lock(ctx->gateway_mu);
                if (!ctx->running.load()) {
                    CLOSE_SOCK(cl);
                    break;
                }
                ctx->gateway_clients.push_back(static_cast<uintptr_t>(cl));
            }

            int nodelay = 1;
            setsockopt(cl, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));

            std::string req;
            char req_buf[4096]{};
            size_t hdr_end = std::string::npos;
            size_t content_len = 0;
            while (req.size() < 65536) {
                int r = static_cast<int>(::recv(cl, req_buf, sizeof(req_buf), 0));
                if (r <= 0) break;
                req.append(req_buf, static_cast<size_t>(r));
                if (hdr_end == std::string::npos) {
                    hdr_end = req.find("\r\n\r\n");
                    if (hdr_end != std::string::npos) {
                        std::string hlow = req.substr(0, hdr_end);
                        for (char& ch : hlow) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                        size_t clp = hlow.find("content-length:");
                        if (clp != std::string::npos) {
                            content_len = static_cast<size_t>(std::strtoul(hlow.c_str() + clp + 15, nullptr, 10));
                        }
                    }
                }
                if (hdr_end != std::string::npos && req.size() >= hdr_end + 4 + content_len) break;
            }
            if (!req.empty()) {
                size_t sp1 = req.find(' ');
                size_t sp2 = (sp1 != std::string::npos) ? req.find(' ', sp1 + 1) : std::string::npos;
                std::string method = (sp1 != std::string::npos) ? req.substr(0, sp1) : "GET";
                std::string path = (sp2 != std::string::npos) ? req.substr(sp1 + 1, sp2 - sp1 - 1) : "/";

                if (method == "GET" && path == "/api/stream") {
                    if (active_sse.load() >= 8) {
                        send_http_response(cl, 503, "Service Unavailable", "text/plain", "Too many streams");
                        ::shutdown(cl, SHUT_WRITE);
                        close_gateway_client(ctx, cl);
                        continue;
                    }
                    std::string sse_hdr =
                        "HTTP/1.1 200 OK\r\n"
                        "Content-Type: text/event-stream; charset=utf-8\r\n"
                        "Cache-Control: no-cache\r\n"
                        "Access-Control-Allow-Origin: *\r\n"
                        "X-Accel-Buffering: no\r\n"
                        "Connection: keep-alive\r\n\r\n";
                    if (!send_raw(cl, sse_hdr.data(), sse_hdr.size())) {
                        ::shutdown(cl, SHUT_WRITE);
                        close_gateway_client(ctx, cl);
                        continue;
                    }
                    ++active_sse;
                    if (!start_gateway_task(ctx, [ctx, cl]() {
                        uint64_t next_push = platform::monotonic_now_ns();
                        while (ctx->running.load()) {
                            std::string payload = "data: " + ctx->build_state_json() + "\n\n";
                            if (!send_raw(cl, payload.data(), payload.size())) break;
                            next_push += 66666667ULL;  // ~15 Hz smooth push
                            uint64_t now = platform::monotonic_now_ns();
                            if (next_push > now) {
                                platform::sleep_until_ns(next_push);
                            } else {
                                next_push = now;
                                platform::sleep_ms(33);
                            }
                        }
                        ::shutdown(cl, SHUT_WRITE);
                        close_gateway_client(ctx, cl);
                        --active_sse;
                    })) {
                        ::shutdown(cl, SHUT_WRITE);
                        close_gateway_client(ctx, cl);
                        --active_sse;
                    }
                    continue;
                }

                if (method == "GET" && path == "/api/state") {
                    send_http_response(cl, 200, "OK", "application/json", ctx->build_state_json());
                } else if (method == "GET" && path == "/api/world") {
                    send_http_response(cl, 200, "OK", "application/json", ctx->build_world_json());
                } else if (method == "GET" && path == "/api/recorder") {
                    send_http_response(cl, 200, "OK", "application/json", ctx->build_recorder_json());
                } else if (method == "POST" && (path == "/api/fault" || path == "/api/route")) {
                    std::string body = (hdr_end != std::string::npos) ? req.substr(hdr_end + 4) : "{}";
                    int status = 200;
                    const auto reply = ctx->handle_fault_post(body, status);
                    send_http_response(cl, status, status == 200 ? "OK" : "Bad Request", "application/json", reply);
                } else {
                    if (path == "/" || path.empty()) path = "/index.html";
                    if (path.find("..") != std::string::npos) {
                        send_http_response(cl, 403, "Forbidden", "text/plain", "Forbidden");
                    } else {
                        std::string fpath = ctx->viz_dir + path;
                        std::string content = read_static_file(fpath);
                        if (content.empty()) {
                            send_http_response(cl, 404, "Not Found", "text/plain", "Not Found");
                        } else {
                            send_http_response(cl, 200, "OK", mime_type_for(path), content);
                        }
                    }
                }
            }
            ::shutdown(cl, SHUT_WRITE);
            close_gateway_client(ctx, cl);
        }
        CLOSE_SOCK(srv);
    })) {
        CLOSE_SOCK(srv);
        return false;
    }

    return true;
}

void stop_http_gateway(SupervisorContext& ctx) {
    std::unique_lock lock(ctx.gateway_mu);
    ctx.running.store(false);
    for (const auto socket : ctx.gateway_clients) {
        ::shutdown(static_cast<sock_t>(socket), 2);  // Both directions on POSIX and WinSock.
    }
    ctx.gateway_idle.wait(lock, [&] { return ctx.gateway_tasks == 0; });
}

}  // namespace nereus_rt
