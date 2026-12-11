#include "nereus_rt/strategic_planner.hpp"
#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

namespace nereus_rt {
namespace {

struct RouteSimLeg {
    double a_e = 0.0, a_n = 0.0;
    double b_e = 0.0, b_n = 0.0;
    double chi = 0.0, sin_c = 0.0, cos_c = 1.0;
    double len_m = 1000.0;
    double cum_start_m = 0.0;
    double d_wo_m = 0.0;
    double arr_r_m = 115.0;
    double xtd_lim_m = 120.0;
    double speed_mps = 6.0;
    double turn_r_m = 260.0;
};

struct RouteSimContext {
    static constexpr uint32_t kMaxLegs = kMaxWaypoints - 1;
    std::array<RouteSimLeg, kMaxLegs> legs{};
    uint32_t leg_count = 1;
    uint32_t init_leg = 0;
    double init_cum_s = 0.0;
    bool has_multi_leg = false;

    static RouteSimContext build(const State6& own, const RouteProgress& route, const VoyagePlan* vp) {
        RouteSimContext ctx;
        if (vp != nullptr && vp->waypoint_count >= 2) {
            ctx.leg_count = std::min<uint32_t>(vp->waypoint_count - 1, kMaxLegs);
            ctx.has_multi_leg = (ctx.leg_count > 1);
            double cum = 0.0;
            for (uint32_t k = 0; k < ctx.leg_count; ++k) {
                const auto& a = vp->waypoints[k];
                const auto& b = vp->waypoints[k + 1];
                double de = b.east_m - a.east_m;
                double dn = b.north_m - a.north_m;
                double len = std::max(1.0, std::hypot(de, dn));
                double chi = std::atan2(de, dn);
                double d_wo = 0.0;
                if (k + 1 < ctx.leg_count) {
                    const auto& c = vp->waypoints[k + 2];
                    double chi_next = std::atan2(c.east_m - b.east_m, c.north_m - b.north_m);
                    double dchi = std::abs(wrap_pi(chi_next - chi));
                    d_wo = clamp_val(b.turn_radius_m * std::tan(std::min(0.45 * kPi, 0.5 * dchi)), 0.0, 0.42 * len);
                }
                RouteSimLeg& lg = ctx.legs[k];
                lg.a_e = a.east_m;
                lg.a_n = a.north_m;
                lg.b_e = b.east_m;
                lg.b_n = b.north_m;
                lg.chi = chi;
                lg.sin_c = std::sin(chi);
                lg.cos_c = std::cos(chi);
                lg.len_m = len;
                lg.cum_start_m = cum;
                lg.d_wo_m = d_wo;
                lg.arr_r_m = std::max(20.0, b.arrival_radius_m);
                lg.xtd_lim_m = std::max(45.0, b.xtd_limit_m);
                lg.speed_mps = (b.planned_speed_mps > 0.5) ? b.planned_speed_mps : 6.0;
                lg.turn_r_m = std::max(80.0, b.turn_radius_m);
                cum += len;
            }
            ctx.init_leg = std::min(route.active_leg_idx, ctx.leg_count - 1);
            // Verify synthetic leg alignment with caller's RouteProgress (e.g. if synthetic override differs from shm plan)
            const auto& il = ctx.legs[ctx.init_leg];
            double along_chk = (own[0] - il.a_e) * il.sin_c + (own[1] - il.a_n) * il.cos_c;
            double xte_chk = (own[0] - il.a_e) * il.cos_c - (own[1] - il.a_n) * il.sin_c;
            if (std::abs(wrap_pi(il.chi - route.leg_course_rad)) > 0.08 ||
                std::abs(xte_chk - route.cross_track_error_m) > 25.0 ||
                std::abs(along_chk - route.along_track_m) > 40.0) {
                ctx = RouteSimContext::build_single(own, route);
            } else {
                ctx.init_cum_s = il.cum_start_m + along_chk;
            }
            return ctx;
        }
        return RouteSimContext::build_single(own, route);
    }

    static RouteSimContext build_single(const State6& own, const RouteProgress& route) {
        RouteSimContext ctx;
        ctx.leg_count = 1;
        ctx.has_multi_leg = false;
        ctx.init_leg = 0;
        double chi = route.leg_course_rad;
        double sc = std::sin(chi);
        double cc = std::cos(chi);
        double len = std::max(120.0, route.leg_length_m);
        RouteSimLeg& lg = ctx.legs[0];
        lg.a_e = own[0] - route.along_track_m * sc - route.cross_track_error_m * cc;
        lg.a_n = own[1] - route.along_track_m * cc + route.cross_track_error_m * sc;
        lg.b_e = lg.a_e + len * sc;
        lg.b_n = lg.a_n + len * cc;
        lg.chi = chi;
        lg.sin_c = sc;
        lg.cos_c = cc;
        lg.len_m = len;
        lg.cum_start_m = 0.0;
        lg.d_wo_m = 0.0;
        lg.arr_r_m = std::max(20.0, route.arrival_radius_m);
        lg.xtd_lim_m = std::max(45.0, route.xtd_limit_m);
        lg.speed_mps = (route.planned_speed_mps > 0.5) ? route.planned_speed_mps : 6.0;
        lg.turn_r_m = std::max(80.0, route.turn_radius_m);
        ctx.init_cum_s = route.along_track_m;
        return ctx;
    }

    void project(
        double e,
        double n,
        double sim_u,
        double r_cap,
        uint32_t& io_leg,
        double& out_xte,
        double& out_along,
        double& out_xtd_lim,
        double& out_leg_chi,
        double& out_leg_spd,
        double& out_los_hdg,
        double& out_intercept_hdg,
        double& out_cum_s,
        double* out_int_e = nullptr,
        double* out_int_n = nullptr,
        bool gentle_lookahead = false
    ) const {
        while (io_leg + 1 < leg_count) {
            const auto& cl = legs[io_leg];
            double al = (e - cl.a_e) * cl.sin_c + (n - cl.a_n) * cl.cos_c;
            double db = std::hypot(cl.b_e - e, cl.b_n - n);
            double sw = std::max(cl.arr_r_m, cl.d_wo_m);
            if (al >= (cl.len_m - sw) || db <= cl.arr_r_m) {
                ++io_leg;
            } else {
                break;
            }
        }
        const auto& lg = legs[io_leg];
        double ve = e - lg.a_e;
        double vn = n - lg.a_n;
        double al = ve * lg.sin_c + vn * lg.cos_c;
        double xte = ve * lg.cos_c - vn * lg.sin_c;

        // Standard LOS (315 m) along active leg
        out_los_hdg = wrap_pi(lg.chi + std::atan2(-xte, 315.0));

        // Dynamically feasible ahead interception point (turn-radius aware, strictly forward along route)
        double turn_r = std::max(lg.turn_r_m * 0.68, sim_u / std::max(0.015, r_cap));
        double look_int = gentle_lookahead
            ? clamp_val(125.0 + 0.22 * turn_r + 0.35 * std::abs(xte), 155.0, 340.0)
            : clamp_val(95.0 + 0.18 * turn_r + 0.20 * std::abs(xte), 125.0, 260.0);
        double s_tgt = std::max(0.0, al) + look_int;
        double tgt_e = lg.a_e + s_tgt * lg.sin_c;
        double tgt_n = lg.a_n + s_tgt * lg.cos_c;
        if (s_tgt > lg.len_m && io_leg + 1 < leg_count) {
            double rem = s_tgt - lg.len_m;
            const auto& nl = legs[io_leg + 1];
            double rem_c = (io_leg + 2 < leg_count) ? std::min(rem, nl.len_m) : rem;
            tgt_e = nl.a_e + rem_c * nl.sin_c;
            tgt_n = nl.a_n + rem_c * nl.cos_c;
        }
        out_intercept_hdg = std::atan2(tgt_e - e, tgt_n - n);
        out_xte = xte;
        out_along = al;
        out_xtd_lim = lg.xtd_lim_m;
        out_leg_chi = lg.chi;
        out_leg_spd = lg.speed_mps;
        out_cum_s = lg.cum_start_m + al;
        if (out_int_e) *out_int_e = tgt_e;
        if (out_int_n) *out_int_n = tgt_n;
    }
};

inline double swept_segment_min_dist(
    double oe0, double on0, double oe1, double on1,
    double te0, double tn0, double te1, double tn1
) {
    double re0 = te0 - oe0;
    double rn0 = tn0 - on0;
    double dve = (te1 - oe1) - re0;
    double dvn = (tn1 - on1) - rn0;
    double denom = dve * dve + dvn * dvn;
    double u = (denom > 1e-8) ? clamp_val(-(re0 * dve + rn0 * dvn) / denom, 0.0, 1.0) : 0.0;
    return std::hypot(re0 + dve * u, rn0 + dvn * u);
}

bool point_inside_polygon_zone(const WorldPolygonZone& z, double e, double n, double pad_m) {
    if (std::hypot(e - z.center_e, n - z.center_n) > z.bounding_radius_m + pad_m) return false;
    bool inside = false;
    uint32_t nv = z.vert_count;
    if (nv < 3) return false;
    for (uint32_t i = 0, j = nv - 1; i < nv; j = i++) {
        double ei = z.vert_e[i], ni = z.vert_n[i];
        double ej = z.vert_e[j], nj = z.vert_n[j];
        if (((ni > n) != (nj > n)) &&
            (e < (ej - ei) * (n - ni) / ((nj - ni) + 1e-12) + ei)) {
            inside = !inside;
        }
    }
    return inside;
}

inline int direction_bucket(double off_deg, double spd_scale) {
    if (std::abs(off_deg) < 6.0 && spd_scale < 0.96) return 0;  // Speed/wait
    if (off_deg >= 0.0 && off_deg < 30.0) return 1;              // Small/mod starboard
    if (off_deg >= 30.0 && off_deg < 75.0) return 2;             // Medium/wide starboard
    if (off_deg >= 75.0) return 3;                               // Hard starboard
    if (off_deg < 0.0 && off_deg > -35.0) return 4;              // Small port
    return 5;                                                    // Wide/hard port
}

inline std::pair<double, double> resolve_segment_command(
    const HelmfishControlSegment& seg,
    double fixed_seq_ref_hdg,
    double cur_los_hdg,
    double cur_int_hdg,
    double cur_leg_spd,
    double base_spd,
    double return_hdg_bias_rad
) {
    HeadingRefMode hm = resolve_segment_heading_mode(seg);
    if (hm == HeadingRefMode::DYNAMIC_ROUTE_INTERCEPT || seg.action_kind == 4) {
        return {wrap_pi(cur_int_hdg + return_hdg_bias_rad), std::max(cur_leg_spd * 0.94, base_spd * 0.94)};
    }
    if (hm == HeadingRefMode::DYNAMIC_ROUTE_LOS) {
        return {cur_los_hdg, cur_leg_spd};
    }
    if (hm == HeadingRefMode::ABSOLUTE) {
        return {seg.abs_heading_rad, seg.speed_mps};
    }
    double ref_h = seg.has_ref_heading ? seg.ref_heading_rad : fixed_seq_ref_hdg;
    return {wrap_pi(ref_h + seg.course_offset_rad), seg.speed_mps};
}

inline void write_segment_summaries(
    CandidateManoeuvrePlan& plan,
    const HelmfishControlSequence& seq,
    uint8_t cur_idx
) {
    plan.segment_count = std::max<uint8_t>(1, std::min<uint8_t>(seq.segment_count, kMaxPlanSegments));
    for (uint8_t s = 0; s < plan.segment_count; ++s) {
        const auto& src = seq.segments[s];
        auto& dst = plan.segments[s];
        HeadingRefMode hm = resolve_segment_heading_mode(src);
        dst.course_offset_rad = src.course_offset_rad;
        dst.abs_heading_rad = src.abs_heading_rad;
        dst.ref_heading_rad = src.has_ref_heading ? src.ref_heading_rad : seq.ref_heading_rad;
        dst.speed_mps = src.speed_mps;
        dst.speed_scale = src.speed_scale;
        dst.duration_s = src.duration_s;
        dst.action_kind = src.action_kind;
        dst.completed = (s < cur_idx) ? 1 : 0;
        dst.heading_mode = hm;
        dst.use_abs_heading = (hm == HeadingRefMode::ABSOLUTE) ? 1 : 0;
    }
}

HelmfishControlSequence make_single_leg_seq(
    double off_rad,
    double base_hdg_rad,
    double spd_scale,
    double base_spd_mps,
    double dur_s,
    bool relaxed = false
) {
    HelmfishControlSequence seq;
    seq.segment_count = 1;
    seq.colreg_relaxed = relaxed;
    seq.has_ref_heading = true;
    seq.ref_heading_rad = base_hdg_rad;
    seq.segments[0].course_offset_rad = off_rad;
    seq.segments[0].abs_heading_rad = wrap_pi(base_hdg_rad + off_rad);
    seq.segments[0].ref_heading_rad = base_hdg_rad;
    seq.segments[0].has_ref_heading = true;
    seq.segments[0].use_abs_heading = true;
    seq.segments[0].heading_mode = HeadingRefMode::ABSOLUTE;
    seq.segments[0].speed_scale = spd_scale;
    seq.segments[0].speed_mps = std::max(0.8, base_spd_mps * spd_scale);
    seq.segments[0].duration_s = dur_s;
    seq.segments[0].action_kind = (std::abs(off_rad) < 0.04 && spd_scale < 0.96) ? 2 : 1;
    return seq;
}

HelmfishControlSequence make_two_leg_seq(
    double off1_rad, double spd1_sc, double dur1_s,
    double off2_rad, double spd2_sc, double dur2_s,
    double base_hdg_rad, double base_spd_mps,
    bool relaxed = false
) {
    HelmfishControlSequence seq;
    seq.segment_count = 2;
    seq.colreg_relaxed = relaxed;
    seq.has_ref_heading = true;
    seq.ref_heading_rad = base_hdg_rad;
    seq.segments[0].course_offset_rad = off1_rad;
    seq.segments[0].abs_heading_rad = wrap_pi(base_hdg_rad + off1_rad);
    seq.segments[0].ref_heading_rad = base_hdg_rad;
    seq.segments[0].has_ref_heading = true;
    seq.segments[0].use_abs_heading = true;
    seq.segments[0].heading_mode = HeadingRefMode::ABSOLUTE;
    seq.segments[0].speed_scale = spd1_sc;
    seq.segments[0].speed_mps = std::max(0.8, base_spd_mps * spd1_sc);
    seq.segments[0].duration_s = dur1_s;
    seq.segments[0].action_kind = (std::abs(off1_rad) < 0.04 && spd1_sc < 0.96) ? 2 : 1;

    seq.segments[1].course_offset_rad = off2_rad;
    seq.segments[1].abs_heading_rad = wrap_pi(base_hdg_rad + off2_rad);
    seq.segments[1].ref_heading_rad = base_hdg_rad;
    seq.segments[1].has_ref_heading = true;
    seq.segments[1].use_abs_heading = true;
    seq.segments[1].heading_mode = HeadingRefMode::ABSOLUTE;
    seq.segments[1].speed_scale = spd2_sc;
    seq.segments[1].speed_mps = std::max(0.8, base_spd_mps * spd2_sc);
    seq.segments[1].duration_s = dur2_s;
    seq.segments[1].action_kind = 1;
    return seq;
}

void format_pv_string(
    char* dst,
    size_t dst_sz,
    const HelmfishControlSequence& seq,
    uint32_t blocker_id,
    double cpa_m,
    double rem_man,
    const char* wp_label
) {
    if (seq.is_no_action) {
        std::snprintf(dst, dst_sz, "PV: HOLD_ROUTE -> clear (CPA=%.0fm)", cpa_m);
        return;
    }
    const auto& s0 = seq.segments[0];
    double d0 = s0.course_offset_rad * (180.0 / kPi);
    if (seq.segment_count >= 1 && s0.action_kind == 4) {
        std::snprintf(dst, dst_sz, "PV: RECOVER %+.0fdeg(%.1fkn) -> Intercept %s (CPA=%.0fm)",
                      d0, s0.speed_mps * 1.94384, wp_label, cpa_m);
        return;
    }
    const char* a0 = (s0.speed_scale <= 0.30) ? "BRAKE"
                   : (std::abs(d0) < 3.0) ? "SLOW"
                   : (d0 >= 0.0 ? "STBD" : "PORT");
    if (seq.segment_count >= 3) {
        double d1 = seq.segments[1].course_offset_rad * (180.0 / kPi);
        double d2 = seq.segments[2].course_offset_rad * (180.0 / kPi);
        std::snprintf(
            dst, dst_sz,
            "PV: %s %+.0fdeg(%.0fs@%.1fkn) -> %+.0fdeg(%.0fs) -> %+.0fdeg -> CLEAR #%u(%.0fm, Free %.0f%%) -> %s",
            a0, d0, s0.duration_s, s0.speed_mps * 1.94384,
            d1, seq.segments[1].duration_s, d2, blocker_id, cpa_m, rem_man * 100.0, wp_label
        );
    } else if (seq.segment_count == 2) {
        double d1 = seq.segments[1].course_offset_rad * (180.0 / kPi);
        std::snprintf(
            dst, dst_sz,
            "PV: %s %+.0fdeg(%.0fs@%.1fkn) -> %+.0fdeg(%.0fs@%.1fkn) -> CLEAR #%u(%.0fm, Free %.0f%%) -> %s",
            a0, d0, s0.duration_s, s0.speed_mps * 1.94384,
            d1, seq.segments[1].duration_s, seq.segments[1].speed_mps * 1.94384,
            blocker_id, cpa_m, rem_man * 100.0, wp_label
        );
    } else {
        std::snprintf(
            dst, dst_sz,
            "PV: %s %+.0fdeg(%.0fs@%.1fkn) -> CLEAR #%u(H0=%.0fm, Free %.0f%%) -> RECOVER %s",
            a0, d0, s0.duration_s, s0.speed_mps * 1.94384, blocker_id, cpa_m, rem_man * 100.0, wp_label
        );
    }
}

}  // namespace

StrategicNavigator::StrategicNavigator(const StrategicPlannerConfig& cfg)
    : cfg_(cfg),
      threats_(kMaxThreats),
      cands_(static_cast<size_t>(kMaxVessels)),
      occ_min_clear_(static_cast<size_t>(kTimeBands * kPolarSectors), 9999.0) {
    corridors_.reserve(16);
    beam_pool_.reserve(256);
    prefix_pool_.reserve(128);
    depth_pool_.reserve(512);
    challenger_pool_.reserve(24);
}

double StrategicNavigator::elapsed_us_since(std::chrono::steady_clock::time_point start) const {
    return std::chrono::duration<double, std::micro>(cfg_.budget_clock() - start).count();
}

struct StrategicNavigator::PersistentWorkerPool {
    explicit PersistentWorkerPool(uint32_t threads) : n_threads_(std::max<uint32_t>(1, threads)) {
        workers_.reserve(n_threads_);
        for (uint32_t t = 0; t < n_threads_; ++t) {
            workers_.emplace_back([this, t]() { worker_loop(t); });
        }
    }
    ~PersistentWorkerPool() {
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = true;
        }
        cv_start_.notify_all();
        for (auto& w : workers_) {
            if (w.joinable()) w.join();
        }
    }
    uint32_t size() const { return n_threads_; }

    template <typename Fn>
    std::pair<uint64_t, uint64_t> parallel_for(size_t count, Fn&& fn) {
        if (count == 0) return {};
        {
            std::lock_guard<std::mutex> lk(mu_);
            total_ = count;
            ctx_ = &fn;
            trampoline_ = [](void* p, size_t i0, size_t i1) {
                (*static_cast<Fn*>(p))(i0, i1);
            };
            pending_ = n_threads_;
            batch_cpu_ns_ = 0;
            batch_cpu_cycles_ = 0;
            ++gen_;
        }
        cv_start_.notify_all();
        std::unique_lock<std::mutex> lk(mu_);
        cv_done_.wait(lk, [this]() { return pending_ == 0; });
        return {batch_cpu_ns_, batch_cpu_cycles_};
    }

private:
    void worker_loop(uint32_t tid) {
        uint64_t seen = 0;
        std::unique_lock<std::mutex> lk(mu_);
        while (true) {
            cv_start_.wait(lk, [&]() { return stop_ || gen_ != seen; });
            if (stop_) return;
            seen = gen_;
            size_t tot = total_;
            void* ctx = ctx_;
            auto* fn = trampoline_;
            lk.unlock();
            size_t i0 = (tot * tid) / n_threads_;
            size_t i1 = (tot * (tid + 1)) / n_threads_;
            const uint64_t start_cpu = thread_cpu_time_ns();
            const uint64_t start_cycles = thread_cpu_cycles();
            if (i1 > i0) fn(ctx, i0, i1);
            const uint64_t end_cycles = thread_cpu_cycles();
            const uint64_t end_cpu = thread_cpu_time_ns();
            lk.lock();
            if (start_cpu && end_cpu >= start_cpu) batch_cpu_ns_ += end_cpu - start_cpu;
            if (start_cycles && end_cycles >= start_cycles) batch_cpu_cycles_ += end_cycles - start_cycles;
            if (--pending_ == 0) cv_done_.notify_one();
        }
    }

    uint32_t n_threads_ = 1;
    uint64_t batch_cpu_ns_ = 0;
    uint64_t batch_cpu_cycles_ = 0;
    std::vector<std::thread> workers_;
    std::mutex mu_;
    std::condition_variable cv_start_;
    std::condition_variable cv_done_;
    bool stop_ = false;
    uint64_t gen_ = 0;
    uint32_t pending_ = 0;
    size_t total_ = 0;
    void* ctx_ = nullptr;
    void (*trampoline_)(void*, size_t, size_t) = nullptr;
};

StrategicNavigator::~StrategicNavigator() = default;
StrategicNavigator::StrategicNavigator(StrategicNavigator&&) noexcept = default;
StrategicNavigator& StrategicNavigator::operator=(StrategicNavigator&&) noexcept = default;

void StrategicNavigator::init_time_grid(double grid_t[kTimeGridCount]) {
    int idx = 0;
    for (int s = 1; s <= 20; ++s) grid_t[idx++] = static_cast<double>(s);                 // 1..20 (20)
    for (int s = 22; s <= 80; s += 2) grid_t[idx++] = static_cast<double>(s);             // 22..80 (30)
    for (int s = 84; s <= 160; s += 4) grid_t[idx++] = static_cast<double>(s);            // 84..160 (20)
    for (int s = 170; s <= 300; s += 10) grid_t[idx++] = static_cast<double>(s);          // 170..300 (14)
    for (int s = 325; s <= 600; s += 25) grid_t[idx++] = static_cast<double>(s);          // 325..600 (12)
}

const char* StrategicNavigator::state_name(AvoidanceState s) {
    switch (s) {
        case AvoidanceState::MONITOR: return "MONITOR";
        case AvoidanceState::PLAN: return "PLAN";
        case AvoidanceState::COMMIT: return "COMMIT";
        case AvoidanceState::EXECUTE: return "EXECUTE";
        case AvoidanceState::VERIFY: return "VERIFY";
        case AvoidanceState::RECOVER: return "RECOVER";
        case AvoidanceState::CLEAR: return "CLEAR";
    }
    return "MONITOR";
}

const char* StrategicNavigator::profile_name(SearchProfile p) {
    switch (p) {
        case SearchProfile::AUTO: return "AUTO";
        case SearchProfile::NORMAL: return "NORMAL";
        case SearchProfile::DEEP: return "DEEP";
        case SearchProfile::EMERGENCY: return "EMERGENCY";
        case SearchProfile::SWARM_SURVIVAL: return "SWARM_SURVIVAL";
        case SearchProfile::ECO: return "ECO";
    }
    return "NORMAL";
}

const char* StrategicNavigator::termination_name(SearchTerminationReason r) {
    switch (r) {
        case SearchTerminationReason::NO_ACTION_SAFE: return "NO_ACTION_SAFE";
        case SearchTerminationReason::SAFE_PLAN_FOUND: return "SAFE_PLAN_FOUND";
        case SearchTerminationReason::COMMITTED_PLAN_VALID: return "COMMITTED_PLAN_VALID";
        case SearchTerminationReason::SEARCH_IN_PROGRESS: return "SEARCH_IN_PROGRESS";
        case SearchTerminationReason::SEARCH_BUDGET_EXHAUSTED: return "SEARCH_BUDGET_EXHAUSTED";
        case SearchTerminationReason::NO_FEASIBLE_CANDIDATE_FOUND: return "NO_FEASIBLE_CANDIDATE_FOUND";
        case SearchTerminationReason::ESCAPE_CORRIDOR_UNCERTAIN: return "ESCAPE_CORRIDOR_UNCERTAIN";
        case SearchTerminationReason::TEMPORARILY_TRAPPED: return "TEMPORARILY_TRAPPED";
        case SearchTerminationReason::UNRESOLVED_COLLISION_RISK: return "UNRESOLVED_COLLISION_RISK";
        case SearchTerminationReason::EMERGENCY_RISK_MINIMIZATION: return "EMERGENCY_RISK_MINIMIZATION";
        case SearchTerminationReason::CONFLICTING_OBLIGATIONS: return "CONFLICTING_OBLIGATIONS";
    }
    return "NO_ACTION_SAFE";
}

bool StrategicNavigator::violates_colreg(
    double course_offset_rad,
    VisibilityRegime vis,
    const TargetCollisionRisk& rk,
    bool emergency_relaxed
) {
    double off_deg = course_offset_rad * (180.0 / kPi);
    if (vis == VisibilityRegime::RESTRICTED_VISIBILITY) {
        double brg_deg = rk.bearing_rel_rad * (180.0 / kPi);
        bool is_ovtk = (rk.colreg_rule_mask & ColregRuleMask::R13_OVERTAKING) != 0;
        if (!emergency_relaxed && std::abs(brg_deg) < 90.0 && !is_ovtk && off_deg < -3.0) {
            return true;
        }
        if (!emergency_relaxed && std::abs(brg_deg) >= 85.0 && rk.closing_speed_mps > -0.1 && rk.range_now_m < 2400.0) {
            if (brg_deg > 0.0 && off_deg > 3.0) return true;
            if (brg_deg < 0.0 && off_deg < -3.0) return true;
        }
        return false;
    }

    if (!emergency_relaxed && rk.encounter == EncounterType::HEAD_ON && off_deg < -3.0) {
        return true;
    }
    if (!emergency_relaxed && rk.encounter == EncounterType::CROSSING_GIVE_WAY && off_deg < -3.0) {
        return true;
    }
    if (rk.encounter == EncounterType::CROSSING_STAND_ON &&
        rk.bearing_rel_rad < 0.0 && off_deg < -3.0) {
        // Rule 17(c) port turn prohibition unless extreme collision avoidance (passed relaxed in multi-threat emergency)
        if (!emergency_relaxed || rk.range_now_m > 340.0) {
            return true;
        }
    }
    return false;
}

void StrategicNavigator::reset() {
    state_ = AvoidanceState::MONITOR;
    last_profile_ = SearchProfile::NORMAL;
    last_term_ = SearchTerminationReason::NO_ACTION_SAFE;
    current_plan_id_ = 0;
    replan_count_ = 0;
    switch_count_ = 0;
    unnecessary_count_ = 0;
    blocking_id_ = 0;
    commit_start_s_ = -1e9;
    segment_start_s_ = -1e9;
    last_search_s_ = -1e9;
    last_switch_time_s_ = -1e9;
    last_challenger_pool_t_s_ = -1e9;
    last_incumbent_score_ = 0.0;
    last_best_challenger_score_ = 0.0;
    last_best_challenger_cpa_ = 0.0;
    last_best_challenger_max_xte_ = 0.0;
    last_best_challenger_rec_s_ = 0.0;
    last_best_challenger_off_rad_ = 0.0;
    last_best_challenger_spd_mps_ = 0.0;
    last_challenger_count_ = 0;
    last_challenger_strategy_ = 0;
    last_challenger_accepted_ = 0;
    challenger_round_cursor_ = 0;
    for (int i = 0; i < 5; ++i) strategy_eval_counts_[i] = 0;
    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "NONE");
    std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), "HOLD_INCUMBENT");
    challenger_pool_.clear();
    committed_seq_ = HelmfishControlSequence{};
    current_seg_idx_ = 0;
    committed_rel_offset_rad_ = 0.0;
    committed_abs_hdg_rad_ = 0.0;
    committed_speed_scale_ = 1.0;
    committed_speed_mps_ = 6.0;
    committed_hold_s_ = 120.0;
    recover_since_s_ = -1e9;
    clear_since_s_ = -1e9;
    recover_cmd_hdg_rad_ = 0.0;
    recover_cmd_spd_mps_ = 6.0;
    emergency_relaxed_used_ = false;
    emergency_action_active_ = false;
    last_req_depth_ = 3;
    last_done_depth_ = 1;
    last_beam_width_ = 12;
    last_refinement_ = 0;
    last_cands_gen_ = 0;
    last_cands_rej_ = 0;
    last_rollouts_ = 0;
    last_corridors_found_ = 0;
    last_rem_manoeuvrability_ = 1.0;
    last_entrapment_risk_ = 0.0;
    std::snprintf(last_reason_, sizeof(last_reason_), "NO_ACTION_SAFE");
    std::snprintf(last_diag_, sizeof(last_diag_), "Normal route monitoring");
    std::snprintf(last_pv_, sizeof(last_pv_), "PV: Hold planned route (no action required)");
    threat_count_ = 0;
}

void StrategicNavigator::build_threat_hypotheses(
    const TrafficVesselTelemetry* targets,
    const VesselPredictionResult* tgt_preds,
    const TargetCollisionRisk* risks,
    size_t count,
    const WorldPolygonZone* zones,
    size_t zone_count
) {
    zones_cache_.clear();
    if (zones != nullptr && zone_count > 0) {
        size_t zkeep = std::min<size_t>(zone_count, 24);
        zones_cache_.assign(zones, zones + zkeep);
    }

    if (cands_.size() < static_cast<size_t>(kMaxVessels)) {
        cands_.resize(static_cast<size_t>(kMaxVessels));
    }

    // Build sorted target_id -> index map so lookups stay O(N log N)
    size_t n_cand = 0;
    for (size_t r = 0; r < count && n_cand < kMaxVessels; ++r) {
        const auto& rk = risks[r];
        size_t tj = count;
        if (r < count && targets[r].active && targets[r].vessel_id == rk.target_id) {
            tj = r;
        } else {
            for (size_t j = 0; j < count; ++j) {
                if (targets[j].active && targets[j].vessel_id == rk.target_id) {
                    tj = j;
                    break;
                }
            }
        }
        if (tj >= count) continue;

        double ecpa = std::min(rk.linear_cpa_m, rk.nonlinear_cpa_m);
        // Include BOTH low-CPA vessels AND all nearby vessels (< 2600m) reachable via escape manoeuvres!
        double eff_range_w = rk.range_now_m * 0.42;
        double urg = std::min(ecpa + 0.12 * rk.range_now_m, eff_range_w + 180.0);
        if (rk.risk_tier == RiskTier::CRITICAL || rk.range_now_m < 950.0) urg *= 0.35;
        else if (rk.risk_tier == RiskTier::HIGH || rk.range_now_m < 2200.0) urg *= 0.60;
        if (targets[tj].is_swarm) urg *= 0.72;
        if (rk.range_now_m < 6800.0 || ecpa < 1600.0) {
            cands_[n_cand++] = {r, tj, urg};
        }
    }

    size_t keep = std::min(n_cand, kMaxThreats);
    if (n_cand > keep) {
        std::nth_element(cands_.begin(), cands_.begin() + static_cast<ptrdiff_t>(keep),
                         cands_.begin() + static_cast<ptrdiff_t>(n_cand),
                         [](const CandScratch& a, const CandScratch& b) { return a.urgency < b.urgency; });
    }

    double grid_t[kTimeGridCount];
    init_time_grid(grid_t);

    if (threats_.size() < kMaxThreats) threats_.resize(kMaxThreats);
    threat_count_ = keep;
    for (size_t k = 0; k < keep; ++k) {
        size_t r = cands_[k].risk_idx;
        size_t i = cands_[k].tgt_idx;
        const auto& tg = targets[i];
        const auto& tp = tgt_preds[i];
        ThreatTrack& tr = threats_[k];
        tr.valid = true;
        tr.vessel_id = tg.vessel_id;
        tr.loa_m = tg.loa_m;
        tr.hull_radius_sum_m = 0.5 * (cfg_.own_loa_m + tg.loa_m) * 0.45;
        tr.init_e = tg.state[0];
        tr.init_n = tg.state[1];
        tr.range_now_m = risks[r].range_now_m;
        tr.closing_mps = risks[r].closing_speed_mps;
        tr.policy = tg.behavior_policy;
        tr.is_swarm = tg.is_swarm;
        tr.risk = risks[r];

        auto vt0 = body_to_earth_vel({tg.state[3], tg.state[4]}, tg.state[2]);
        double v_spd = std::hypot(vt0[0], vt0[1]);
        double cog = (v_spd > 0.25) ? std::atan2(vt0[0], vt0[1]) : tg.state[2];

        // H1: Cautious speed trim + starboard give-way turn variation
        double h1_spd0 = v_spd * 0.78;
        double h1_hdg1 = wrap_pi(cog + 0.28);
        double h1_spd1 = v_spd * 0.88;

        // H2: Adversarial/unexpected maneuver variation (port blunder or swarm faster intercept)
        double h2_hdg = tg.is_swarm ? cog : wrap_pi(cog - 0.26);
        double h2_spd = tg.is_swarm ? (v_spd * 1.12) : (v_spd * 0.98);

        for (int g = 0; g < kTimeGridCount; ++g) {
            double t = grid_t[g];
            if (t <= 120.0 && tp.valid) {
                int s_idx = std::min(kHorizonSteps - 1, static_cast<int>(t) - 1);
                tr.h0_e[g] = tp.trajectory[s_idx * 6 + 0];
                tr.h0_n[g] = tp.trajectory[s_idx * 6 + 1];
            } else if (tp.valid) {
                // Physics/kinematic extrapolation explicitly past causal 120s neural boundary
                double e120 = tp.trajectory[(kHorizonSteps - 1) * 6 + 0];
                double n120 = tp.trajectory[(kHorizonSteps - 1) * 6 + 1];
                double psi120 = tp.trajectory[(kHorizonSteps - 1) * 6 + 2];
                auto v120 = body_to_earth_vel(
                    {tp.trajectory[(kHorizonSteps - 1) * 6 + 3], tp.trajectory[(kHorizonSteps - 1) * 6 + 4]},
                    psi120
                );
                double dt_ext = t - 120.0;
                tr.h0_e[g] = e120 + v120[0] * dt_ext;
                tr.h0_n[g] = n120 + v120[1] * dt_ext;
            } else {
                tr.h0_e[g] = tg.state[0] + vt0[0] * t;
                tr.h0_n[g] = tg.state[1] + vt0[1] * t;
            }

            if (t <= 55.0) {
                tr.h1_e[g] = tg.state[0] + std::sin(cog) * h1_spd0 * t;
                tr.h1_n[g] = tg.state[1] + std::cos(cog) * h1_spd0 * t;
            } else {
                tr.h1_e[g] = tg.state[0] + std::sin(cog) * h1_spd0 * 55.0 + std::sin(h1_hdg1) * h1_spd1 * (t - 55.0);
                tr.h1_n[g] = tg.state[1] + std::cos(cog) * h1_spd0 * 55.0 + std::cos(h1_hdg1) * h1_spd1 * (t - 55.0);
            }

            if (t <= 30.0) {
                tr.h2_e[g] = tr.h0_e[g];
                tr.h2_n[g] = tr.h0_n[g];
            } else {
                tr.h2_e[g] = tg.state[0] + vt0[0] * 30.0 + std::sin(h2_hdg) * h2_spd * (t - 30.0);
                tr.h2_n[g] = tg.state[1] + vt0[1] * 30.0 + std::cos(h2_hdg) * h2_spd * (t - 30.0);
            }

            // Bounded realistic position uncertainty without exploding future corridor locks
            double pad = tg.pos_std_m + 0.09 * std::min(t, 160.0);
            tr.unc_pad_m[g] = clamp_val(pad, 6.0, 26.0);
        }
    }
}

void StrategicNavigator::discover_space_time_corridors(
    const State6& own_state,
    const RouteProgress& route
) {
    corridors_.clear();
    std::fill(occ_min_clear_.begin(), occ_min_clear_.end(), 2200.0);

    double grid_t[kTimeGridCount];
    init_time_grid(grid_t);
    double ref_spd = std::max(3.5, route.planned_speed_mps > 0.5 ? route.planned_speed_mps : std::hypot(own_state[3], own_state[4]));
    double ref_hdg = route.heading_setpoint_rad;

    // Band boundaries in time grid indices:
    // B0: 0..45s, B1: 45..120s, B2: 120..240s, B3: 240..420s
    const int band_idx_end[kTimeBands] = {33, 60, 78, 89};

    for (int s = 0; s < kPolarSectors; ++s) {
        double rel_deg = -180.0 + s * 10.0;
        double ray_hdg = wrap_pi(ref_hdg + rel_deg * (kPi / 180.0));
        double dir_e = std::sin(ray_hdg);
        double dir_n = std::cos(ray_hdg);
        double turn_penalty_dist = std::abs(rel_deg) * 2.2;  // account for turning arc lag

        int g_start = 0;
        for (int b = 0; b < kTimeBands; ++b) {
            double min_clr = 2200.0;
            for (int g = g_start; g < band_idx_end[b]; g += 2) {
                double t = grid_t[g];
                double adv = std::max(0.0, ref_spd * t - turn_penalty_dist);
                double oe = own_state[0] + dir_e * adv;
                double on = own_state[1] + dir_n * adv;

                for (size_t k = 0; k < threat_count_; ++k) {
                    const auto& tr = threats_[k];
                    double d = std::hypot(tr.h0_e[g] - oe, tr.h0_n[g] - on) - tr.unc_pad_m[g] * 0.65;
                    min_clr = std::min(min_clr, d);
                }
                for (const auto& z : zones_cache_) {
                    if ((z.type == HazardZoneType::COAST_SHOAL || z.type == HazardZoneType::CHANNEL_BOUNDARY) &&
                        point_inside_polygon_zone(z, oe, on, 45.0)) {
                        min_clr = std::min(min_clr, 20.0);
                    }
                }
            }
            occ_min_clear_[b * kPolarSectors + s] = min_clr;
            g_start = band_idx_end[b];
        }
    }

    // Extract contiguous open corridors (clearance >= 175m across immediate/medium horizon, or delayed open by B1)
    double open_thresh = cfg_.safe_sep_m * 0.90;
    int s = 0;
    while (s < kPolarSectors) {
        double b0 = occ_min_clear_[0 * kPolarSectors + s];
        double b1 = occ_min_clear_[1 * kPolarSectors + s];
        double b2 = occ_min_clear_[2 * kPolarSectors + s];
        bool ok_now = (b0 >= open_thresh && b1 >= open_thresh);
        bool ok_delayed = (!ok_now && b1 >= open_thresh && b2 >= open_thresh);
        if (!ok_now && !ok_delayed) {
            ++s;
            continue;
        }
        int s0 = s;
        double best_clr = std::min(ok_now ? b0 : b1, b1);
        double best_angle = -180.0 + s * 10.0;
        double max_clr_in_run = best_clr;
        while (s < kPolarSectors) {
            double cb0 = occ_min_clear_[0 * kPolarSectors + s];
            double cb1 = occ_min_clear_[1 * kPolarSectors + s];
            double cb2 = occ_min_clear_[2 * kPolarSectors + s];
            bool match = ok_now ? (cb0 >= open_thresh && cb1 >= open_thresh)
                                : (cb1 >= open_thresh && cb2 >= open_thresh);
            if (!match) break;
            double score_clr = std::min(cb1, ok_now ? cb0 : cb2);
            if (score_clr > max_clr_in_run) {
                max_clr_in_run = score_clr;
                best_angle = -180.0 + s * 10.0;
            }
            best_clr = std::max(best_clr, score_clr);
            ++s;
        }
        int run_len = s - s0;
        double mid_deg = -180.0 + 0.5 * (s0 + s - 1) * 10.0;
        double pick_deg = (run_len >= 3) ? (0.5 * mid_deg + 0.5 * best_angle) : mid_deg;
        CorridorInfo ci;
        ci.bearing_rel_rad = wrap_pi(pick_deg * (kPi / 180.0));
        ci.width_deg = run_len * 10.0;
        ci.start_t_s = ok_now ? 0.0 : 45.0;
        ci.open_until_s = (occ_min_clear_[2 * kPolarSectors + s0] >= open_thresh) ? 240.0 : 120.0;
        ci.clear_dist_m = best_clr;
        // Dynamically reachable if turn <= 135 deg in open waters (or 155 deg urgent)
        ci.reachable = std::abs(pick_deg) <= 135.0;
        if (ci.reachable) corridors_.push_back(ci);
    }

    std::sort(corridors_.begin(), corridors_.end(), [](const CorridorInfo& a, const CorridorInfo& b) {
        if ((a.start_t_s == 0.0) != (b.start_t_s == 0.0)) return a.start_t_s < b.start_t_s;
        double sa = a.clear_dist_m + a.width_deg * 2.5 - std::abs(a.bearing_rel_rad) * 140.0;
        double sb = b.clear_dist_m + b.width_deg * 2.5 - std::abs(b.bearing_rel_rad) * 140.0;
        return sa > sb;
    });
    last_corridors_found_ = static_cast<uint16_t>(corridors_.size());
}

double StrategicNavigator::compute_entrapment_freedom(
    double t_start_s,
    double e0,
    double n0,
    double psi0,
    double spd0
) const {
    if (threat_count_ == 0) return 1.0;
    double grid_t[kTimeGridCount];
    init_time_grid(grid_t);
    int g_begin = 0;
    while (g_begin < kTimeGridCount && grid_t[g_begin] < t_start_s) ++g_begin;
    if (g_begin >= kTimeGridCount) return 1.0;

    static constexpr int kRays = 13;  // -90..+90 every 15 deg
    double test_spd = std::max(4.0, spd0);
    double safe_req = cfg_.narrow_safe_sep_m;
    int clear_rays = 0;

    for (int r = 0; r < kRays; ++r) {
        double off = (-90.0 + r * 15.0) * (kPi / 180.0);
        double hdg = wrap_pi(psi0 + off);
        double se = std::sin(hdg), cn = std::cos(hdg);
        bool ray_ok = true;
        for (int g = g_begin; g < kTimeGridCount && grid_t[g] <= t_start_s + 95.0; g += 3) {
            double dt = grid_t[g] - t_start_s;
            double oe = e0 + se * test_spd * dt;
            double on = n0 + cn * test_spd * dt;
            for (size_t k = 0; k < threat_count_; ++k) {
                const auto& tr = threats_[k];
                double d = std::hypot(tr.h0_e[g] - oe, tr.h0_n[g] - on) - tr.unc_pad_m[g] * 0.5;
                if (d < safe_req) {
                    ray_ok = false;
                    break;
                }
            }
            if (!ray_ok) break;
        }
        if (ray_ok) ++clear_rays;
    }
    return static_cast<double>(clear_rays) / static_cast<double>(kRays);
}

HelmfishEvalReport StrategicNavigator::evaluate_sequence_internal(
    const State6& own_state,
    const RouteProgress& route,
    VisibilityRegime visibility,
    WaterwayType waterway,
    const HelmfishControlSequence& seq,
    double safe_sep_m,
    int max_grid_idx,
    bool fast_screen,
    bool skip_colreg,
    double* out_surv_t,
    double* out_e30,
    double* out_n30,
    double* out_t30,
    bool eval_entrapment,
    const VoyagePlan* voyage_plan
) const {
    const double fixed_seq_ref_hdg = seq.has_ref_heading ? seq.ref_heading_rad : route.heading_setpoint_rad;
    HelmfishEvalReport rep;
    if (out_surv_t) *out_surv_t = 0.0;
    if (!seq.is_no_action && !skip_colreg && seq.segment_count > 0) {
        auto [h0_cmd, s0_cmd] = resolve_segment_command(
            seq.segments[0], fixed_seq_ref_hdg, route.heading_setpoint_rad,
            route.heading_setpoint_rad, (route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0),
            (route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0), seq.return_hdg_bias_rad
        );
        (void)s0_cmd;
        double init_off = wrap_pi(h0_cmd - route.heading_setpoint_rad);
        for (size_t k = 0; k < threat_count_; ++k) {
            if (threats_[k].range_now_m > 3400.0) continue;
            if (violates_colreg(init_off, visibility, threats_[k].risk, seq.colreg_relaxed)) {
                rep.colreg_ok = false;
                rep.feasible = false;
                return rep;
            }
        }
    }

    double grid_t[kTimeGridCount];
    init_time_grid(grid_t);
    int g_lim = clamp_val(max_grid_idx, 10, kTimeGridCount);

    double sim_e = own_state[0];
    double sim_n = own_state[1];
    double sim_psi = own_state[2];
    double sim_u = std::max(0.8, std::hypot(own_state[3], own_state[4]));
    double sim_r = own_state[5];
    double base_spd = (route.planned_speed_mps > 0.5) ? route.planned_speed_mps : 6.0;

    RouteSimContext rctx = RouteSimContext::build(own_state, route, voyage_plan);
    uint32_t sim_leg = rctx.init_leg;
    double cur_xte = route.cross_track_error_m;
    double cur_along = route.along_track_m;
    double cur_xtd_lim = std::max(45.0, route.xtd_limit_m);
    double cur_leg_chi = route.leg_course_rad;
    double cur_leg_spd = base_spd;
    double cur_los_hdg = route.heading_setpoint_rad;
    double cur_int_hdg = route.heading_setpoint_rad;
    double cur_cum_s = rctx.init_cum_s;
    rctx.project(sim_e, sim_n, sim_u, 0.028, sim_leg, cur_xte, cur_along, cur_xtd_lim,
                 cur_leg_chi, cur_leg_spd, cur_los_hdg, cur_int_hdg, cur_cum_s,
                 nullptr, nullptr, (threat_count_ >= 32));

    // Precompute segment end times
    double seg_end_t[kMaxPlanSegments]{};
    double acc_t = 0.0;
    for (uint8_t s = 0; s < seq.segment_count && s < kMaxPlanSegments; ++s) {
        acc_t += std::max(8.0, seq.segments[s].duration_s);
        seg_end_t[s] = acc_t;
    }
    bool is_hold_clear = (!seq.is_no_action && seq.segment_count > 0 &&
                          seq.segments[seq.segment_count - 1].action_kind == 3);
    bool is_explicit_recover = (!seq.is_no_action && seq.segment_count > 0 &&
                                seq.segments[0].action_kind == 4);

    double prev_t = 0.0;
    int prev_g = -1;
    int stride = fast_screen ? 2 : 1;
    double eval_e_anchor = sim_e, eval_n_anchor = sim_n, eval_psi_anchor = sim_psi, eval_spd_anchor = sim_u;
    double eval_anchor_t = 60.0;

    double path_len_m = 0.0;
    double swept_heading_rad = 0.0;
    double max_xte = std::abs(cur_xte);
    double int_xte = 0.0;
    double max_corr_excess = std::max(0.0, std::abs(cur_xte) - cur_xtd_lim);
    double corr_viol_s = 0.0;
    double recov_t_s = -1.0;
    bool left_corridor = (std::abs(cur_xte) > 25.0);

    int pt_out_idx = 0;
    double max_t_pt = 10.0;

    int g = 0;
    while (g < g_lim) {
        double cur_t = grid_t[g];
        double dt_step = cur_t - prev_t;
        double oe_prev = sim_e;
        double on_prev = sim_n;

        // Sub-step hydrodynamic ownship surrogate (fine substeps near turns, coarser late straight leg for speed)
        double max_sub_h = (cur_t <= 90.0) ? 2.5 : 4.5;
        int n_sub = (dt_step > max_sub_h + 0.1) ? static_cast<int>(std::ceil(dt_step / max_sub_h)) : 1;
        double h = dt_step / static_cast<double>(n_sub);

        for (int sb = 0; sb < n_sub; ++sb) {
            double t_now = prev_t + (sb + 1) * h;
            double spd_factor = clamp_val(sim_u / 5.5, 0.45, 1.25);
            double r_cap = (seq.colreg_relaxed ? 0.032 : 0.026) * spd_factor;

            double des_hdg = cur_los_hdg;
            double des_spd = cur_leg_spd;
            bool in_avoid_seg = false;

            if (!seq.is_no_action && !is_explicit_recover) {
                for (uint8_t s = 0; s < seq.segment_count; ++s) {
                    if (t_now <= seg_end_t[s]) {
                        auto cmd_hs = resolve_segment_command(
                            seq.segments[s], fixed_seq_ref_hdg, cur_los_hdg, cur_int_hdg,
                            cur_leg_spd, base_spd, seq.return_hdg_bias_rad
                        );
                        des_hdg = cmd_hs.first;
                        des_spd = cmd_hs.second;
                        in_avoid_seg = true;
                        break;
                    }
                }
                if (!in_avoid_seg) {
                    if (is_hold_clear) {
                        // In SWARM_SURVIVAL, keep evasive flank heading; in dense traffic (DEEP), hold parallel
                        // route leg course briefly before gently intercepting back onto the fairway.
                        if (t_now <= acc_t + 95.0) {
                            des_hdg = cur_leg_chi;
                            des_spd = std::max(cur_leg_spd * 0.96, seq.segments[seq.segment_count - 1].speed_mps);
                        } else {
                            des_hdg = wrap_pi(cur_int_hdg + seq.return_hdg_bias_rad);
                            des_spd = std::max(cur_leg_spd * 0.96, base_spd * 0.95);
                        }
                    } else {
                        des_hdg = wrap_pi(cur_int_hdg + seq.return_hdg_bias_rad);
                        des_spd = std::max(cur_leg_spd * 0.96, base_spd * 0.95);
                    }
                }
            } else if (is_explicit_recover) {
                des_hdg = wrap_pi(cur_int_hdg + seq.return_hdg_bias_rad);
                des_spd = std::max(cur_leg_spd * 0.96, base_spd * 0.95);
            }

            double h_err = wrap_pi(des_hdg - sim_psi);
            double des_r = clamp_val(0.085 * h_err, -r_cap, r_cap);
            double tau_r = 2.4;
            sim_r += (des_r - sim_r) * (1.0 - std::exp(-h / tau_r));
            double r_mid = sim_r;

            double max_du = (des_spd >= sim_u) ? (0.12 * h) : (0.24 * h);
            sim_u += clamp_val(des_spd - sim_u, -max_du, max_du);
            sim_u = clamp_val(sim_u, 0.6, 10.5);

            double psi_mid = wrap_pi(sim_psi + 0.5 * r_mid * h);
            double sway_v = -0.14 * r_mid * cfg_.own_loa_m * 0.45;
            auto vel_en = body_to_earth_vel({sim_u, sway_v}, psi_mid);
            double step_e = vel_en[0] * h;
            double step_n = vel_en[1] * h;
            sim_e += step_e;
            sim_n += step_n;
            path_len_m += std::hypot(step_e, step_n);
            sim_psi = wrap_pi(sim_psi + r_mid * h);
            swept_heading_rad += std::abs(r_mid * h);
        }

        // Update route projection at grid point cur_t for XTE / corridor / recovery metrics
        rctx.project(sim_e, sim_n, sim_u, 0.026, sim_leg, cur_xte, cur_along, cur_xtd_lim,
                     cur_leg_chi, cur_leg_spd, cur_los_hdg, cur_int_hdg, cur_cum_s,
                     nullptr, nullptr, (threat_count_ >= 32));
        double abs_xte = std::abs(cur_xte);
        max_xte = std::max(max_xte, abs_xte);
        int_xte += abs_xte * dt_step;
        double corr_ex = std::max(0.0, abs_xte - cur_xtd_lim);
        max_corr_excess = std::max(max_corr_excess, corr_ex);
        if (corr_ex > 0.0) corr_viol_s += dt_step;
        if (abs_xte > 28.0 || std::abs(wrap_pi(sim_psi - cur_leg_chi)) > (10.0 * kPi / 180.0)) {
            left_corridor = true;
        }
        bool in_rec_band = (abs_xte <= std::max(28.0, 0.35 * cur_xtd_lim)) &&
                           (std::abs(wrap_pi(sim_psi - cur_leg_chi)) <= (10.0 * kPi / 180.0));
        if (!in_rec_band) {
            recov_t_s = -1.0;
        } else if (recov_t_s < 0.0 && (is_explicit_recover || cur_t >= std::min(acc_t, 20.0))) {
            recov_t_s = cur_t;
        }

        if (out_e30 && cur_t >= max_t_pt - 0.1 && pt_out_idx < CandidateManoeuvrePlan::kCandPts) {
            out_e30[pt_out_idx] = sim_e;
            out_n30[pt_out_idx] = sim_n;
            out_t30[pt_out_idx] = cur_t;
            ++pt_out_idx;
            max_t_pt += 10.0;
        }

        if (std::abs(cur_t - acc_t) < dt_step + 0.5 && cur_t <= acc_t + 15.0) {
            eval_e_anchor = sim_e;
            eval_n_anchor = sim_n;
            eval_psi_anchor = sim_psi;
            eval_spd_anchor = sim_u;
            eval_anchor_t = cur_t;
        }

        // Check static spatial hazard polygons (shoals / restricted channel boundaries) from cur_t > 2.0s
        if (cur_t > 2.0 && !zones_cache_.empty()) {
            for (const auto& z : zones_cache_) {
                if ((z.type == HazardZoneType::COAST_SHOAL || z.type == HazardZoneType::CHANNEL_BOUNDARY) &&
                    point_inside_polygon_zone(z, sim_e, sim_n, 28.0)) {
                    rep.hazard_clear = false;
                    rep.feasible = false;
                    rep.worst_hull_clearance_m = 0.0;
                    rep.min_immediate_cpa_m = 0.0;
                    rep.worst_ref_sep_m = 0.0;
                    rep.worst_cpa_h0 = 0.0;
                    rep.worst_cpa_all_hyp = 0.0;
                    if (out_surv_t) *out_surv_t = prev_t;
                    return rep;
                }
            }
        }

        // Swept continuous distance check against all relevant threats (with fast L1 spatial cull!)
        double cull_limit = std::max(safe_sep_m, 220.0) + 180.0;
        for (size_t k = 0; k < threat_count_; ++k) {
            const auto& tr = threats_[k];
            double te1 = tr.h0_e[g];
            double tn1 = tr.h0_n[g];

            // Ultra-fast Manhattan pre-check skips 80%+ non-intersecting pairs cleanly
            if (std::abs(te1 - sim_e) + std::abs(tn1 - sim_n) > cull_limit * 1.48 &&
                std::abs(te1 - oe_prev) + std::abs(tn1 - on_prev) > cull_limit * 1.65) {
                continue;
            }

            double te0 = (prev_g >= 0) ? tr.h0_e[prev_g] : tr.init_e;
            double tn0 = (prev_g >= 0) ? tr.h0_n[prev_g] : tr.init_n;

            double raw_d0 = swept_segment_min_dist(oe_prev, on_prev, sim_e, sim_n, te0, tn0, te1, tn1);
            double unc = tr.unc_pad_m[g];
            double d_eff = raw_d0 - ((cur_t <= 180.0) ? unc : (0.65 * unc));
            double hull_clr = raw_d0 - tr.hull_radius_sum_m;

            double h1_e0 = (prev_g >= 0) ? tr.h1_e[prev_g] : tr.init_e;
            double h1_n0 = (prev_g >= 0) ? tr.h1_n[prev_g] : tr.init_n;
            double raw_d1 = swept_segment_min_dist(oe_prev, on_prev, sim_e, sim_n, h1_e0, h1_n0, tr.h1_e[g], tr.h1_n[g]);

            double raw_d2 = fast_screen
                ? raw_d0
                : std::hypot(tr.h2_e[g] - sim_e, tr.h2_n[g] - sim_n);

            double d_hyp = std::min(d_eff, std::min(raw_d1 - 0.55 * unc, raw_d2 - 0.50 * unc));

            double pref_req = (tr.risk.encounter == EncounterType::BEING_OVERTAKEN)
                                  ? std::min(safe_sep_m, std::max(120.0, tr.hull_radius_sum_m + 40.0))
                                  : safe_sep_m;
            if (tr.loa_m > 160.0) pref_req = std::max(pref_req, tr.hull_radius_sum_m + 55.0);
            if (waterway == WaterwayType::NARROW_CHANNEL) pref_req = std::min(pref_req, cfg_.narrow_safe_sep_m);

            // Hard admissibility tracks safe_sep_m passed in by current escalation tier
            // (primary tier uses full safe_sep 172..188m; progressive tight-corridor fallback uses narrow_sep ~126m).
            // For very distant targets (>1800m now) encountered well after avoidance completes (>190s & >acc_t+45s),
            // require hull clearance without letting 4-5 min straight-line extrapolations deadlock present avoidance.
            bool far_future_post_recover = (threat_count_ < 32) &&
                                           (cur_t > std::max(acc_t + 45.0, 190.0)) &&
                                           (tr.range_now_m > 1800.0);
            double tier_req = std::max(tr.hull_radius_sum_m + 46.0, pref_req);
            double hard_req = far_future_post_recover
                ? (tr.hull_radius_sum_m + 25.0)
                : ((cur_t <= 220.0)
                    ? tier_req
                    : std::max(tr.hull_radius_sum_m + 35.0, tier_req * 0.78));

            if (raw_d0 < rep.worst_ref_sep_m) rep.worst_ref_sep_m = raw_d0;
            if (hull_clr < rep.worst_hull_clearance_m) rep.worst_hull_clearance_m = hull_clr;
            if (d_eff < rep.worst_cpa_h0) {
                rep.worst_cpa_h0 = d_eff;
                rep.worst_uncertainty_adj_m = d_eff;
                rep.blocker_id = tr.vessel_id;
            }
            if (d_hyp < rep.worst_cpa_all_hyp) rep.worst_cpa_all_hyp = d_hyp;
            if (cur_t <= 120.0 && d_eff < rep.min_immediate_cpa_m) rep.min_immediate_cpa_m = d_eff;
            if (cur_t > acc_t && d_eff < rep.recovery_worst_cpa_m) rep.recovery_worst_cpa_m = d_eff;

            if (d_eff < pref_req) {
                ++rep.secondary_conflicts;
                rep.secondary_risk_score += clamp_val((pref_req - d_eff) / std::max(1.0, pref_req), 0.0, 2.5);
            }
            if (raw_d0 < 2.2 * pref_req) {
                rep.aggregate_risk += std::exp(-std::max(0.0, d_eff) / 130.0) * 0.15;
            }

            if (d_eff < hard_req || hull_clr < 20.0) {
                rep.feasible = false;
                if (out_surv_t) *out_surv_t = prev_t;
                return rep;
            }
        }

        prev_t = cur_t;
        prev_g = g;
        if (g >= g_lim - 1) break;
        g = std::min(g + stride, g_lim - 1);
    }

    if (out_surv_t) *out_surv_t = prev_t;
    rep.feasible = true;

    double eval_dur = std::max(1.0, prev_t);
    rep.route_progress_m = cur_cum_s - rctx.init_cum_s;
    rep.max_xte_m = max_xte;
    rep.integrated_xte_m_s = int_xte;
    rep.mean_xte_m = int_xte / eval_dur;
    rep.extra_distance_m = std::max(0.0, path_len_m - std::max(0.0, rep.route_progress_m));
    rep.voyage_delay_s = std::max(0.0, eval_dur - std::max(0.0, rep.route_progress_m) / std::max(1.0, base_spd));
    rep.terminal_xte_m = cur_xte;
    rep.terminal_hdg_err_rad = wrap_pi(cur_leg_chi - sim_psi);
    rep.corridor_excess_m = max_corr_excess;
    rep.corridor_violation_s = corr_viol_s;
    if (is_hold_clear) {
        rep.recovery_time_s = acc_t;
        rep.route_recovered = true;
    } else if (recov_t_s >= 0.0) {
        rep.recovery_time_s = recov_t_s;
        rep.route_recovered = true;
    } else if (!left_corridor) {
        rep.recovery_time_s = 0.0;
        rep.route_recovered = true;
    } else {
        rep.recovery_time_s = eval_dur;
        rep.route_recovered = (std::abs(cur_xte) <= std::max(40.0, 0.5 * cur_xtd_lim));
    }

    if (eval_entrapment && !fast_screen) {
        rep.remaining_manoeuvrability = compute_entrapment_freedom(
            eval_anchor_t, eval_e_anchor, eval_n_anchor, eval_psi_anchor, eval_spd_anchor
        );
        rep.entrapment_risk = 1.0 - rep.remaining_manoeuvrability;
        if (rep.remaining_manoeuvrability < 0.12 && rep.worst_cpa_h0 < safe_sep_m * 1.15) {
            rep.trapped_risk = true;
        }
    }

    // Safety-first + route-aware normalized objective (lower = better)
    double leg0_off_deg = seq.is_no_action
        ? 0.0
        : (seq.segments[0].course_offset_rad * (180.0 / kPi));
    double mean_spd_sc = 0.0;
    double min_seg_spd_sc = 1.0;
    double seg_stall_pen = 0.0;
    double sum_abs_dpsi = 0.0;
    double ctrl_effort = 0.0;
    double total_dur = 0.0;
    for (uint8_t s = 0; s < seq.segment_count; ++s) {
        double d = seq.segments[s].duration_s;
        mean_spd_sc += seq.segments[s].speed_scale * d;
        min_seg_spd_sc = std::min(min_seg_spd_sc, seq.segments[s].speed_scale);
        total_dur += d;
        double step_ang = (s == 0)
            ? std::abs(seq.segments[s].course_offset_rad)
            : std::abs(wrap_pi(seq.segments[s].abs_heading_rad - seq.segments[s - 1].abs_heading_rad));
        sum_abs_dpsi += step_ang;
        ctrl_effort += step_ang * 6.0 + std::abs(1.0 - seq.segments[s].speed_scale) * 14.0;
    }
    if (total_dur > 1.0 && !seq.is_no_action) {
        for (uint8_t s = 0; s < seq.segment_count; ++s) {
            if (seq.segments[s].speed_scale < 0.65) {
                double w = seq.segments[s].duration_s / total_dur;
                seg_stall_pen += (0.65 - seq.segments[s].speed_scale) * 32.0 * std::max(0.55, w);
            }
        }
    }
    mean_spd_sc = (total_dur > 1.0 && !seq.is_no_action) ? (mean_spd_sc / total_dur) : 1.0;
    double eff_spd_sc = seq.is_no_action ? 1.0 : (0.50 * min_seg_spd_sc + 0.50 * mean_spd_sc);
    rep.speed_efficiency = mean_spd_sc;
    rep.control_effort = ctrl_effort;

    double port_pen = (leg0_off_deg < -2.5) ? 14.0 : 0.0;
    double relax_pen = seq.colreg_relaxed ? 58.0 : 0.0;
    // COLREG Rule 8(b): discourage tiny ambiguous course nibbles (<12 deg) in open water
    double ambig_pen = (!seq.is_no_action && !is_explicit_recover && waterway != WaterwayType::NARROW_CHANNEL &&
                        std::abs(leg0_off_deg) > 1.0 && std::abs(leg0_off_deg) < 12.0)
                       ? (12.0 - std::abs(leg0_off_deg)) * 1.45
                       : 0.0;
    const bool dense_field = (threat_count_ >= 32);
    const bool convoy_field = (threat_count_ >= 4 || waterway == WaterwayType::NARROW_CHANNEL);
    const bool multi_cluster = (threat_count_ >= 4);
    double hyp_pen = 0.0;
    if (dense_field || multi_cluster) {
        hyp_pen = (rep.worst_cpa_all_hyp < safe_sep_m * 0.85)
                      ? 16.0 * (1.0 - std::max(0.0, rep.worst_cpa_all_hyp) / std::max(1.0, safe_sep_m))
                      : 0.0;
    } else {
        double hyp_floor = safe_sep_m * 0.85;
        if (rep.worst_cpa_all_hyp < hyp_floor) {
            hyp_pen = 11.5 * (1.0 - std::max(0.0, rep.worst_cpa_all_hyp) / std::max(1.0, safe_sep_m));
        }
    }
    double entrap_pen = rep.entrapment_risk * (convoy_field ? 28.0 : 20.0);
    double sec_pen = rep.secondary_risk_score * ((dense_field || multi_cluster) ? 16.0 : 9.5) + rep.aggregate_risk * 0.8;
    double seq_pen = (seq.segment_count > 1) ? (1.4 * (seq.segment_count - 1)) : 0.0;
    double stall_pen = ((mean_spd_sc < 0.50) ? (0.50 - mean_spd_sc) * 32.0 : 0.0) + seg_stall_pen;

    // Level 2/4 safety margin buffer (diminishing returns beyond robust safe_sep + buffer)
    double pref_margin = safe_sep_m + (dense_field ? 35.0 : ((multi_cluster) ? 18.0 : 12.0));
    double tight_margin_pen = (rep.worst_cpa_h0 < pref_margin)
        ? ((pref_margin - std::max(0.0, rep.worst_cpa_h0)) / (dense_field ? 35.0 : 24.0)) * (dense_field ? 4.5 : (multi_cluster ? 3.2 : 1.8))
        : 0.0;

    // Level 5/6 normalized route optimization & corridor terms (subordinate to Levels 2-4 safety/COLREG)
    double xtd_ref = std::max(65.0, cur_xtd_lim);
    double corr_w = dense_field
        ? ((waterway == WaterwayType::NARROW_CHANNEL) ? 3.2 : ((waterway == WaterwayType::TSS) ? 2.2 : 1.2))
        : ((waterway == WaterwayType::NARROW_CHANNEL) ? 4.2 : ((waterway == WaterwayType::TSS) ? 2.6 : 1.4));
    double norm_xte = dense_field
        ? ((rep.mean_xte_m / xtd_ref) * 0.90 + (rep.max_xte_m / xtd_ref) * 0.70)
        : (convoy_field
            ? ((rep.mean_xte_m / xtd_ref) * 1.25 + (rep.max_xte_m / xtd_ref) * 0.95)
            : ((rep.mean_xte_m / xtd_ref) * 1.32 + (rep.max_xte_m / xtd_ref) * 1.02));
    double norm_corridor = (dense_field || convoy_field)
        ? ((rep.corridor_excess_m / xtd_ref) * corr_w * (dense_field ? 0.65 : 0.70) + (rep.corridor_violation_s / (dense_field ? 55.0 : 45.0)) * ((dense_field ? 0.35 : 0.40) * corr_w))
        : ((rep.corridor_excess_m / xtd_ref) * corr_w * 0.72 + (rep.corridor_violation_s / 42.0) * (0.42 * corr_w));
    double norm_extra_dist = (rep.extra_distance_m / std::max(80.0, cfg_.own_loa_m * 2.0)) * (dense_field ? 0.45 : (convoy_field ? 0.55 : 0.60));
    double norm_delay = (rep.voyage_delay_s / 30.0) * (dense_field ? 0.65 : (convoy_field ? 0.75 : 0.80));
    // The open-water detour penalty includes the implicit turn back toward the route.
    // The congested-water objective continues to charge explicit command changes.
    double dpsi_ratio = (seq.is_no_action ? 0.0 : swept_heading_rad) / (40.0 * kPi / 180.0);
    double norm_hdg = dense_field
        ? ((sum_abs_dpsi / (0.5 * kPi)) * 0.90)
        : (convoy_field
            ? ((sum_abs_dpsi / (0.5 * kPi)) * 1.25)
            : (0.85 * dpsi_ratio + 0.60 * std::max(0.0, dpsi_ratio - 1.00) * dpsi_ratio));
    double norm_spd = (dense_field || convoy_field)
        ? ((1.0 - clamp_val(eff_spd_sc, 0.2, 1.0)) * 22.0 + stall_pen + (mean_spd_sc > 1.02 ? (mean_spd_sc - 1.0) * 9.0 : 0.0))
        : ((1.0 - clamp_val(eff_spd_sc, 0.2, 1.0)) * 13.5 +
           ((eff_spd_sc < 0.68) ? (0.68 - eff_spd_sc) * 26.0 : 0.0) +
           stall_pen + (mean_spd_sc > 1.02 ? (mean_spd_sc - 1.0) * 8.0 : 0.0));
    double norm_rec = is_hold_clear
        ? (3.8 + (std::abs(rep.terminal_xte_m) / xtd_ref) * (dense_field ? 0.65 : 0.75))
        : ((rep.recovery_time_s / (dense_field ? 70.0 : 60.0)) * (dense_field ? 0.55 : 0.65) +
           (std::abs(rep.terminal_xte_m) / xtd_ref) * (dense_field ? 0.65 : 0.75) +
           (std::abs(rep.terminal_hdg_err_rad) / 0.25) * (dense_field ? 0.45 : 0.50) +
           (rep.route_recovered ? 0.0 : (dense_field ? 2.2 : 2.6)));
    double route_scale = dense_field ? 0.30 : 1.0;
    double route_cost = route_scale * (norm_xte + norm_corridor + norm_extra_dist + norm_delay + norm_hdg + norm_rec) + norm_spd;

    // Diminishing returns beyond robust safety margin (prevents +55..+90 deg detours from beating proportionate turns)
    double safety_bonus = 0.0;
    if (dense_field || convoy_field) {
        double margin_cap = safe_sep_m + 160.0;
        safety_bonus = -0.026 * std::min(rep.worst_cpa_h0, margin_cap)
                       - 0.009 * std::min(rep.recovery_worst_cpa_m, margin_cap)
                       - 0.002 * clamp_val(rep.route_progress_m, -500.0, 2200.0);
    } else {
        double rob_cap = safe_sep_m + (multi_cluster ? 14.0 : 6.0);
        double ex_scale = 0.65;
        double margin_ex = std::max(0.0, rep.worst_cpa_h0 - rob_cap);
        double rec_ex = std::max(0.0, rep.recovery_worst_cpa_m - rob_cap);
        safety_bonus = -0.026 * std::min(rep.worst_cpa_h0, rob_cap)
                       - ex_scale * std::tanh(margin_ex / 40.0)
                       - 0.009 * std::min(rep.recovery_worst_cpa_m, rob_cap)
                       - (0.35 * ex_scale) * std::tanh(rec_ex / 40.0)
                       - 0.0025 * clamp_val(rep.route_progress_m, -500.0, 2200.0);
    }

    rep.score = port_pen + relax_pen + ambig_pen + hyp_pen + entrap_pen + sec_pen + seq_pen + tight_margin_pen + route_cost + safety_bonus;
    double hull_disp = (rep.worst_hull_clearance_m < 1e6) ? rep.worst_hull_clearance_m : 999.0;
    std::snprintf(
        rep.explanation, sizeof(rep.explanation),
        "MinH0=%.0fm MaxXTE=%.0fm Rec=%.0fs Extra=%.0fm Free=%.0f%% Score=%.2f",
        rep.worst_cpa_h0, rep.max_xte_m, rep.recovery_time_s, rep.extra_distance_m,
        rep.remaining_manoeuvrability * 100.0, rep.score
    );
    (void)hull_disp;
    return rep;
}

HelmfishEvalReport StrategicNavigator::evaluate_sequence(
    const HelmfishScenarioInput& input,
    const HelmfishControlSequence& seq,
    double safe_sep_m
) {
    build_threat_hypotheses(
        input.targets, input.target_preds, input.risks, input.target_count,
        input.hazard_zones, input.hazard_zone_count
    );
    return evaluate_sequence_internal(
        input.own_state, input.route, input.visibility, input.waterway,
        seq, safe_sep_m, kTimeGridCount, false, false,
        nullptr, nullptr, nullptr, nullptr, true, input.voyage_plan
    );
}

SearchProfile StrategicNavigator::resolve_search_profile(
    SearchProfile override_prof,
    bool swarm_active,
    bool urgent_emergency,
    size_t nearby_threats
) const {
    if (override_prof != SearchProfile::AUTO && override_prof != SearchProfile::ECO) return override_prof;
    if (swarm_active) return SearchProfile::SWARM_SURVIVAL;
    if (urgent_emergency) return SearchProfile::EMERGENCY;
    if (nearby_threats >= 10) return SearchProfile::DEEP;
    return SearchProfile::NORMAL;
}

void StrategicNavigator::fill_preview_points(
    CandidateManoeuvrePlan& plan,
    const State6& own_state,
    const RouteProgress& route,
    const HelmfishControlSequence& seq,
    uint8_t start_seg_idx,
    double seg_elapsed_s,
    const VoyagePlan* voyage_plan
) const {
    const double fixed_seq_ref_hdg = seq.has_ref_heading ? seq.ref_heading_rad : route.heading_setpoint_rad;
    double sim_e = own_state[0], sim_n = own_state[1], sim_psi = own_state[2];
    double sim_u = std::max(1.2, std::hypot(own_state[3], own_state[4]));
    double sim_r = own_state[5];
    double base_spd = (route.planned_speed_mps > 0.5) ? route.planned_speed_mps : 6.0;

    RouteSimContext rctx = RouteSimContext::build(own_state, route, voyage_plan);
    uint32_t sim_leg = rctx.init_leg;
    double cx = 0.0, ca = 0.0, clim = 120.0, cchi = 0.0, cspd = base_spd, clos = 0.0, cint = 0.0, csum = 0.0;

    double rem_ends[kMaxPlanSegments]{};
    double acc = 0.0;
    for (uint8_t s = start_seg_idx; s < seq.segment_count && s < kMaxPlanSegments; ++s) {
        double dur = seq.segments[s].duration_s;
        if (s == start_seg_idx) dur = std::max(5.0, dur - seg_elapsed_s);
        acc += dur;
        rem_ends[s] = acc;
    }
    bool is_hold_clear = (!seq.is_no_action && seq.segment_count > 0 &&
                          seq.segments[seq.segment_count - 1].action_kind == 3);
    bool is_explicit_recover = (!seq.is_no_action && seq.segment_count > 0 &&
                                seq.segments[0].action_kind == 4);

    for (int k = 0; k < CandidateManoeuvrePlan::kCandPts; ++k) {
        double step_start = k * 10.0;
        for (int sb = 0; sb < 5; ++sb) {
            double t = step_start + (sb + 1) * 2.0;
            double r_cap = 0.028 * clamp_val(sim_u / 5.5, 0.45, 1.25);
            rctx.project(sim_e, sim_n, sim_u, r_cap, sim_leg, cx, ca, clim, cchi, cspd, clos, cint, csum,
                         nullptr, nullptr, (threat_count_ >= 32));
            double des_hdg = clos;
            double des_spd = cspd;
            if (!seq.is_no_action && !is_explicit_recover) {
                bool found = false;
                for (uint8_t s = start_seg_idx; s < seq.segment_count; ++s) {
                    if (t <= rem_ends[s]) {
                        auto cmd_hs = resolve_segment_command(
                            seq.segments[s], fixed_seq_ref_hdg, clos, cint,
                            cspd, base_spd, seq.return_hdg_bias_rad
                        );
                        des_hdg = cmd_hs.first;
                        des_spd = cmd_hs.second;
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    if (is_hold_clear) {
                        if (t <= acc + 95.0) {
                            des_hdg = cchi;
                            des_spd = std::max(cspd * 0.96, seq.segments[seq.segment_count - 1].speed_mps);
                        } else {
                            des_hdg = cint;
                            des_spd = std::max(cspd * 0.96, base_spd * 0.95);
                        }
                    } else {
                        des_hdg = cint;
                        des_spd = std::max(cspd * 0.96, base_spd * 0.95);
                    }
                }
            } else if (is_explicit_recover) {
                des_hdg = cint;
                des_spd = std::max(cspd * 0.96, base_spd * 0.95);
            }
            double des_r = clamp_val(0.085 * wrap_pi(des_hdg - sim_psi), -r_cap, r_cap);
            sim_r += (des_r - sim_r) * (1.0 - std::exp(-2.0 / 2.4));
            double max_du = (des_spd >= sim_u) ? 0.24 : 0.48;
            sim_u = clamp_val(sim_u + clamp_val(des_spd - sim_u, -max_du, max_du), 0.5, 10.5);
            double psi_mid = wrap_pi(sim_psi + sim_r);
            auto vel = body_to_earth_vel({sim_u, -0.14 * sim_r * cfg_.own_loa_m * 0.45}, psi_mid);
            sim_e += vel[0] * 2.0;
            sim_n += vel[1] * 2.0;
            sim_psi = wrap_pi(sim_psi + sim_r * 2.0);
        }
        plan.cand_t[k] = static_cast<double>((k + 1) * 10);
        plan.cand_e[k] = sim_e;
        plan.cand_n[k] = sim_n;
    }
}

void StrategicNavigator::populate_plan_corridors(
    CandidateManoeuvrePlan& plan,
    const RouteProgress& route
) const {
    uint16_t cnt = static_cast<uint16_t>(std::min<size_t>(corridors_.size(), kMaxCorridorOverlays));
    plan.escape_corridor_count = static_cast<uint16_t>(corridors_.size());
    for (uint16_t i = 0; i < cnt; ++i) {
        const auto& c = corridors_[i];
        auto& o = plan.corridors[i];
        o.bearing_rel_rad = c.bearing_rel_rad;
        o.abs_bearing_rad = wrap_pi(route.heading_setpoint_rad + c.bearing_rel_rad);
        o.width_deg = c.width_deg;
        o.start_t_s = c.start_t_s;
        o.open_until_s = c.open_until_s;
        o.clear_dist_m = c.clear_dist_m;
        o.reachable = c.reachable ? 1 : 0;
        o.selected = (plan.manoeuvre_active &&
                      std::abs(wrap_pi(c.bearing_rel_rad - plan.course_offset_rad)) < 0.26) ? 1 : 0;
    }
}

void StrategicNavigator::evaluate_candidate_batch(
    const State6& own_state,
    const RouteProgress& route,
    VisibilityRegime visibility,
    WaterwayType waterway,
    const VoyagePlan* voyage_plan,
    double safe_sep_m,
    int grid_lim,
    bool fast,
    bool skip_colreg,
    std::vector<BeamCandidate>& batch,
    double time_limit_us
) {
    size_t nb = batch.size();
    if (nb == 0) return;
    uint32_t nt = std::min<uint32_t>(cfg_.worker_threads, 8u);
    if (nt > 1 && nb >= 24 && time_limit_us <= 0.0) {
        uint32_t use_nt = std::min<uint32_t>(nt, static_cast<uint32_t>(nb / 8));
        if (use_nt > 1) {
            if (!worker_pool_ || worker_pool_->size() != use_nt) {
                worker_pool_ = std::make_unique<PersistentWorkerPool>(use_nt);
            }
            const auto [cpu_ns, cpu_cycles] = worker_pool_->parallel_for(nb, [&](size_t i0, size_t i1) {
                for (size_t i = i0; i < i1; ++i) {
                    double surv = 0.0;
                    batch[i].report = evaluate_sequence_internal(
                        own_state, route, visibility, waterway, batch[i].seq, safe_sep_m,
                        grid_lim, fast, skip_colreg, &surv, nullptr, nullptr, nullptr, !fast, voyage_plan
                    );
                    batch[i].survival_t_s = surv;
                }
            });
            batch_cpu_ns_ += cpu_ns;
            batch_cpu_cycles_ += cpu_cycles;
            return;
        }
    }
    auto t_start_b = cfg_.budget_clock();
    for (size_t i = 0; i < nb; ++i) {
        if (time_limit_us > 0.0 && i > 0 && elapsed_us_since(t_start_b) >= time_limit_us) {
            break;
        }
        double surv = 0.0;
        batch[i].report = evaluate_sequence_internal(
            own_state, route, visibility, waterway, batch[i].seq, safe_sep_m,
            grid_lim, fast, skip_colreg, &surv, nullptr, nullptr, nullptr, !fast, voyage_plan
        );
        batch[i].survival_t_s = surv;
    }
}

CandidateManoeuvrePlan StrategicNavigator::evaluate(
    double sim_time_s,
    uint64_t tick_seq,
    uint64_t mono_ns,
    uint32_t reset_epoch,
    bool enabled,
    VisibilityRegime visibility,
    WaterwayType waterway,
    const State6& own_state,
    const RouteProgress& route,
    const TrafficVesselTelemetry* targets,
    const VesselPredictionResult* tgt_preds,
    const TargetCollisionRisk* risks,
    size_t count,
    SearchProfile profile_override,
    bool swarm_active,
    const WorldPolygonZone* hazard_zones,
    size_t hazard_zone_count,
    const VoyagePlan* voyage_plan
) {
    batch_cpu_ns_ = 0;
    batch_cpu_cycles_ = 0;
    auto t_start = cfg_.budget_clock();
    CandidateManoeuvrePlan plan;
    plan.tick_seq = tick_seq;
    plan.state_snapshot_id = tick_seq;
    plan.monotonic_ns = mono_ns;
    plan.sim_time_s = sim_time_s;
    plan.source_sim_time_s = sim_time_s;
    plan.reset_epoch = reset_epoch;
    plan.snapshot_valid = 1;
    plan.experimental_enabled = enabled ? 1 : 0;
    plan.ref_heading_rad = route.heading_setpoint_rad;
    plan.active_heading_mode = HeadingRefMode::DYNAMIC_ROUTE_LOS;
    plan.cmd_heading_rad = route.heading_setpoint_rad;
    plan.cmd_speed_mps = route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0;
    plan.horizon_s = cfg_.horizon_long_s;
    plan.replan_count = replan_count_;
    plan.plan_switch_count = switch_count_;
    plan.unnecessary_interventions = unnecessary_count_;

    if (!enabled) {
        reset();
        plan.avoidance_state = AvoidanceState::MONITOR;
        plan.search_profile = SearchProfile::NORMAL;
        plan.termination_reason = SearchTerminationReason::NO_ACTION_SAFE;
        std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "NO_ACTION_SAFE");
        std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text), "HELMFISH standby (route-following mode)");
        std::snprintf(plan.summary_text, sizeof(plan.summary_text),
                      "Route-following baseline active (HELMFISH strategic avoidance standby).");
        return plan;
    }

    build_threat_hypotheses(targets, tgt_preds, risks, count, hazard_zones, hazard_zone_count);

    double trig_cpa = (waterway == WaterwayType::NARROW_CHANNEL) ? cfg_.trigger_narrow_cpa_m : cfg_.trigger_cpa_m;
    double safe_sep = (waterway == WaterwayType::NARROW_CHANNEL) ? cfg_.narrow_safe_sep_m : cfg_.safe_sep_m;
    if (swarm_active || threat_count_ >= 40) {
        safe_sep = std::min(safe_sep, cfg_.narrow_safe_sep_m);
    }

    RouteSimContext rctx_now = RouteSimContext::build(own_state, route, voyage_plan);
    uint32_t cur_leg = rctx_now.init_leg;
    double cur_xte = route.cross_track_error_m;
    double cur_along = route.along_track_m;
    double cur_xtd_lim = std::max(45.0, route.xtd_limit_m);
    double cur_leg_chi = route.leg_course_rad;
    double cur_leg_spd = plan.cmd_speed_mps;
    double cur_los_hdg = route.heading_setpoint_rad;
    double cur_int_hdg = route.heading_setpoint_rad;
    double cur_cum_s = rctx_now.init_cum_s;
    double int_pt_e = own_state[0], int_pt_n = own_state[1];
    double own_spd_now = std::max(1.0, std::hypot(own_state[3], own_state[4]));
    rctx_now.project(own_state[0], own_state[1], own_spd_now, 0.026, cur_leg,
                     cur_xte, cur_along, cur_xtd_lim, cur_leg_chi, cur_leg_spd,
                     cur_los_hdg, cur_int_hdg, cur_cum_s, &int_pt_e, &int_pt_n, (threat_count_ >= 32));
    plan.intercept_e_m = int_pt_e;
    plan.intercept_n_m = int_pt_n;
    plan.corridor_exceeded = (std::abs(cur_xte) > cur_xtd_lim) ? 1 : 0;

    // 1. Evaluate explicit closed-loop NO-ACTION route-following baseline across 220s tactical-strategic horizon
    HelmfishControlSequence no_seq;
    no_seq.is_no_action = true;
    no_seq.has_ref_heading = true;
    no_seq.ref_heading_rad = cur_los_hdg;
    no_seq.segment_count = 1;
    no_seq.segments[0].heading_mode = HeadingRefMode::DYNAMIC_ROUTE_LOS;
    no_seq.segments[0].ref_heading_rad = cur_los_hdg;
    no_seq.segments[0].has_ref_heading = true;
    no_seq.segments[0].speed_mps = cur_leg_spd;
    no_seq.segments[0].duration_s = 220.0;
    HelmfishEvalReport no_act = evaluate_sequence_internal(
        own_state, route, visibility, waterway, no_seq, safe_sep, 76, false, true,
        nullptr, nullptr, nullptr, nullptr, true, voyage_plan
    );
    plan.no_action_cpa_m = no_act.worst_cpa_h0;
    uint32_t nodes = 1;

    // Build explicit dynamic RECOVER candidate (ahead intercept along active route, respecting turn radius)
    HelmfishControlSequence rec_seq;
    rec_seq.is_no_action = false;
    rec_seq.colreg_relaxed = false;
    rec_seq.has_ref_heading = true;
    rec_seq.ref_heading_rad = cur_los_hdg;
    rec_seq.segment_count = 1;
    rec_seq.segments[0].action_kind = 4;  // RECOVER
    rec_seq.segments[0].use_abs_heading = false;
    rec_seq.segments[0].heading_mode = HeadingRefMode::DYNAMIC_ROUTE_INTERCEPT;
    rec_seq.segments[0].ref_heading_rad = cur_los_hdg;
    rec_seq.segments[0].has_ref_heading = true;
    rec_seq.segments[0].abs_heading_rad = cur_int_hdg;
    rec_seq.segments[0].course_offset_rad = wrap_pi(cur_int_hdg - cur_los_hdg);
    rec_seq.segments[0].speed_mps = std::max(cur_leg_spd * 0.96, 2.0);
    rec_seq.segments[0].speed_scale = rec_seq.segments[0].speed_mps / std::max(1.0, cur_leg_spd);
    rec_seq.segments[0].duration_s = 120.0;

    bool colreg_trigger = false;
    bool urgent_close_conflict = false;
    bool urgent_emergency = false;
    double max_pintr = 0.0;
    uint32_t main_blocker = no_act.blocker_id;
    double min_risk_cpa = 1e9;
    size_t nearby_cnt = 0;

    for (size_t k = 0; k < threat_count_; ++k) {
        const auto& tr = threats_[k];
        const auto& rk = tr.risk;
        if (tr.range_now_m < 2800.0) ++nearby_cnt;
        max_pintr = std::max(max_pintr, rk.domain_intrusion_prob);
        double ecpa = std::min(rk.linear_cpa_m, rk.nonlinear_cpa_m);
        if (ecpa < min_risk_cpa) {
            min_risk_cpa = ecpa;
            main_blocker = rk.target_id;
        }
        bool fwd_or_beam = std::abs(rk.bearing_rel_rad) < (112.0 * kPi / 180.0);
        bool closing_now = (tr.closing_mps > -0.10);
        bool own_gw = (rk.own_role == ColregRole::GIVE_WAY ||
                       rk.own_role == ColregRole::MUTUAL_STARBOARD ||
                       rk.own_role == ColregRole::RESTRICTED_PRECAUTION ||
                       rk.own_role == ColregRole::UNCERTAIN_CONSERVATIVE);
        if (own_gw && (ecpa < trig_cpa || rk.domain_intrusion_prob > cfg_.trigger_intrusion_prob)) {
            colreg_trigger = true;
        }
        if (rk.own_role == ColregRole::STAND_ON && (rk.intervention_permitted || rk.intervention_required)) {
            colreg_trigger = true;
        }
        if (fwd_or_beam && closing_now && tr.range_now_m < 850.0 && ecpa < safe_sep + 20.0) {
            urgent_close_conflict = true;
        }
        if (rk.intervention_required || tr.range_now_m < 220.0) {
            urgent_emergency = true;
        }
    }
    plan.max_intrusion_prob = max_pintr;
    plan.relevant_target_count = static_cast<uint16_t>(threat_count_);

    SearchProfile profile = resolve_search_profile(profile_override, swarm_active, urgent_emergency, nearby_cnt);
    last_profile_ = profile;
    plan.search_profile = profile;

    double budget_us = cfg_.budget_normal_us;
    uint8_t req_depth = 3;
    uint8_t beam_w = 10;
    if (profile == SearchProfile::DEEP) {
        budget_us = cfg_.budget_deep_us;
        req_depth = 4;
        beam_w = 16;
    } else if (profile == SearchProfile::EMERGENCY) {
        budget_us = cfg_.budget_emergency_us;
        req_depth = 4;
        beam_w = 18;
    } else if (profile == SearchProfile::SWARM_SURVIVAL) {
        budget_us = cfg_.budget_swarm_us;
        req_depth = 4;
        beam_w = 22;
    }
    plan.search_budget_us = budget_us;
    plan.requested_depth = req_depth;
    plan.beam_width_used = beam_w;

    auto recover_colreg_safe = [&](double rec_off_rad) -> bool {
        bool dense_now = (threat_count_ >= 32);
        for (size_t k = 0; k < threat_count_; ++k) {
            const auto& tr = threats_[k];
            if (tr.range_now_m > (dense_now ? 1600.0 : 1200.0) || tr.closing_mps <= (dense_now ? -0.10 : -0.05)) continue;
            if (std::abs(tr.risk.bearing_rel_rad) > ((dense_now ? 108.0 : 102.0) * kPi / 180.0)) continue;
            double ecpa = std::min(tr.risk.linear_cpa_m, tr.risk.nonlinear_cpa_m);
            if (dense_now) {
                if (ecpa > safe_sep + 120.0 && tr.range_now_m > 650.0) continue;
            } else if (ecpa > safe_sep + 40.0 && tr.range_now_m > 450.0 &&
                       tr.risk.domain_intrusion_prob <= cfg_.trigger_intrusion_prob) {
                continue;
            }
            if (violates_colreg(rec_off_rad, visibility, tr.risk, false)) return false;
        }
        return true;
    };

    // 2. Active multi-segment plan progression, verification, and adaptive early recovery
    HelmfishEvalReport cur_verify{};
    HelmfishEvalReport rec_eval{};
    bool cur_verify_ok = false;
    bool rec_eval_done = false;
    bool active_commitment = (state_ == AvoidanceState::EXECUTE || state_ == AvoidanceState::VERIFY ||
                              state_ == AvoidanceState::COMMIT);
    if (emergency_action_active_ && !swarm_active && !urgent_emergency) {
        rec_eval = evaluate_sequence_internal(
            own_state, route, visibility, waterway, rec_seq, safe_sep + cfg_.recover_cpa_hysteresis_m, 84,
            false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
        );
        rec_eval_done = true;
        ++nodes;
        if (rec_eval.feasible && rec_eval.worst_cpa_h0 >= safe_sep + cfg_.recover_cpa_hysteresis_m &&
            rec_eval.worst_hull_clearance_m >= 55.0 && recover_colreg_safe(rec_seq.segments[0].course_offset_rad)) {
            emergency_action_active_ = false;
            state_ = AvoidanceState::RECOVER;
            recover_since_s_ = sim_time_s;
            recover_cmd_hdg_rad_ = cur_int_hdg;
            recover_cmd_spd_mps_ = rec_seq.segments[0].speed_mps;
            last_term_ = SearchTerminationReason::NO_ACTION_SAFE;
            std::snprintf(last_reason_, sizeof(last_reason_), "EMERGENCY_CLEAR_RECOVER");
        }
    } else if (active_commitment && !emergency_action_active_) {
        double total_dwell = sim_time_s - commit_start_s_;
        double seg_elapsed = sim_time_s - segment_start_s_;
        double cur_seg_dur = (current_seg_idx_ < committed_seq_.segment_count)
            ? committed_seq_.segments[current_seg_idx_].duration_s
            : 0.0;
        bool on_last_seg = (current_seg_idx_ + 1) >= committed_seq_.segment_count;
        if (current_seg_idx_ < committed_seq_.segment_count) {
            if (seg_elapsed >= cur_seg_dur && !on_last_seg) {
                ++current_seg_idx_;
                segment_start_s_ = sim_time_s;
                seg_elapsed = 0.0;
                const auto& nseg = committed_seq_.segments[current_seg_idx_];
                committed_abs_hdg_rad_ = nseg.abs_heading_rad;
                committed_rel_offset_rad_ = nseg.course_offset_rad;
                committed_speed_scale_ = nseg.speed_scale;
                committed_speed_mps_ = nseg.speed_mps;
                committed_hold_s_ = nseg.duration_s;
                cur_seg_dur = nseg.duration_s;
                on_last_seg = (current_seg_idx_ + 1) >= committed_seq_.segment_count;
                std::snprintf(last_reason_, sizeof(last_reason_), "SEGMENT_%u_ADVANCE",
                              static_cast<unsigned>(current_seg_idx_ + 1));
            }
        }

        HelmfishControlSequence rem_seq;
        rem_seq.is_no_action = false;
        rem_seq.colreg_relaxed = committed_seq_.colreg_relaxed;
        uint8_t out_s = 0;
        for (uint8_t s = current_seg_idx_; s < committed_seq_.segment_count && out_s < kMaxPlanSegments; ++s) {
            rem_seq.segments[out_s] = committed_seq_.segments[s];
            if (s == current_seg_idx_) {
                rem_seq.segments[out_s].duration_s = std::max(8.0, rem_seq.segments[out_s].duration_s - seg_elapsed);
            }
            ++out_s;
        }
        rem_seq.segment_count = std::max<uint8_t>(1, out_s);

        int cur_verify_grid = swarm_active ? 70 : 78;
        double hold_verify_sep = std::max(122.0, safe_sep - 22.0);
        cur_verify = evaluate_sequence_internal(
            own_state, route, visibility, waterway, rem_seq, hold_verify_sep,
            cur_verify_grid, false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
        );
        cur_verify_ok = true;
        ++nodes;

        bool encounter_still_active = false;
        if (swarm_active) {
            encounter_still_active = true;
        } else {
            for (size_t k = 0; k < threat_count_; ++k) {
                const auto& tr = threats_[k];
                double ecpa = std::min(tr.risk.linear_cpa_m, tr.risk.nonlinear_cpa_m);
                bool fwd_or_beam = std::abs(tr.risk.bearing_rel_rad) < (102.0 * kPi / 180.0);
                bool closing = (tr.closing_mps > -0.05);
                if (tr.range_now_m < 400.0 && ecpa < safe_sep + 28.0) {
                    encounter_still_active = true;
                    break;
                }
                bool blocker_active = (tr.vessel_id == blocking_id_) &&
                                      (ecpa < safe_sep + 50.0 || tr.range_now_m < 480.0);
                if (fwd_or_beam && closing && tr.range_now_m < 1150.0 &&
                    (blocker_active || ecpa < safe_sep + 30.0 ||
                     tr.risk.domain_intrusion_prob > cfg_.trigger_intrusion_prob)) {
                    encounter_still_active = true;
                    break;
                }
            }
        }

        bool segs_finished = (on_last_seg && seg_elapsed >= cur_seg_dur);
        double nom_clear_dwell = (waterway == WaterwayType::NARROW_CHANNEL) ? 22.0 : 38.0;
        double nom_clear_buf = (waterway == WaterwayType::NARROW_CHANNEL) ? 4.0 : 28.0;
        bool verified_nominal_clear = (state_ == AvoidanceState::VERIFY) && !swarm_active && (threat_count_ < 32) &&
                                      (total_dwell >= nom_clear_dwell) && no_act.feasible && no_act.hazard_clear &&
                                      (no_act.worst_cpa_h0 >= safe_sep + nom_clear_buf) &&
                                      (no_act.worst_hull_clearance_m >= 68.0) &&
                                      (no_act.worst_cpa_all_hyp >= safe_sep * 0.85);
        bool early_eligible = !swarm_active && (threat_count_ < 32) &&
                              (!encounter_still_active || verified_nominal_clear) &&
                              (total_dwell >= cfg_.min_early_recover_dwell_s);
        if ((early_eligible || segs_finished) && !urgent_emergency) {
            double rec_hyst = (waterway == WaterwayType::NARROW_CHANNEL) ? 6.0 : cfg_.recover_cpa_hysteresis_m;
            double end_hyst = (threat_count_ >= 32) ? 10.0 : ((waterway == WaterwayType::NARROW_CHANNEL) ? 2.0 : 6.0);
            double req_rec_sep = segs_finished ? (safe_sep + end_hyst) : (safe_sep + rec_hyst);
            rec_eval = evaluate_sequence_internal(
                own_state, route, visibility, waterway, rec_seq, req_rec_sep,
                84, false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
            );
            rec_eval_done = true;
            ++nodes;
            bool rec_ok = rec_eval.feasible && rec_eval.hazard_clear &&
                          rec_eval.worst_cpa_h0 >= req_rec_sep &&
                          rec_eval.worst_hull_clearance_m >= 52.0 &&
                          rec_eval.worst_cpa_all_hyp >= safe_sep * 0.85 &&
                          recover_colreg_safe(rec_seq.segments[0].course_offset_rad);
            if (rec_ok) {
                state_ = AvoidanceState::RECOVER;
                recover_since_s_ = sim_time_s;
                recover_cmd_hdg_rad_ = cur_int_hdg;
                recover_cmd_spd_mps_ = rec_seq.segments[0].speed_mps;
                last_term_ = SearchTerminationReason::NO_ACTION_SAFE;
                std::snprintf(last_reason_, sizeof(last_reason_),
                              segs_finished ? "SEGMENT_COMPLETE_RECOVER" : "THREAT_CLEAR_EARLY_RECOVER");
            }
        }

        if (state_ != AvoidanceState::RECOVER) {
            if (!cur_verify.feasible && cur_verify.min_immediate_cpa_m < cfg_.emergency_cpa_m) {
                urgent_emergency = true;
                std::snprintf(last_reason_, sizeof(last_reason_), "EMERGENCY_MARGIN_BREACH");
            } else if (total_dwell >= cfg_.min_commit_dwell_s) {
                state_ = AvoidanceState::VERIFY;
            } else {
                state_ = AvoidanceState::EXECUTE;
            }
        }
    }

    if (state_ == AvoidanceState::RECOVER || state_ == AvoidanceState::CLEAR) {
        if (!rec_eval_done) {
            rec_eval = evaluate_sequence_internal(
                own_state, route, visibility, waterway, rec_seq, safe_sep, 84,
                false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
            );
            rec_eval_done = true;
            ++nodes;
        }
        bool rec_colreg_ok = recover_colreg_safe(rec_seq.segments[0].course_offset_rad);
        double cap_xte = std::max(cfg_.clear_xte_m, 0.35 * cur_xtd_lim);
        double hdg_err_deg = std::abs(wrap_pi(cur_leg_chi - own_state[2])) * (180.0 / kPi);
        double xte_abs = std::abs(cur_xte);

        bool recovery_unsafe = (!rec_eval.feasible || !rec_eval.hazard_clear ||
                                !rec_colreg_ok || rec_eval.worst_hull_clearance_m < 42.0);
        if (state_ == AvoidanceState::CLEAR) {
            if (!no_act.feasible || (urgent_close_conflict && no_act.worst_cpa_h0 < safe_sep)) {
                recovery_unsafe = true;
            }
        } else if (urgent_close_conflict && rec_eval.worst_cpa_h0 < safe_sep + 8.0) {
            recovery_unsafe = true;
        }

        if (recovery_unsafe) {
            state_ = AvoidanceState::PLAN;
            std::snprintf(last_reason_, sizeof(last_reason_), "NEW_THREAT_ON_RECOVERY");
        } else if (state_ == AvoidanceState::RECOVER &&
                   xte_abs <= cap_xte && hdg_err_deg <= 26.0 &&
                   no_act.feasible && no_act.worst_cpa_h0 >= safe_sep + 10.0) {
            state_ = AvoidanceState::CLEAR;
            clear_since_s_ = sim_time_s;
            std::snprintf(last_reason_, sizeof(last_reason_), "RECOVERY_INTERCEPT_CLEAR");
        } else if (state_ == AvoidanceState::CLEAR &&
                   xte_abs > std::max(55.0, 0.60 * cur_xtd_lim)) {
            state_ = AvoidanceState::RECOVER;
            recover_since_s_ = sim_time_s;
            std::snprintf(last_reason_, sizeof(last_reason_), "CLEAR_XTE_RECAPTURE");
        } else if (state_ == AvoidanceState::CLEAR &&
                   xte_abs <= cfg_.clear_xte_m &&
                   hdg_err_deg <= cfg_.clear_hdg_deg &&
                   std::abs(own_state[5]) <= 0.010 &&
                   (sim_time_s - clear_since_s_) >= cfg_.clear_hold_s &&
                   no_act.feasible && no_act.worst_cpa_h0 >= safe_sep + 12.0) {
            state_ = AvoidanceState::MONITOR;
            committed_rel_offset_rad_ = 0.0;
            committed_speed_scale_ = 1.0;
            emergency_action_active_ = false;
            blocking_id_ = 0;
            last_term_ = SearchTerminationReason::NO_ACTION_SAFE;
            std::snprintf(last_reason_, sizeof(last_reason_), "ROUTE_RECAPTURED");
        }

        if (state_ == AvoidanceState::RECOVER || state_ == AvoidanceState::CLEAR) {
            bool is_rec = (state_ == AvoidanceState::RECOVER);
            const HelmfishEvalReport& active_rep = is_rec ? rec_eval : no_act;
            const HelmfishControlSequence& active_seq = is_rec ? rec_seq : no_seq;
            double cmd_h = is_rec ? cur_int_hdg : cur_los_hdg;
            double cmd_s = is_rec ? rec_seq.segments[0].speed_mps : cur_leg_spd;
            recover_cmd_hdg_rad_ = cmd_h;
            recover_cmd_spd_mps_ = cmd_s;

            plan.avoidance_state = state_;
            plan.plan_id = current_plan_id_;
            plan.plan_generation = current_plan_id_;
            plan.returning_to_route = 1;
            plan.manoeuvre_active = 0;
            plan.active_heading_mode = is_rec ? HeadingRefMode::DYNAMIC_ROUTE_INTERCEPT : HeadingRefMode::DYNAMIC_ROUTE_LOS;
            plan.cmd_heading_rad = cmd_h;
            plan.cmd_speed_mps = cmd_s;
            plan.course_offset_rad = wrap_pi(cmd_h - cur_los_hdg);
            plan.speed_scale = cmd_s / std::max(1.0, cur_leg_spd);
            plan.current_segment_idx = 0;
            write_segment_summaries(plan, active_seq, 0);
            plan.segments[0].action_kind = is_rec ? 4 : 0;
            plan.segments[0].heading_mode = plan.active_heading_mode;
            plan.segments[0].use_abs_heading = 0;
            plan.recovery_feasible = active_rep.feasible ? 1 : 0;
            plan.expected_recovery_time_s = active_rep.recovery_time_s;
            plan.max_route_deviation_m = std::max(std::abs(cur_xte), active_rep.max_xte_m);
            plan.min_predicted_cpa_m = active_rep.worst_cpa_h0;
            plan.min_hull_clearance_m = active_rep.worst_hull_clearance_m;
            plan.worst_hypothesis_cpa_m = active_rep.worst_cpa_all_hyp;
            plan.remaining_manoeuvrability = active_rep.remaining_manoeuvrability;
            plan.entrapment_risk = active_rep.entrapment_risk;
            plan.nodes_evaluated = nodes;
            plan.completed_rollouts = nodes;
            plan.termination_reason = SearchTerminationReason::NO_ACTION_SAFE;
            std::snprintf(last_diag_, sizeof(last_diag_),
                          is_rec ? "Feasible route interception (XTE=%.0fm -> WP %s)"
                                 : "Clear verify & handover to route follower",
                          cur_xte, route.active_wp_label);
            format_pv_string(last_pv_, sizeof(last_pv_), active_seq, blocking_id_,
                             active_rep.worst_cpa_h0, active_rep.remaining_manoeuvrability, route.active_wp_label);
            std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text), "%s", last_diag_);
            std::snprintf(plan.pv_text, sizeof(plan.pv_text), "%s", last_pv_);
            std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "%s", last_reason_);
            std::snprintf(plan.summary_text, sizeof(plan.summary_text),
                          "[%s P#%u] Intercepting %s (XTE=%.0fm, Hdg=%03.0f deg, CPA=%.0fm).",
                          state_name(state_), current_plan_id_, route.active_wp_label,
                          cur_xte, cmd_h * (180.0 / kPi), active_rep.worst_cpa_h0);
            fill_preview_points(plan, own_state, route, active_seq, 0, 0.0, voyage_plan);
            plan.search_us = elapsed_us_since(t_start);
            return plan;
        }
    }

    // 3. Explicit NO-ACTION discipline in MONITOR (evaluated against true closed-loop route trajectory)
    if (state_ == AvoidanceState::MONITOR) {
        bool route_clear = no_act.feasible && no_act.hazard_clear &&
                           no_act.worst_cpa_h0 >= (safe_sep + 18.0) &&
                           no_act.worst_hull_clearance_m >= 75.0 &&
                           no_act.worst_cpa_all_hyp >= (safe_sep * 0.85);
        bool must_intervene = !route_clear || urgent_close_conflict || urgent_emergency ||
                              (colreg_trigger && min_risk_cpa < safe_sep + 15.0);
        if (!must_intervene) {
            plan.avoidance_state = AvoidanceState::MONITOR;
            plan.termination_reason = SearchTerminationReason::NO_ACTION_SAFE;
            plan.min_predicted_cpa_m = no_act.worst_cpa_h0;
            plan.min_hull_clearance_m = no_act.worst_hull_clearance_m;
            plan.worst_hypothesis_cpa_m = no_act.worst_cpa_all_hyp;
            plan.remaining_manoeuvrability = no_act.remaining_manoeuvrability;
            plan.entrapment_risk = no_act.entrapment_risk;
            plan.blocking_target_id = main_blocker;
            plan.nodes_evaluated = nodes;
            plan.completed_rollouts = nodes;
            std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text),
                          "Route-following NO-ACTION verified safe across %zu threats", threat_count_);
            std::snprintf(plan.pv_text, sizeof(plan.pv_text),
                          "PV: HOLD_ROUTE -> clear (CPA=%.0fm, Free=%.0f%%)",
                          plan.min_predicted_cpa_m, no_act.remaining_manoeuvrability * 100.0);
            std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "NO_ACTION_SAFE");
            std::snprintf(plan.summary_text, sizeof(plan.summary_text),
                          "[MONITOR] Holding planned route (worst CPA=%.0fm; no unnecessary intervention).",
                          plan.min_predicted_cpa_m);
            fill_preview_points(plan, own_state, route, no_seq, 0, 0.0, voyage_plan);
            plan.search_us = elapsed_us_since(t_start);
            return plan;
        }
        state_ = AvoidanceState::PLAN;
        std::snprintf(last_reason_, sizeof(last_reason_), urgent_emergency ? "EMERGENCY_ENTRY" : "THREAT_ENTRY");
    }

    // 4. Decoupled verification + bounded persistent anytime incumbent-challenger optimization
    active_commitment = (state_ == AvoidanceState::VERIFY || state_ == AvoidanceState::EXECUTE ||
                         state_ == AvoidanceState::COMMIT);
    double base_hdg = route.heading_setpoint_rad;
    double base_spd = route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0;
    double hold_cpa_floor = std::max(122.0, std::min(safe_sep, cfg_.narrow_safe_sep_m) - 18.0);
    bool in_dwell = active_commitment && !emergency_action_active_ &&
                    ((sim_time_s - commit_start_s_) < cfg_.min_commit_dwell_s);
    bool in_cooldown = (state_ == AvoidanceState::VERIFY) &&
                       ((sim_time_s - last_search_s_) < cfg_.search_cooldown_s);
    bool incumbent_still_safe = cur_verify_ok && cur_verify.feasible &&
                                (cur_verify.worst_cpa_h0 >= hold_cpa_floor) &&
                                !urgent_emergency;

    // Event-triggered full replan if incumbent becomes unsafe or materially degrades
    if (active_commitment && !incumbent_still_safe && !in_dwell && !in_cooldown) {
        std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "BYPASS_INCUMBENT_UNSAFE");
        std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), "EVENT_TRIGGERED_REPLAN");
    }

    if (active_commitment && (incumbent_still_safe || ((in_dwell || in_cooldown) && !urgent_emergency))) {
        double incumbent_age_s = std::max(0.0, sim_time_s - commit_start_s_);
        strategy_eval_counts_[4] += 1;  // NOMINAL_CHECK continuous baseline monitoring

        // Rebase and shift persistent challenger pool to current vessel state & route reference
        double rebase_dt = (last_challenger_pool_t_s_ > -1e8 && sim_time_s > last_challenger_pool_t_s_)
            ? clamp_val(sim_time_s - last_challenger_pool_t_s_, 0.0, 20.0)
            : 0.0;
        if (rebase_dt > 0.01 && !challenger_pool_.empty()) {
            std::vector<BeamCandidate> shifted;
            shifted.reserve(challenger_pool_.size());
            for (auto& cp : challenger_pool_) {
                if (cp.seq.segment_count == 0) continue;
                cp.seq.has_ref_heading = true;
                cp.seq.ref_heading_rad = route.leg_course_rad;
                if (cp.seq.segments[0].duration_s > rebase_dt + 10.0) {
                    cp.seq.segments[0].duration_s -= rebase_dt;
                    cp.seq.segments[0].course_offset_rad = wrap_pi(cp.seq.segments[0].abs_heading_rad - route.leg_course_rad);
                    shifted.push_back(cp);
                } else if (cp.seq.segment_count > 1) {
                    for (uint8_t s = 1; s < cp.seq.segment_count; ++s) {
                        cp.seq.segments[s - 1] = cp.seq.segments[s];
                    }
                    cp.seq.segment_count -= 1;
                    cp.seq.segments[0].course_offset_rad = wrap_pi(cp.seq.segments[0].abs_heading_rad - route.leg_course_rad);
                    shifted.push_back(cp);
                }
            }
            challenger_pool_.swap(shifted);
        }
        last_challenger_pool_t_s_ = sim_time_s;

        // Re-evaluate remaining incumbent cleanly so incumbent vs challenger comparison uses the active threat snapshot
        int anytime_grid = swarm_active ? 70 : ((threat_count_ >= 32) ? kTimeGridCount : 84);
        double total_dwell = sim_time_s - commit_start_s_;
        double rem_dur = std::max(10.0, committed_hold_s_ - (sim_time_s - segment_start_s_));
        HelmfishControlSequence inc_rem_seq;
        inc_rem_seq.is_no_action = false;
        inc_rem_seq.colreg_relaxed = committed_seq_.colreg_relaxed;
        {
            uint8_t os = 0;
            for (uint8_t s = current_seg_idx_; s < committed_seq_.segment_count && os < kMaxPlanSegments; ++s) {
                inc_rem_seq.segments[os] = committed_seq_.segments[s];
                if (s == current_seg_idx_) inc_rem_seq.segments[os].duration_s = rem_dur;
                inc_rem_seq.segments[os].course_offset_rad = wrap_pi(inc_rem_seq.segments[os].abs_heading_rad - route.leg_course_rad);
                ++os;
            }
            inc_rem_seq.segment_count = std::max<uint8_t>(1, os);
        }

        double inc_score_cur = cur_verify_ok ? cur_verify.score : 0.0;
        last_challenger_accepted_ = 0;
        if (!incumbent_still_safe) {
            std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), in_dwell ? "COMMIT_DWELL_HOLD" : "COOLDOWN_HOLD");
        } else {
            std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), "INCUMBENT_OPTIMAL_VALID");
        }

        // Time-sliced background challenger optimization across 5 specialized strategies while incumbent executes cleanly
        if (incumbent_still_safe && !swarm_active && !emergency_action_active_ &&
            total_dwell >= cfg_.min_early_recover_dwell_s) {
            HelmfishEvalReport inc_cmp = evaluate_sequence_internal(
                own_state, route, visibility, waterway, inc_rem_seq, safe_sep,
                anytime_grid, false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
            );
            ++nodes;
            if (inc_cmp.feasible) inc_score_cur = inc_cmp.score;
            last_incumbent_score_ = inc_score_cur;

            std::vector<BeamCandidate> ch_batch;
            ch_batch.reserve(16);
            double leg_hdg = route.leg_course_rad;
            double cur_off_rad = wrap_pi(committed_abs_hdg_rad_ - leg_hdg);
            double cur_off_deg = cur_off_rad * (180.0 / kPi);
            double sgn_off = (cur_off_deg >= 0.0) ? 1.0 : -1.0;

            auto push_cand = [&](HelmfishControlSequence s, ChallengerStrategy st) {
                if (ch_batch.size() >= 14) return;
                if (s.segment_count > 0 && std::abs(wrap_pi(s.segments[0].abs_heading_rad - own_state[2])) > (65.0 * kPi / 180.0)) return;
                // Only consider Earth-heading challengers that preserve or reduce route leg deviation
                if (s.segment_count > 0 && std::abs(wrap_pi(s.segments[0].abs_heading_rad - leg_hdg)) > std::abs(cur_off_rad) + 0.03) return;
                s.has_ref_heading = true;
                s.ref_heading_rad = leg_hdg;
                BeamCandidate bc;
                bc.seq = s;
                bc.strategy = st;
                bc.bucket = direction_bucket(s.segments[0].course_offset_rad * (180.0 / kPi), s.segments[0].speed_scale);
                ch_batch.push_back(bc);
            };

            uint8_t round_sel = static_cast<uint8_t>(challenger_round_cursor_ % 4);
            ++challenger_round_cursor_;

            // 1. COURSE strategy: proportionate heading trims stepping back toward route without sign reversal
            if (std::abs(cur_off_deg) > 16.0) {
                const double min_deg = (waterway == WaterwayType::NARROW_CHANNEL) ? 8.0 : 14.0;
                const double cand_degs[4] = {
                    sgn_off * std::max(min_deg, std::abs(cur_off_deg) * 0.58),
                    sgn_off * std::max(min_deg, std::abs(cur_off_deg) * 0.78),
                    sgn_off * std::max(min_deg, std::abs(cur_off_deg) - 10.0),
                    sgn_off * std::max(min_deg, std::abs(cur_off_deg) - 18.0)
                };
                int lim = (round_sel == 0) ? 4 : 2;
                for (int ci = 0; ci < lim; ++ci) {
                    if (std::abs(cand_degs[ci] - cur_off_deg) < 4.5) continue;
                    double tr_dur = clamp_val(rem_dur * 0.65, 22.0, 58.0);
                    push_cand(make_single_leg_seq(cand_degs[ci] * (kPi / 180.0), leg_hdg, committed_speed_scale_, base_spd, tr_dur, committed_seq_.colreg_relaxed),
                              ChallengerStrategy::COURSE);
                }
            }

            // 2. SPEED strategy: cruise speed restoration or gentle speed trim along safe track
            if (committed_speed_scale_ < 0.94) {
                push_cand(make_single_leg_seq(cur_off_rad, leg_hdg, 1.0, base_spd, clamp_val(rem_dur * 0.70, 22.0, 62.0), committed_seq_.colreg_relaxed),
                          ChallengerStrategy::SPEED);
            } else if (round_sel == 1 && threat_count_ < 32) {
                push_cand(make_single_leg_seq(cur_off_rad * 0.78, leg_hdg, 0.85, base_spd, clamp_val(rem_dur * 0.75, 25.0, 65.0), committed_seq_.colreg_relaxed),
                          ChallengerStrategy::SPEED);
            }

            // 3. MULTISTAGE & SHORTENED HOLD strategy: prevent prolonged VERIFY plateau
            if (rem_dur > 24.0) {
                double d_half = clamp_val(rem_dur * 0.45, 14.0, 42.0);
                push_cand(make_single_leg_seq(cur_off_rad, leg_hdg, committed_speed_scale_, base_spd, d_half, committed_seq_.colreg_relaxed),
                          ChallengerStrategy::MULTISTAGE);
                if (round_sel == 2 || rem_dur > 55.0) {
                    double off2 = sgn_off * (std::max(12.0, std::abs(cur_off_deg) * 0.45)) * (kPi / 180.0);
                    push_cand(make_two_leg_seq(cur_off_rad, committed_speed_scale_, 20.0, off2, 1.0, 35.0, leg_hdg, base_spd, committed_seq_.colreg_relaxed),
                              ChallengerStrategy::MULTISTAGE);
                }
            }

            // 4. RECOVERY strategy: brief hold followed directly by route interception
            {
                HelmfishControlSequence rs = make_single_leg_seq(cur_off_rad * 0.65, leg_hdg, 1.0, base_spd, 14.0, committed_seq_.colreg_relaxed);
                rs.segment_count = 2;
                rs.segments[1] = rec_seq.segments[0];
                rs.segments[1].duration_s = 90.0;
                push_cand(rs, ChallengerStrategy::RECOVERY);
            }

            // 5. NOMINAL/POOL warm-start re-evaluation from persisted challengers
            for (size_t pi = 0; pi < challenger_pool_.size() && ch_batch.size() < 14; ++pi) {
                const auto& p = challenger_pool_[pi];
                if (p.seq.segment_count == 0) continue;
                push_cand(p.seq, (p.strategy == ChallengerStrategy::NONE) ? ChallengerStrategy::NOMINAL : p.strategy);
            }

            double slice_budget_us = (threat_count_ >= 32) ? 2400.0 : 1200.0;
            evaluate_candidate_batch(
                own_state, route, visibility, waterway, voyage_plan,
                safe_sep, anytime_grid, false, false, ch_batch, slice_budget_us
            );

            int best_idx = -1;
            double best_ch_score = 1e18;
            challenger_pool_.clear();
            for (size_t i = 0; i < ch_batch.size(); ++i) {
                const auto& bc = ch_batch[i];
                uint8_t sidx = static_cast<uint8_t>(bc.strategy);
                if (sidx >= 1 && sidx <= 5) strategy_eval_counts_[sidx - 1] += 1;
                if (bc.report.feasible && bc.report.colreg_ok && bc.report.hazard_clear) {
                    if (bc.report.score < best_ch_score) {
                        best_ch_score = bc.report.score;
                        best_idx = static_cast<int>(i);
                    }
                    if (challenger_pool_.size() < 12) challenger_pool_.push_back(bc);
                }
            }
            std::sort(challenger_pool_.begin(), challenger_pool_.end(), [](const BeamCandidate& a, const BeamCandidate& b) {
                return a.report.score < b.report.score;
            });

            last_challenger_count_ = static_cast<uint32_t>(ch_batch.size());
            if (best_idx >= 0) {
                const auto& best_c = ch_batch[best_idx];
                const auto& c0 = best_c.seq.segments[0];
                last_best_challenger_score_ = best_c.report.score;
                last_best_challenger_cpa_ = best_c.report.worst_cpa_h0;
                last_best_challenger_max_xte_ = best_c.report.max_xte_m;
                last_best_challenger_rec_s_ = best_c.report.recovery_time_s;
                last_best_challenger_off_rad_ = c0.course_offset_rad;
                last_best_challenger_spd_mps_ = c0.speed_mps;
                last_challenger_strategy_ = static_cast<uint8_t>(best_c.strategy);

                double ang_diff = std::abs(wrap_pi(c0.abs_heading_rad - committed_abs_hdg_rad_));
                double spd_diff = std::abs(c0.speed_scale - committed_speed_scale_);
                bool no_reversal = (c0.course_offset_rad * committed_rel_offset_rad_ >= -0.02);
                bool safety_ok = (best_c.report.worst_cpa_h0 >= safe_sep) &&
                                 (best_c.report.worst_hull_clearance_m >= 52.0) &&
                                 (best_c.report.worst_cpa_all_hyp >= safe_sep * (threat_count_ >= 32 ? 0.85 : 0.72));
                bool reach_ok = (std::abs(wrap_pi(c0.abs_heading_rad - own_state[2])) <= (65.0 * kPi / 180.0));
                bool hyst_ok = ((sim_time_s - segment_start_s_) >= 14.0) &&
                               ((ang_diff <= 0.14) || ((sim_time_s - last_switch_time_s_) >= 16.0)) &&
                               ((ang_diff <= 0.24 && spd_diff <= 0.20) || (total_dwell >= cfg_.min_commit_dwell_s));

                double gain = inc_score_cur - best_c.report.score;
                bool de_escalating = std::abs(c0.course_offset_rad) + 0.10 < std::abs(committed_rel_offset_rad_);
                double req_gain = (total_dwell < 24.0 || threat_count_ >= 10)
                    ? std::max(2.2, 0.16 * std::abs(inc_score_cur))
                    : std::max(0.75, 0.06 * std::abs(inc_score_cur));
                if (ang_diff > 0.24 && !de_escalating) {
                    req_gain = std::max(req_gain, std::max(2.6, 0.18 * std::abs(inc_score_cur)));
                } else if (ang_diff <= 0.14 && spd_diff <= 0.12 &&
                           (best_c.report.recovery_time_s + 14.0 < inc_cmp.recovery_time_s)) {
                    req_gain = 0.45;
                } else if (de_escalating && threat_count_ < 10 &&
                           (best_c.report.max_xte_m + 35.0 < inc_cmp.max_xte_m) &&
                           best_c.report.worst_cpa_h0 >= safe_sep + 6.0) {
                    req_gain = 0.65;
                }

                if (!safety_ok) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_SAFETY_FLOOR");
                } else if (!reach_ok) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_UNREACHABLE");
                } else if (!no_reversal) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_CMD_REVERSAL");
                } else if (!hyst_ok) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_DWELL_HYSTERESIS");
                } else if (gain < req_gain) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_GAIN_BELOW_THRESH");
                } else if (ang_diff > 0.24 && replan_count_ >= 3 && (sim_time_s - commit_start_s_) < 45.0) {
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "REJECT_SWITCH_BUDGET_CAP");
                } else {
                    // Promote verified superior challenger atomically!
                    if (ang_diff > 0.24 || spd_diff > 0.20) {
                        ++switch_count_;
                    }
                    // Track all heading changes subject to the 16 s hysteresis,
                    // including trims below the reporting threshold for a switch.
                    if (ang_diff > 0.14 || spd_diff > 0.20) {
                        last_switch_time_s_ = sim_time_s;
                    }
                    ++current_plan_id_;
                    if (ang_diff > 0.14 || spd_diff > 0.15) ++replan_count_;
                    committed_seq_ = best_c.seq;
                    current_seg_idx_ = 0;
                    segment_start_s_ = sim_time_s;
                    committed_abs_hdg_rad_ = c0.abs_heading_rad;
                    committed_rel_offset_rad_ = c0.course_offset_rad;
                    committed_speed_scale_ = c0.speed_scale;
                    committed_speed_mps_ = c0.speed_mps;
                    committed_hold_s_ = c0.duration_s;
                    cur_verify = best_c.report;
                    cur_verify_ok = true;
                    last_incumbent_score_ = best_c.report.score;
                    last_challenger_accepted_ = 1;
                    static constexpr const char* kStratNames[6] = {"NONE", "COURSE", "SPEED", "MULTISTAGE", "RECOVERY", "NOMINAL"};
                    std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_),
                                  "PROMOTED_%s", kStratNames[last_challenger_strategy_ <= 5 ? last_challenger_strategy_ : 0]);
                    std::snprintf(last_reason_, sizeof(last_reason_), "%s", last_challenger_reason_);
                    std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), "CHALLENGER_PROMOTED");
                    format_pv_string(last_pv_, sizeof(last_pv_), committed_seq_, blocking_id_,
                                     best_c.report.worst_cpa_h0, best_c.report.remaining_manoeuvrability, route.active_wp_label);
                }
            } else {
                std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_), "NO_FEASIBLE_CHALLENGER");
            }
            nodes += static_cast<uint32_t>(ch_batch.size());
        } else if (incumbent_still_safe) {
            last_incumbent_score_ = inc_score_cur;
            last_challenger_count_ = 0;
            std::snprintf(last_challenger_reason_, sizeof(last_challenger_reason_),
                          total_dwell < cfg_.min_early_recover_dwell_s ? "WARMUP_DWELL_HOLD" : "DENSE_SWARM_HOLD");
        }

        plan.avoidance_state = state_;
        plan.termination_reason = SearchTerminationReason::COMMITTED_PLAN_VALID;
        plan.plan_id = current_plan_id_;
        plan.plan_generation = current_plan_id_;
        plan.manoeuvre_active = 1;
        plan.active_heading_mode = HeadingRefMode::ABSOLUTE;
        plan.course_offset_rad = committed_rel_offset_rad_;
        plan.speed_scale = committed_speed_scale_;
        plan.speed_reduction_selected = (committed_speed_scale_ < 0.95) ? 1 : 0;
        plan.cmd_heading_rad = committed_abs_hdg_rad_;
        plan.cmd_speed_mps = committed_speed_mps_;
        plan.segment_count = committed_seq_.segment_count;
        plan.current_segment_idx = current_seg_idx_;
        plan.segment_elapsed_s = sim_time_s - segment_start_s_;
        plan.segment_remaining_s = std::max(0.0, committed_hold_s_ - plan.segment_elapsed_s);
        plan.completed_depth = last_done_depth_;
        plan.refinement_level = last_refinement_;
        plan.candidates_generated = last_cands_gen_;
        plan.candidates_rejected = last_cands_rej_;
        plan.completed_rollouts = nodes;
        plan.escape_corridor_count = last_corridors_found_;
        plan.remaining_manoeuvrability = cur_verify_ok ? cur_verify.remaining_manoeuvrability : last_rem_manoeuvrability_;
        plan.entrapment_risk = 1.0 - plan.remaining_manoeuvrability;
        plan.min_predicted_cpa_m = cur_verify_ok ? cur_verify.worst_cpa_h0 : no_act.worst_cpa_h0;
        plan.min_hull_clearance_m = cur_verify_ok ? cur_verify.worst_hull_clearance_m : no_act.worst_hull_clearance_m;
        plan.worst_hypothesis_cpa_m = cur_verify_ok ? cur_verify.worst_cpa_all_hyp : no_act.worst_cpa_all_hyp;
        plan.secondary_risk_score = cur_verify_ok ? cur_verify.secondary_risk_score : 0.0;
        plan.recovery_feasible = rec_eval_done ? (rec_eval.feasible ? 1 : 0) : 1;
        plan.max_route_deviation_m = cur_verify_ok ? std::max(std::abs(cur_xte), cur_verify.max_xte_m) : std::abs(cur_xte);
        plan.expected_recovery_time_s = cur_verify_ok ? cur_verify.recovery_time_s : 0.0;
        plan.blocking_target_id = blocking_id_;
        plan.nodes_evaluated = nodes;
        plan.replan_count = replan_count_;
        plan.plan_switch_count = switch_count_;
        // Read-only challenger optimization diagnostics
        plan.incumbent_age_s = incumbent_age_s;
        plan.incumbent_score = last_incumbent_score_;
        plan.best_challenger_score = last_best_challenger_score_;
        plan.best_challenger_cpa_m = last_best_challenger_cpa_;
        plan.best_challenger_max_xte_m = last_best_challenger_max_xte_;
        plan.best_challenger_recovery_s = last_best_challenger_rec_s_;
        plan.best_challenger_offset_rad = last_best_challenger_off_rad_;
        plan.best_challenger_speed_mps = last_best_challenger_spd_mps_;
        plan.challenger_count = last_challenger_count_;
        plan.challenger_strategy = last_challenger_strategy_;
        plan.challenger_accepted = last_challenger_accepted_;
        plan.safety_margin_satisfied = incumbent_still_safe ? 1 : 0;
        for (int si = 0; si < 5; ++si) plan.strategy_evals[si] = strategy_eval_counts_[si];
        std::snprintf(plan.challenger_reason, sizeof(plan.challenger_reason), "%s", last_challenger_reason_);
        std::snprintf(plan.maintain_reason, sizeof(plan.maintain_reason), "%s", last_maintain_reason_);
        write_segment_summaries(plan, committed_seq_, current_seg_idx_);
        std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text),
                      "Holding verified segment %u/%u (remaining %.0fs) | %s",
                      static_cast<unsigned>(current_seg_idx_ + 1),
                      static_cast<unsigned>(committed_seq_.segment_count),
                      plan.segment_remaining_s, last_challenger_reason_);
        std::snprintf(plan.pv_text, sizeof(plan.pv_text), "%s", last_pv_);
        std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "%s", last_reason_);
        std::snprintf(plan.summary_text, sizeof(plan.summary_text),
                      "[%s P#%u S%u/%u] Course %03.0f deg @ %.1f kn (CPA=%.0fm).",
                      state_name(state_), current_plan_id_,
                      static_cast<unsigned>(current_seg_idx_ + 1),
                      static_cast<unsigned>(committed_seq_.segment_count),
                      committed_abs_hdg_rad_ * (180.0 / kPi),
                      committed_speed_mps_ * 1.94384, plan.min_predicted_cpa_m);
        fill_preview_points(plan, own_state, route, committed_seq_, current_seg_idx_, sim_time_s - segment_start_s_, voyage_plan);
        populate_plan_corridors(plan, route);
        plan.search_us = elapsed_us_since(t_start);
        return plan;
    }

    // 5. Full HELMFISH Multi-Stage Search:
    //    Corridor Discovery -> Adaptive Seeds -> Depth-1 Screen -> Multi-Step Beam Expansion ->
    //    Iterative Deepening Polish -> Progressive Emergency Escalation if needed
    last_search_s_ = sim_time_s;
    discover_space_time_corridors(own_state, route);

    base_hdg = route.heading_setpoint_rad;
    base_spd = route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0;

    static constexpr double kNormalOffsetsDeg[15] = {
        0.0, 12.0, -12.0, 18.0, -18.0, 26.0, -26.0, 36.0, -36.0,
        50.0, -50.0, 68.0, -68.0, 92.0, -92.0
    };
    static constexpr double kDeepOffsetsDeg[21] = {
        0.0, 5.0, -5.0, 10.0, -10.0, 12.0, -12.0, 16.0, -16.0,
        24.0, -24.0, 35.0, -35.0, 48.0, -48.0, 65.0, -65.0,
        88.0, -88.0, 122.0, -122.0
    };
    static constexpr double kNormalSpds[4] = {1.0, 0.80, 0.55, 1.15};
    static constexpr double kDeepSpds[5] = {1.0, 0.85, 0.65, 0.45, 1.15};

    std::vector<double> seed_angles_deg;
    seed_angles_deg.reserve(28);
    if (profile == SearchProfile::NORMAL) {
        seed_angles_deg.assign(kNormalOffsetsDeg, kNormalOffsetsDeg + 15);
    } else {
        seed_angles_deg.assign(kDeepOffsetsDeg, kDeepOffsetsDeg + 21);
    }
    for (const auto& c : corridors_) {
        double deg = c.bearing_rel_rad * (180.0 / kPi);
        bool dup = false;
        for (double ex : seed_angles_deg) {
            if (std::abs(ex - deg) < 3.5) { dup = true; break; }
        }
        if (!dup && seed_angles_deg.size() < 26) seed_angles_deg.push_back(deg);
    }

    const double* spds = (profile == SearchProfile::NORMAL) ? kNormalSpds : kDeepSpds;
    size_t n_spds = (profile == SearchProfile::NORMAL) ? 4 : 5;

    uint32_t cands_gen = 0;
    uint32_t cands_rej = 0;
    uint8_t done_depth = 0;
    uint8_t ref_lvl = 0;
    bool budget_hit = false;

    double active_sep = safe_sep;
    auto batch_eval = [&](std::vector<BeamCandidate>& batch, bool fast, int grid_lim) {
        size_t nb = batch.size();
        cands_gen += static_cast<uint32_t>(nb);
        evaluate_candidate_batch(
            own_state, route, visibility, waterway, voyage_plan,
            active_sep, grid_lim, fast, false, batch, -1.0
        );
        nodes += static_cast<uint32_t>(nb);
    };

    auto apply_switching_hysteresis = [&](HelmfishEvalReport& r, const HelmfishControlSequence& seq) {
        if (state_ != AvoidanceState::PLAN && state_ != AvoidanceState::MONITOR && seq.segment_count > 0) {
            double ang_diff = std::abs(wrap_pi(seq.segments[0].abs_heading_rad - committed_abs_hdg_rad_));
            if (ang_diff > 0.14) r.score += cfg_.switch_margin_cost;
            if (seq.segments[0].course_offset_rad * committed_rel_offset_rad_ < -0.02) r.score += 18.0;
        }
    };

    int profile_full_grid = (profile == SearchProfile::SWARM_SURVIVAL)
        ? 70
        : ((threat_count_ >= 32) ? kTimeGridCount : 84);  // 170s swarm / 300s route-recover / 600s dense verify
    int profile_screen_grid = (profile == SearchProfile::SWARM_SURVIVAL) ? 58 : 70;         // 104s swarm / 160s screen (catches ~150s corridor crossings!)
    auto run_depth1 = [&](bool relaxed) {
        beam_pool_.clear();
        prefix_pool_.clear();
        depth_pool_.clear();

        // Fast Depth-1 root screening: evaluate short/medium/sustained avoidance durations before route recovery.
        // In Swarm Survival, also allow HOLD_CLEAR legs so escaping flanks aren't forced to U-turn into chasers!
        int full_verify_grid = profile_full_grid;
        for (double deg : seed_angles_deg) {
            if (std::abs(deg) > 95.0 && profile != SearchProfile::SWARM_SURVIVAL &&
                !relaxed && active_sep > cfg_.narrow_safe_sep_m + 5.0) continue;
            double off_r = deg * (kPi / 180.0);
            for (size_t si = 0; si < n_spds; ++si) {
                double sc = spds[si];
                if (std::abs(deg) < 1.0 && sc > 0.99) continue;
                if (profile == SearchProfile::NORMAL) {
                    static constexpr double kDurPrimary[3] = {35.0, 62.0, 115.0};
                    static constexpr double kDurSlow[2] = {45.0, 95.0};
                    static constexpr double kDurBoost[1] = {48.0};
                    const double* durs = (si <= 1) ? kDurPrimary : ((si == 2) ? kDurSlow : kDurBoost);
                    size_t nd = (si <= 1) ? 3 : ((si == 2) ? 2 : 1);
                    for (size_t di = 0; di < nd; ++di) {
                        BeamCandidate bc;
                        bc.seq = make_single_leg_seq(off_r, base_hdg, sc, base_spd, durs[di], relaxed);
                        bc.bucket = direction_bucket(deg, sc);
                        depth_pool_.push_back(bc);
                    }
                } else {
                    for (double h_s : {48.0, 155.0}) {
                        BeamCandidate bc;
                        bc.seq = make_single_leg_seq(off_r, base_hdg, sc, base_spd, h_s, relaxed);
                        if (h_s > 120.0 &&
                            (profile == SearchProfile::SWARM_SURVIVAL ||
                             (threat_count_ >= 32 && si <= 2 && std::abs(deg) <= 88.0))) {
                            // Delayed-recovery parallel/clear hold prevents dense-traffic (32+ threats) recovery
                            // deadlock without bypassing Tier-A corridor discovery or backwards 122+ deg detours.
                            bc.seq.segments[0].action_kind = 3;  // HOLD_CLEAR
                            if (profile == SearchProfile::SWARM_SURVIVAL) bc.seq.segments[0].duration_s = 220.0;
                        }
                        bc.bucket = direction_bucket(deg, sc);
                        depth_pool_.push_back(bc);
                    }
                }
            }
        }
        // Plus Wait/Slow-Then-Turn root primitives (lets crossing traffic clear!)
        static constexpr double kWaitTurns[4] = {20.0, 42.0, -20.0, -42.0};
        for (double w_sc : {0.50, 0.30}) {
            for (double turn_deg : kWaitTurns) {
                BeamCandidate bc;
                bc.seq = make_two_leg_seq(0.0, w_sc, 28.0, turn_deg * (kPi / 180.0), 1.0, 55.0, base_hdg, base_spd, relaxed);
                bc.bucket = 0;
                depth_pool_.push_back(bc);
            }
        }

        batch_eval(depth_pool_, true, profile_screen_grid);  // Adaptive fast screen!

        std::vector<size_t> surv_feas;
        std::vector<size_t> surv_part;
        surv_feas.reserve(depth_pool_.size());
        surv_part.reserve(depth_pool_.size());
        for (size_t i = 0; i < depth_pool_.size(); ++i) {
            if (depth_pool_[i].report.feasible) {
                surv_feas.push_back(i);
            } else {
                ++cands_rej;
                if (depth_pool_[i].report.colreg_ok && depth_pool_[i].report.hazard_clear &&
                    depth_pool_[i].survival_t_s >= 22.0) {
                    surv_part.push_back(i);
                }
            }
        }

        std::sort(surv_feas.begin(), surv_feas.end(), [&](size_t a, size_t b) {
            return depth_pool_[a].report.score < depth_pool_[b].report.score;
        });
        size_t full_verify_cnt = std::min<size_t>(surv_feas.size(), beam_w + 6);
        std::vector<BeamCandidate> verify_batch;
        verify_batch.reserve(full_verify_cnt * 2 + 8);
        int vb_bkt[6]{};
        std::vector<uint8_t> vb_picked(surv_feas.size(), 0);
        for (size_t i = 0; i < surv_feas.size() && verify_batch.size() < full_verify_cnt; ++i) {
            int bkt = depth_pool_[surv_feas[i]].bucket;
            if (vb_bkt[bkt] >= 4) continue;
            vb_bkt[bkt]++;
            vb_picked[i] = 1;
            verify_batch.push_back(depth_pool_[surv_feas[i]]);
        }
        for (size_t i = 0; i < surv_feas.size() && verify_batch.size() < full_verify_cnt; ++i) {
            if (!vb_picked[i]) verify_batch.push_back(depth_pool_[surv_feas[i]]);
        }
        size_t base_v_cnt = verify_batch.size();
        for (size_t i = 0; i < base_v_cnt; ++i) {
            if (i < 6 && verify_batch[i].seq.segment_count == 1 &&
                verify_batch[i].seq.segments[0].action_kind != 3) {
                double d_cur = verify_batch[i].seq.segments[0].duration_s;
                BeamCandidate h_short = verify_batch[i];
                h_short.seq.segments[0].duration_s = std::max(22.0, d_cur - 14.0);
                verify_batch.push_back(h_short);
                BeamCandidate h_long = verify_batch[i];
                h_long.seq.segments[0].duration_s = std::min(155.0, d_cur + 35.0);
                verify_batch.push_back(h_long);
            }
        }
        batch_eval(verify_batch, false, full_verify_grid);

        for (auto& bc : verify_batch) {
            if (bc.report.feasible) {
                apply_switching_hysteresis(bc.report, bc.seq);
                bc.sort_key = bc.report.score;
                beam_pool_.push_back(bc);
            } else if (bc.report.colreg_ok && bc.report.hazard_clear && bc.survival_t_s >= 30.0) {
                prefix_pool_.push_back(bc);
            }
        }

        // Capture diverse surviving-prefix parents across heading sectors AND speed bands (never starve cruise speeds!)
        auto surv_metric = [&](size_t idx) {
            double sc = depth_pool_[idx].seq.segments[0].speed_scale;
            return depth_pool_[idx].survival_t_s * (0.45 + 0.55 * clamp_val(sc, 0.2, 1.15));
        };
        std::sort(surv_part.begin(), surv_part.end(), [&](size_t a, size_t b) {
            double ma = surv_metric(a), mb = surv_metric(b);
            if (std::abs(ma - mb) > 4.0) return ma > mb;
            return std::abs(depth_pool_[a].seq.segments[0].course_offset_rad) <
                   std::abs(depth_pool_[b].seq.segments[0].course_offset_rad);
        });
        int per_bucket[6]{};
        int per_bucket_slow[6]{};
        for (size_t idx : surv_part) {
            auto bc = depth_pool_[idx];
            bool is_slow = (bc.seq.segments[0].speed_scale < 0.70);
            if (per_bucket[bc.bucket] >= 3) continue;
            if (is_slow && per_bucket_slow[bc.bucket] >= 1) continue;
            per_bucket[bc.bucket]++;
            if (is_slow) per_bucket_slow[bc.bucket]++;
            prefix_pool_.push_back(bc);
            if (prefix_pool_.size() >= 18) break;
        }
    };

    run_depth1(false);
    done_depth = 1;

    // Preserve directional diversity in beam_pool_
    auto select_diverse_beams = [&](std::vector<BeamCandidate>& src, size_t max_w) {
        std::sort(src.begin(), src.end(), [](const BeamCandidate& a, const BeamCandidate& b) {
            return a.report.score < b.report.score;
        });
        std::vector<BeamCandidate> picked;
        picked.reserve(max_w);
        int b_cnt[6]{};
        for (const auto& c : src) {
            if (b_cnt[c.bucket] < 3 || picked.size() < 4) {
                picked.push_back(c);
                b_cnt[c.bucket]++;
                if (picked.size() >= max_w) break;
            }
        }
        src.swap(picked);
    };

    if (!beam_pool_.empty()) select_diverse_beams(beam_pool_, beam_w);

    // Depth 2: Multi-step sequence chaining (extend BOTH partial-survival prefixes AND top Depth-1 beams!)
    auto run_depth2 = [&](bool relaxed, double budget_frac) {
        if (elapsed_us_since(t_start) >= budget_us * budget_frac) {
            budget_hit = true;
            return;
        }
        std::vector<BeamCandidate> parents;
        parents.reserve(16);
        size_t n_pref = std::min<size_t>(prefix_pool_.size(), beam_pool_.empty() ? 14 : 6);
        for (size_t i = 0; i < n_pref; ++i) parents.push_back(prefix_pool_[i]);
        size_t n_beam = std::min<size_t>(beam_pool_.size(), 5);
        for (size_t i = 0; i < n_beam; ++i) parents.push_back(beam_pool_[i]);

        if (parents.empty()) return;

        static constexpr double kNormalLeg2Deg[7] = {0.0, 16.0, -16.0, 34.0, -34.0, 62.0, -62.0};
        static constexpr double kDeepLeg2Deg[7] = {0.0, 20.0, -20.0, 42.0, -42.0, 72.0, -72.0};
        const double* leg2_degs = (profile == SearchProfile::NORMAL) ? kNormalLeg2Deg : kDeepLeg2Deg;
        static constexpr double kLeg2Spds[2] = {1.0, 0.70};
        int verify2_grid = profile_full_grid;
        std::vector<BeamCandidate> seq2_batch;
        seq2_batch.reserve(parents.size() * 20);

        for (const auto& p : parents) {
            double off1 = p.seq.segments[0].course_offset_rad;
            double sc1 = p.seq.segments[0].speed_scale;
            double dur1 = p.report.feasible
                ? clamp_val(p.seq.segments[0].duration_s * 0.55, 24.0, (profile == SearchProfile::NORMAL ? 65.0 : 85.0))
                : clamp_val(p.survival_t_s - 12.0, 20.0, 85.0);
            double dur2 = (profile == SearchProfile::NORMAL) ? 68.0 : 95.0;

            for (int l2i = 0; l2i < 7; ++l2i) {
                double d2_deg = leg2_degs[l2i];
                double off2 = d2_deg * (kPi / 180.0);
                if (std::abs(wrap_pi(off2 - off1)) < 0.14 && p.report.feasible) continue;
                for (double s2 : kLeg2Spds) {
                    BeamCandidate bc;
                    bc.seq = make_two_leg_seq(off1, sc1, dur1, off2, s2, dur2, base_hdg, base_spd, relaxed || p.seq.colreg_relaxed);
                    if (profile == SearchProfile::SWARM_SURVIVAL ||
                        (threat_count_ >= 32 && std::abs(d2_deg) <= 75.0 && s2 >= 0.65)) {
                        bc.seq.segments[1].action_kind = 3;
                        if (profile == SearchProfile::SWARM_SURVIVAL) bc.seq.segments[1].duration_s = 140.0;
                    }
                    bc.bucket = direction_bucket(off1 * (180.0 / kPi), sc1);
                    seq2_batch.push_back(bc);
                }
            }
        }
        batch_eval(seq2_batch, true, (profile == SearchProfile::SWARM_SURVIVAL) ? 64 : 76);

        std::vector<BeamCandidate> seq2_verify;
        seq2_verify.reserve(24);
        std::sort(seq2_batch.begin(), seq2_batch.end(), [](const BeamCandidate& a, const BeamCandidate& b) {
            if (a.report.feasible != b.report.feasible) return a.report.feasible > b.report.feasible;
            return a.report.score < b.report.score;
        });
        for (const auto& c : seq2_batch) {
            if (!c.report.feasible) {
                ++cands_rej;
                continue;
            }
            seq2_verify.push_back(c);
            if (seq2_verify.size() >= 18) break;
        }
        if (!seq2_verify.empty()) {
            batch_eval(seq2_verify, false, verify2_grid);
            for (auto& bc : seq2_verify) {
                if (bc.report.feasible) {
                    apply_switching_hysteresis(bc.report, bc.seq);
                    beam_pool_.push_back(bc);
                } else {
                    ++cands_rej;
                }
            }
            select_diverse_beams(beam_pool_, beam_w);
        }
        done_depth = std::max<uint8_t>(done_depth, 2);
    };

    if (req_depth >= 2 && (beam_pool_.empty() || !prefix_pool_.empty() || profile != SearchProfile::NORMAL)) {
        run_depth2(false, beam_pool_.empty() ? 0.72 : 0.58);
    }

    // Progressive Escalation Tier A: Tight dynamic corridor screening (~128m ref sep) when wide ~188m domain cannot fit
    // (solves narrow ~300m channel gaps without loosening primary wide open-sea safety!)
    if (beam_pool_.empty() && elapsed_us_since(t_start) < budget_us * 0.86) {
        active_sep = std::min(safe_sep, 128.0);
        run_depth1(false);
        if (!beam_pool_.empty()) {
            select_diverse_beams(beam_pool_, beam_w);
            ref_lvl = 2;
        } else if (req_depth >= 2 && elapsed_us_since(t_start) < budget_us * 0.85) {
            run_depth2(false, 0.88);
            if (!beam_pool_.empty()) ref_lvl = 2;
        }
        if (beam_pool_.empty()) active_sep = safe_sep;
    }

    // Progressive Escalation Tier B: Relaxed COLREG search if strict COLREG deadlocked across simultaneous threats
    bool used_relaxed = false;
    if (beam_pool_.empty()) {
        // Test wide relaxed first, then tight-corridor relaxed if needed
        active_sep = safe_sep;
        run_depth1(true);
        if (beam_pool_.empty() && elapsed_us_since(t_start) < budget_us * 0.88) {
            active_sep = std::min(safe_sep, 128.0);
            run_depth1(true);
        }
        if (!beam_pool_.empty()) {
            select_diverse_beams(beam_pool_, beam_w);
            used_relaxed = true;
        } else if (req_depth >= 2 && elapsed_us_since(t_start) < budget_us * 0.92) {
            run_depth2(true, 0.94);
            used_relaxed = !beam_pool_.empty();
        }
        if (used_relaxed) ref_lvl = 3;
    }

    // Progressive Escalation Tier C (Swarm Survival only): evaluate 100s agile survival horizon when 500+
    // pursuing vessels guarantee linear catch-up beyond ~120s along any constant vector.
    if (beam_pool_.empty() && profile == SearchProfile::SWARM_SURVIVAL &&
        elapsed_us_since(t_start) < budget_us * 0.94) {
        active_sep = std::min(safe_sep, 118.0);
        int saved_full = profile_full_grid;
        profile_full_grid = 58;  // 104s agile escape horizon
        run_depth1(true);
        profile_full_grid = saved_full;
        if (!beam_pool_.empty()) {
            select_diverse_beams(beam_pool_, beam_w);
            used_relaxed = true;
            ref_lvl = 3;
        }
    }

    // Depth 3: Local Fine Refinement Pass around top feasible beams (angular +-3/+-6 deg, spd +-0.08, dur +-15s)
    if (!beam_pool_.empty() && req_depth >= 3 && elapsed_us_since(t_start) < budget_us * 0.86) {
        std::vector<BeamCandidate> fine_batch;
        size_t n_pol = std::min<size_t>(beam_pool_.size(), 3);
        fine_batch.reserve(n_pol * 10);
        for (size_t i = 0; i < n_pol; ++i) {
            const auto& base = beam_pool_[i];
            double off0 = base.seq.segments[0].course_offset_rad;
            for (double dd : {-6.0, -3.0, 3.0, 6.0}) {
                BeamCandidate f = base;
                double noff = wrap_pi(off0 + dd * (kPi / 180.0));
                f.seq.segments[0].course_offset_rad = noff;
                f.seq.segments[0].abs_heading_rad = wrap_pi(base_hdg + noff);
                f.refinement_lvl = 2;
                fine_batch.push_back(f);
            }
            for (double ds : {-0.08, 0.08}) {
                BeamCandidate f = base;
                double nsc = clamp_val(base.seq.segments[0].speed_scale + ds, 0.20, 1.18);
                f.seq.segments[0].speed_scale = nsc;
                f.seq.segments[0].speed_mps = std::max(0.8, base_spd * nsc);
                f.refinement_lvl = 2;
                fine_batch.push_back(f);
            }
            for (double dt : {-12.0, 12.0}) {
                BeamCandidate f = base;
                if (f.seq.segments[0].action_kind == 3) continue;
                f.seq.segments[0].duration_s = std::max(20.0, base.seq.segments[0].duration_s + dt);
                f.refinement_lvl = 2;
                fine_batch.push_back(f);
            }
        }
        batch_eval(fine_batch, false, profile_full_grid);
        for (auto& bc : fine_batch) {
            if (bc.report.feasible) {
                apply_switching_hysteresis(bc.report, bc.seq);
                beam_pool_.push_back(bc);
            } else {
                ++cands_rej;
            }
        }
        select_diverse_beams(beam_pool_, beam_w);
        done_depth = std::max<uint8_t>(done_depth, 3);
        ref_lvl = std::max<uint8_t>(ref_lvl, 2);
    }

    // Depth 4: 3-segment strategic recovery / third-conflict dodge when Deep/Swarm and budget allows
    if (!beam_pool_.empty() && req_depth >= 4 && elapsed_us_since(t_start) < budget_us * 0.92 &&
        (beam_pool_[0].report.secondary_conflicts > 0 || beam_pool_[0].report.entrapment_risk > 0.45)) {
        std::vector<BeamCandidate> seq3_batch;
        size_t n_b = std::min<size_t>(beam_pool_.size(), 2);
        seq3_batch.reserve(n_b * 6);
        for (size_t i = 0; i < n_b; ++i) {
            const auto& base = beam_pool_[i];
            if (base.seq.segment_count >= 3) continue;
            for (double d3 : {0.0, 25.0, -25.0}) {
                BeamCandidate f = base;
                uint8_t sidx = f.seq.segment_count;
                f.seq.segment_count = sidx + 1;
                f.seq.segments[sidx].course_offset_rad = d3 * (kPi / 180.0);
                f.seq.segments[sidx].abs_heading_rad = wrap_pi(base_hdg + f.seq.segments[sidx].course_offset_rad);
                f.seq.segments[sidx].use_abs_heading = true;
                f.seq.segments[sidx].speed_scale = 1.0;
                f.seq.segments[sidx].speed_mps = base_spd;
                f.seq.segments[sidx].duration_s = 50.0;
                f.seq.segments[sidx].action_kind = 1;
                seq3_batch.push_back(f);
            }
        }
        if (!seq3_batch.empty()) {
            batch_eval(seq3_batch, false, profile_full_grid);
            for (auto& bc : seq3_batch) {
                if (bc.report.feasible) {
                    apply_switching_hysteresis(bc.report, bc.seq);
                    beam_pool_.push_back(bc);
                }
            }
            select_diverse_beams(beam_pool_, beam_w);
            done_depth = 4;
        }
    }

    if (elapsed_us_since(t_start) >= budget_us) budget_hit = true;

    last_cands_gen_ = cands_gen;
    last_cands_rej_ = cands_rej;
    last_rollouts_ = nodes;
    last_done_depth_ = done_depth;
    last_beam_width_ = beam_w;
    last_refinement_ = ref_lvl;

    // 6. Progressive Emergency / Unresolved-Risk Least-Risk Continuation (if ZERO safe plans found!)
    if (beam_pool_.empty()) {
        // Enforce Rule 17(c) strictly for isolated stand-on port crossing encounters,
        // without blocking half the compass during multi-vessel surrounding deadlocks.
        bool forbid_port_r17c = false;
        if (threat_count_ <= 2) {
            for (size_t k = 0; k < threat_count_; ++k) {
                if (threats_[k].range_now_m <= 2800.0 &&
                    threats_[k].risk.encounter == EncounterType::CROSSING_STAND_ON &&
                    threats_[k].risk.bearing_rel_rad < 0.0) {
                    forbid_port_r17c = true;
                    break;
                }
            }
        }

        std::vector<BeamCandidate> em_batch;
        em_batch.reserve(75);
        static constexpr double kEmAngles[15] = {
            0.0, 22.0, -22.0, 42.0, -42.0, 68.0, -68.0, 95.0, -95.0,
            125.0, -125.0, 150.0, -150.0, 175.0, -175.0
        };
        static constexpr double kEmSpds[5] = {0.22, 0.45, 0.75, 1.00, 1.15};
        for (double deg : kEmAngles) {
            if (forbid_port_r17c && deg < -3.0) continue;
            for (double sc : kEmSpds) {
                BeamCandidate bc;
                // Hold emergency evasion course cleanly (HOLD_CLEAR when swarm/deep emergency)
                bc.seq = make_single_leg_seq(deg * (kPi / 180.0), base_hdg, sc, base_spd, 110.0, true);
                if (profile == SearchProfile::SWARM_SURVIVAL) bc.seq.segments[0].action_kind = 3;
                bc.report = evaluate_sequence_internal(
                    own_state, route, visibility, waterway, bc.seq, 0.0,
                    72, false, true, nullptr, nullptr, nullptr, nullptr, true, voyage_plan
                );
                // Emergency directional inertia prevents violent flip-flops; prioritize positive hull clearance above all!
                double dpsi_em = std::abs(wrap_pi(bc.seq.segments[0].abs_heading_rad - committed_abs_hdg_rad_));
                double same_side_bonus = emergency_action_active_
                    ? (std::cos(dpsi_em) * 48.0 - (dpsi_em > 1.15 ? 45.0 : 0.0))
                    : (std::cos(dpsi_em) * 16.0);
                double free_sc = bc.report.remaining_manoeuvrability;
                double em_hull = std::min(bc.report.worst_hull_clearance_m, 2000.0);
                double em_imm = std::min(bc.report.min_immediate_cpa_m, 2000.0);
                double em_ref = std::min(bc.report.worst_ref_sep_m, 2000.0);
                double hull_pen = (em_hull < 15.0)
                    ? -(15.0 - em_hull) * 8.0
                    : 0.0;
                double near_pen = (em_imm < 80.0)
                    ? -(80.0 - std::max(0.0, em_imm)) * 1.8
                    : 0.0;
                double haz_pen = bc.report.hazard_clear ? 0.0 : -1.0e6;
                double colreg_bias = (deg < -3.0) ? -10.0 : 0.0;
                double spd_util = (em_hull < 75.0)
                    ? ((sc <= 0.50) ? 10.0 : -8.0)
                    : ((sc >= 0.70) ? 12.0 : ((sc <= 0.30) ? -6.0 : 0.0));
                double em_util = em_hull * 3.4
                               + em_imm * 1.8
                               + em_ref * 1.2
                               + free_sc * 35.0
                               + same_side_bonus
                               + hull_pen
                               + near_pen
                               + haz_pen
                               + spd_util
                               + colreg_bias
                               - std::abs(deg) * 0.05;
                bc.sort_key = em_util;
                em_batch.push_back(bc);
                ++nodes;
            }
        }
        std::sort(em_batch.begin(), em_batch.end(), [](const BeamCandidate& a, const BeamCandidate& b) {
            return a.sort_key > b.sort_key;  // highest safety utility wins!
        });
        const auto& best_em = em_batch[0];
        committed_abs_hdg_rad_ = best_em.seq.segments[0].abs_heading_rad;

        plan.avoidance_state = AvoidanceState::PLAN;
        plan.infeasible = 1;
        plan.conflicting_obligations = 1;
        plan.manoeuvre_active = 0;  // Honest: NO verified collision-free normal plan!
        plan.emergency_action_active = 1;
        plan.active_heading_mode = HeadingRefMode::ABSOLUTE;
        plan.search_budget_exhausted = budget_hit ? 1 : 0;
        plan.speed_reduction_selected = (best_em.seq.segments[0].speed_scale < 0.95) ? 1 : 0;
        plan.course_offset_rad = best_em.seq.segments[0].course_offset_rad;
        plan.speed_scale = best_em.seq.segments[0].speed_scale;
        plan.cmd_heading_rad = best_em.seq.segments[0].abs_heading_rad;
        plan.cmd_speed_mps = best_em.seq.segments[0].speed_mps;
        write_segment_summaries(plan, best_em.seq, 0);
        plan.segments[0].action_kind = 5;
        plan.min_predicted_cpa_m = std::min(min_risk_cpa, best_em.report.worst_ref_sep_m);
        plan.min_hull_clearance_m = best_em.report.worst_hull_clearance_m;
        plan.worst_hypothesis_cpa_m = best_em.report.worst_cpa_all_hyp;
        plan.remaining_manoeuvrability = best_em.report.remaining_manoeuvrability;
        plan.entrapment_risk = best_em.report.entrapment_risk;
        plan.blocking_target_id = (best_em.report.blocker_id != 0) ? best_em.report.blocker_id : main_blocker;
        plan.nodes_evaluated = nodes;
        plan.candidates_generated = cands_gen + static_cast<uint32_t>(em_batch.size());
        plan.candidates_rejected = cands_rej;
        plan.completed_rollouts = nodes;
        plan.completed_depth = done_depth;
        plan.refinement_level = 3;
        plan.escape_corridor_count = last_corridors_found_;

        SearchTerminationReason tr = budget_hit
            ? SearchTerminationReason::SEARCH_BUDGET_EXHAUSTED
            : (best_em.report.remaining_manoeuvrability < 0.16)
                ? SearchTerminationReason::TEMPORARILY_TRAPPED
                : (last_corridors_found_ == 0
                    ? SearchTerminationReason::UNRESOLVED_COLLISION_RISK
                    : SearchTerminationReason::EMERGENCY_RISK_MINIMIZATION);
        last_term_ = tr;
        plan.termination_reason = tr;
        emergency_action_active_ = true;

        std::snprintf(last_reason_, sizeof(last_reason_), "%s", termination_name(tr));
        double em_hull_disp = (best_em.report.worst_hull_clearance_m < 1e6) ? best_em.report.worst_hull_clearance_m : 999.0;
        std::snprintf(
            last_diag_, sizeof(last_diag_),
            "Least-risk emergency: minHull=%.0fm Free=%.0f%% corrs=%u (blocker #%u)",
            em_hull_disp,
            best_em.report.remaining_manoeuvrability * 100.0,
            static_cast<unsigned>(last_corridors_found_), plan.blocking_target_id
        );
        std::snprintf(
            last_pv_, sizeof(last_pv_),
            "PV: EMERGENCY_MIN_RISK (%+.0fdeg @ %.1fkn, hull=%.0fm, blocker=#%u)",
            best_em.seq.segments[0].course_offset_rad * (180.0 / kPi),
            plan.cmd_speed_mps * 1.94384, em_hull_disp, plan.blocking_target_id
        );
        std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text), "%s", last_diag_);
        std::snprintf(plan.pv_text, sizeof(plan.pv_text), "%s", last_pv_);
        std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "%s", last_reason_);
        std::snprintf(
            plan.summary_text, sizeof(plan.summary_text),
            "[%s] Unresolved close traffic (#%u, minHull=%.0fm): least-risk %.0fdeg @ %.1fkn.",
            termination_name(tr), plan.blocking_target_id, best_em.report.worst_hull_clearance_m,
            plan.cmd_heading_rad * (180.0 / kPi), plan.cmd_speed_mps * 1.94384
        );
        fill_preview_points(plan, own_state, route, best_em.seq, 0, 0.0, voyage_plan);
        populate_plan_corridors(plan, route);
        plan.search_us = elapsed_us_since(t_start);
        return plan;
    }

    // 7. Commit Best Verified Multi-Segment Continuation
    const BeamCandidate& best = beam_pool_[0];
    const auto& seg0 = best.seq.segments[0];
    bool was_inactive = (state_ == AvoidanceState::PLAN || state_ == AvoidanceState::MONITOR || emergency_action_active_);
    bool meaningful_change = was_inactive ||
                             std::abs(wrap_pi(seg0.abs_heading_rad - committed_abs_hdg_rad_)) > 0.24 ||
                             std::abs(seg0.speed_scale - committed_speed_scale_) > 0.20;
    emergency_action_active_ = false;
    // A verified replacement may only change timing or later legs. Install the
    // complete continuation even when its first command is below the switch threshold.
    if (meaningful_change) {
        if (!was_inactive) ++switch_count_;
        ++replan_count_;
        commit_start_s_ = sim_time_s;
        last_switch_time_s_ = sim_time_s;
    }
    ++current_plan_id_;
    committed_seq_ = best.seq;
    current_seg_idx_ = 0;
    segment_start_s_ = sim_time_s;
    committed_abs_hdg_rad_ = seg0.abs_heading_rad;
    committed_rel_offset_rad_ = seg0.course_offset_rad;
    committed_speed_scale_ = seg0.speed_scale;
    committed_speed_mps_ = seg0.speed_mps;
    committed_hold_s_ = seg0.duration_s;
    emergency_relaxed_used_ = used_relaxed;
    state_ = meaningful_change ? AvoidanceState::COMMIT : AvoidanceState::EXECUTE;
    blocking_id_ = best.report.blocker_id;
    last_rem_manoeuvrability_ = best.report.remaining_manoeuvrability;
    last_entrapment_risk_ = best.report.entrapment_risk;
    last_incumbent_score_ = best.report.score;
    last_challenger_pool_t_s_ = sim_time_s;
    challenger_pool_.clear();
    for (size_t pi = 1; pi < beam_pool_.size() && challenger_pool_.size() < 12; ++pi) {
        BeamCandidate cp = beam_pool_[pi];
        cp.strategy = ChallengerStrategy::NOMINAL;
        challenger_pool_.push_back(cp);
    }
    plan.incumbent_age_s = std::max(0.0, sim_time_s - commit_start_s_);
    plan.incumbent_score = best.report.score;
    plan.safety_margin_satisfied = best.report.feasible ? 1 : 0;
    for (int si = 0; si < 5; ++si) plan.strategy_evals[si] = strategy_eval_counts_[si];
    std::snprintf(last_maintain_reason_, sizeof(last_maintain_reason_), "INITIAL_COMMIT");
    std::snprintf(plan.maintain_reason, sizeof(plan.maintain_reason), "%s", last_maintain_reason_);
    std::snprintf(plan.challenger_reason, sizeof(plan.challenger_reason), "SEEDED_%zu", challenger_pool_.size());

    last_term_ = budget_hit
        ? SearchTerminationReason::SAFE_PLAN_FOUND
        : SearchTerminationReason::SAFE_PLAN_FOUND;
    std::snprintf(
        last_reason_, sizeof(last_reason_),
        used_relaxed ? "COLREG_RELAXED_SAFE_ESCAPE" : (best.seq.segment_count >= 2 ? "MULTI_STEP_SAFE_PLAN" : "SAFE_PLAN_FOUND")
    );
    std::snprintf(
        last_diag_, sizeof(last_diag_),
        "Depth %u/%u, %u seqs, minHull=%.0fm, Free=%.0f%%, corrs=%u%s",
        static_cast<unsigned>(done_depth), static_cast<unsigned>(req_depth),
        static_cast<unsigned>(best.seq.segment_count), best.report.worst_hull_clearance_m,
        best.report.remaining_manoeuvrability * 100.0,
        static_cast<unsigned>(last_corridors_found_),
        used_relaxed ? " (COLREG deadlock relaxed)" : ""
    );
    format_pv_string(
        last_pv_, sizeof(last_pv_), best.seq, blocking_id_,
        best.report.worst_cpa_h0, best.report.remaining_manoeuvrability, route.active_wp_label
    );

    plan.avoidance_state = state_;
    plan.termination_reason = last_term_;
    plan.plan_id = current_plan_id_;
    plan.plan_generation = current_plan_id_;
    plan.manoeuvre_active = 1;
    plan.infeasible = 0;
    plan.emergency_action_active = 0;
    plan.conflicting_obligations = used_relaxed ? 1 : 0;
    plan.active_heading_mode = HeadingRefMode::ABSOLUTE;
    plan.search_budget_exhausted = budget_hit ? 1 : 0;
    plan.recovery_feasible = best.report.route_recovered ? 1 : 0;
    plan.max_route_deviation_m = best.report.max_xte_m;
    plan.expected_recovery_time_s = best.report.recovery_time_s;
    plan.corridor_exceeded = (best.report.corridor_excess_m > 0.5) ? 1 : 0;
    plan.segment_count = committed_seq_.segment_count;
    plan.current_segment_idx = current_seg_idx_;
    plan.segment_elapsed_s = sim_time_s - segment_start_s_;
    plan.segment_remaining_s = std::max(0.0, committed_hold_s_ - plan.segment_elapsed_s);
    plan.completed_depth = done_depth;
    plan.refinement_level = ref_lvl;
    plan.candidates_generated = cands_gen;
    plan.candidates_rejected = cands_rej;
    plan.completed_rollouts = nodes;
    plan.remaining_manoeuvrability = best.report.remaining_manoeuvrability;
    plan.entrapment_risk = best.report.entrapment_risk;
    plan.course_offset_rad = committed_rel_offset_rad_;
    plan.speed_scale = committed_speed_scale_;
    plan.speed_reduction_selected = (committed_speed_scale_ < 0.95) ? 1 : 0;
    plan.cmd_heading_rad = committed_abs_hdg_rad_;
    plan.cmd_speed_mps = committed_speed_mps_;
    plan.min_predicted_cpa_m = best.report.worst_cpa_h0;
    plan.min_hull_clearance_m = best.report.worst_hull_clearance_m;
    plan.worst_hypothesis_cpa_m = best.report.worst_cpa_all_hyp;
    plan.secondary_risk_score = best.report.secondary_risk_score;
    plan.blocking_target_id = blocking_id_;
    plan.nodes_evaluated = nodes;
    plan.replan_count = replan_count_;
    plan.plan_switch_count = switch_count_;
    std::snprintf(plan.diagnostic_text, sizeof(plan.diagnostic_text), "%s", last_diag_);
    std::snprintf(plan.pv_text, sizeof(plan.pv_text), "%s", last_pv_);
    std::snprintf(plan.replan_reason, sizeof(plan.replan_reason), "%s", last_reason_);
    std::snprintf(
        plan.summary_text, sizeof(plan.summary_text),
        "[%s P#%u S1/%u] Course %03.0f deg (%+.0f deg) @ %.1fkn -> CPA=%.0fm (Free=%.0f%%).",
        state_name(state_), current_plan_id_,
        static_cast<unsigned>(committed_seq_.segment_count),
        committed_abs_hdg_rad_ * (180.0 / kPi),
        committed_rel_offset_rad_ * (180.0 / kPi),
        committed_speed_mps_ * 1.94384,
        best.report.worst_cpa_h0, best.report.remaining_manoeuvrability * 100.0
    );

    write_segment_summaries(plan, committed_seq_, current_seg_idx_);

    // Store up to 2 diverse alternative verified continuations for optional UI comparison
    int alt_out = 0;
    for (size_t i = 1; i < beam_pool_.size() && alt_out < kMaxAltContinuations; ++i) {
        const auto& alt = beam_pool_[i];
        if (std::abs(wrap_pi(alt.seq.segments[0].abs_heading_rad - committed_abs_hdg_rad_)) < 0.20) continue;
        auto& dst = plan.alt_plans[alt_out];
        dst.valid = 1;
        dst.min_cpa_m = alt.report.worst_cpa_h0;
        dst.score = alt.report.score;
        std::snprintf(dst.pv_short, sizeof(dst.pv_short), "%+.0fdeg@%.1fkn (%us) CPA=%.0fm",
                      alt.seq.segments[0].course_offset_rad * (180.0 / kPi),
                      alt.seq.segments[0].speed_mps * 1.94384,
                      static_cast<unsigned>(alt.seq.segment_count), alt.report.worst_cpa_h0);
        CandidateManoeuvrePlan tmp_p;
        fill_preview_points(tmp_p, own_state, route, alt.seq, 0, 0.0, voyage_plan);
        for (int a = 0; a < kAltPts; ++a) {
            int k_idx = std::min(CandidateManoeuvrePlan::kCandPts - 1, a * 2 + 1);
            dst.e[a] = tmp_p.cand_e[k_idx];
            dst.n[a] = tmp_p.cand_n[k_idx];
            dst.t[a] = tmp_p.cand_t[k_idx];
        }
        ++alt_out;
    }

    fill_preview_points(plan, own_state, route, committed_seq_, current_seg_idx_, sim_time_s - segment_start_s_, voyage_plan);
    populate_plan_corridors(plan, route);
    plan.search_us = elapsed_us_since(t_start);
    return plan;
}

CandidateManoeuvrePlan StrategicNavigator::search_offline_reference(
    const HelmfishScenarioInput& input,
    double budget_us
) {
    StrategicNavigator ref(cfg_);
    ref.cfg_.budget_deep_us = budget_us;
    ref.cfg_.budget_emergency_us = budget_us;
    ref.cfg_.budget_swarm_us = budget_us;
    SearchProfile p = input.swarm_active ? SearchProfile::SWARM_SURVIVAL : SearchProfile::DEEP;
    return ref.evaluate(
        input.sim_time_s, 1, 0ULL, 1, true, input.visibility, input.waterway,
        input.own_state, input.route, input.targets, input.target_preds, input.risks,
        input.target_count, p, input.swarm_active, input.hazard_zones, input.hazard_zone_count,
        input.voyage_plan
    );
}

}  // namespace nereus_rt
