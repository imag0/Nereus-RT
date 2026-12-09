#include "nereus_rt/collision.hpp"
#include "nereus_rt/colreg.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/strategic_planner.hpp"
#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace nereus_rt;

namespace {

struct ScenarioBenchMetrics {
    std::string name;
    uint32_t world_vessels = 0;
    uint32_t swarm_pct = 0;
    double duration_s = 0.0;
    uint32_t eval_calls = 0;
    uint32_t active_avoid_calls = 0;
    uint32_t infeasible_calls = 0;
    uint32_t slow53_fallback_calls = 0;
    uint32_t emergency_action_calls = 0;
    uint32_t monitor_calls = 0;
    double min_ref_sep_m = 1e9;
    double min_hull_clearance_m = 1e9;
    uint32_t close_call_lt100_ticks = 0;
    uint32_t hull_collision_ticks = 0;
    uint32_t reversals = 0;
    uint32_t replans = 0;
    uint32_t switches = 0;
    double route_progress_pct = 0.0;
    double mean_speed_mps = 0.0;
    double mean_search_us = 0.0;
    double max_search_us = 0.0;
    double max_nodes = 0.0;
    uint32_t max_depth = 0;
    uint32_t max_corridors = 0;
    double min_rem_man = 1.0;
    std::string sample_reason;
    std::string sample_pv;
};

VesselPredictionResult make_cv_pred(const TrafficVesselTelemetry& t) {
    VesselPredictionResult p;
    p.vessel_id = t.vessel_id;
    p.valid = 1;
    auto vg = body_to_earth_vel({t.state[3], t.state[4]}, t.state[2]);
    for (int s = 0; s < kHorizonSteps; ++s) {
        double dt = static_cast<double>(s + 1);
        p.trajectory[s * 6 + 0] = t.state[0] + vg[0] * dt;
        p.trajectory[s * 6 + 1] = t.state[1] + vg[1] * dt;
        p.trajectory[s * 6 + 2] = t.state[2];
        p.trajectory[s * 6 + 3] = t.state[3];
        p.trajectory[s * 6 + 4] = t.state[4];
        double sd = std::pow(2.5 + 0.45 * dt, 2);
        p.cov_xy[s * 4 + 0] = sd;
        p.cov_xy[s * 4 + 3] = sd;
    }
    return p;
}

VesselPredictionResult make_own_cv_pred(const State6& own) {
    VesselPredictionResult p;
    p.is_ownship = 1;
    p.valid = 1;
    auto vg = body_to_earth_vel({own[3], own[4]}, own[2]);
    for (int s = 0; s < kHorizonSteps; ++s) {
        double dt = static_cast<double>(s + 1);
        p.trajectory[s * 6 + 0] = own[0] + vg[0] * dt;
        p.trajectory[s * 6 + 1] = own[1] + vg[1] * dt;
        p.trajectory[s * 6 + 2] = own[2];
        p.trajectory[s * 6 + 3] = own[3];
        p.trajectory[s * 6 + 4] = own[4];
        double sd = std::pow(2.0 + 0.35 * dt, 2);
        p.cov_xy[s * 4 + 0] = sd;
        p.cov_xy[s * 4 + 3] = sd;
    }
    return p;
}

std::string g_diag_target;
uint32_t g_worker_threads = 1;
bool g_run_ref_audit = false;

ScenarioBenchMetrics run_world_scenario(
    const std::string& label,
    const std::string& preset,
    uint32_t world_n,
    uint64_t seed,
    uint32_t swarm_pct,
    bool director,
    double duration_s
) {
    auto gen = std::make_unique<MaritimeScenarioGenerator>();
    auto risk_eng = std::make_unique<CollisionRiskEngine>();
    StrategicPlannerConfig ncfg;
    ncfg.worker_threads = g_worker_threads;
    auto nav = std::make_unique<StrategicNavigator>(ncfg);
    auto snap = std::make_unique<TelemetrySnapshot>();
    auto tpreds = std::make_unique<std::vector<VesselPredictionResult>>(kMaxVessels);
    auto risks = std::make_unique<std::vector<TargetCollisionRisk>>(kMaxVessels);

    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    f.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    f.target_vessel_count = world_n;
    f.world_seed = seed;
    f.encounter_director_enabled = director ? 1 : 0;
    f.swarm_enabled = (swarm_pct > 0) ? 1 : 0;
    f.swarm_ratio_pct = static_cast<uint8_t>(swarm_pct);
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "%s", preset.c_str());

    gen->configure(preset, vp, world_n, seed);

    ScenarioBenchMetrics m;
    m.name = label;
    m.world_vessels = world_n;
    m.swarm_pct = swarm_pct;
    m.duration_s = duration_s;

    int total_steps = static_cast<int>(std::round(duration_s / 0.1));
    CandidateManoeuvrePlan plan{};
    double sum_search_us = 0.0;
    double sum_spd = 0.0;

    for (int step = 0; step < total_steps; ++step) {
        gen->step_and_emit_into(0.1, f, *snap, (step > 0) ? &plan : nullptr);
        sum_spd += snap->own_truth[3];

        // Evaluate physical hull clearances across all simulated world actors (truth audit)
        const auto& actors = gen->world_actors();
        bool close100 = false;
        bool coll = false;
        for (const auto& act : actors) {
            if (!act.active) continue;
            double d = std::hypot(act.state[0] - snap->own_truth[0], act.state[1] - snap->own_truth[1]);
    double hull_clr = d - 0.5 * (vp.lbp + act.loa_m) * 0.45;
            m.min_ref_sep_m = std::min(m.min_ref_sep_m, d);
            m.min_hull_clearance_m = std::min(m.min_hull_clearance_m, hull_clr);
            if (d < 100.0) close100 = true;
            if (hull_clr < 0.0) coll = true;
        }
        if (close100) ++m.close_call_lt100_ticks;
        if (coll) ++m.hull_collision_ticks;

        if (step % 5 == 0) {
            uint32_t tc = std::min<uint32_t>(snap->traffic_count, kMaxVessels);
            for (uint32_t i = 0; i < tc; ++i) {
                (*tpreds)[i] = make_cv_pred(snap->traffic[i]);
            }
            auto own_p = make_own_cv_pred(snap->own_truth);
            size_t rcnt = risk_eng->evaluate_all(
                snap->own_truth, own_p, snap->traffic, tpreds->data(), tc,
                risks->data(), kMaxVessels, snap->sim_time_s, snap->visibility, snap->waterway
            );
            plan = nav->evaluate(
                snap->sim_time_s, snap->tick_seq, 0ULL, 1, true,
                snap->visibility, snap->waterway, snap->own_truth, snap->route_progress,
                snap->traffic, tpreds->data(), risks->data(), rcnt,
                SearchProfile::AUTO, (swarm_pct > 0),
                gen->hazard_zones().data(), gen->hazard_zones().size()
            );

            if (!g_diag_target.empty() && label.find(g_diag_target) != std::string::npos && (step % 50 == 0)) {
                double d_near = 1e9;
                uint32_t near_id = 0;
                for (uint32_t i = 0; i < tc; ++i) {
                    double d = std::hypot(snap->traffic[i].state[0] - snap->own_truth[0],
                                          snap->traffic[i].state[1] - snap->own_truth[1]);
                    if (d < d_near) { d_near = d; near_id = snap->traffic[i].vessel_id; }
                }
                std::printf("[DIAG %s t=%.1f] near=#%u(%.0fm) st=%s prof=%s act=%u inf=%u hdg=%.0f spd=%.1fkn cpa=%.0f hull=%.0f d=%u corr=%u free=%.0f%% %s\n",
                            label.c_str(), snap->sim_time_s, near_id, d_near,
                            StrategicNavigator::state_name(plan.avoidance_state),
                            StrategicNavigator::profile_name(plan.search_profile),
                            plan.manoeuvre_active, plan.infeasible,
                            plan.cmd_heading_rad * 180.0 / kPi, plan.cmd_speed_mps * 1.94384,
                            plan.min_predicted_cpa_m, plan.min_hull_clearance_m,
                            plan.completed_depth, plan.escape_corridor_count,
                            plan.remaining_manoeuvrability * 100.0, plan.diagnostic_text);
            }
            ++m.eval_calls;
            sum_search_us += plan.search_us;
            m.max_search_us = std::max(m.max_search_us, plan.search_us);
            m.max_nodes = std::max(m.max_nodes, static_cast<double>(plan.nodes_evaluated));
            m.max_depth = std::max<uint32_t>(m.max_depth, plan.completed_depth);
            m.max_corridors = std::max<uint32_t>(m.max_corridors, plan.escape_corridor_count);
            if (plan.manoeuvre_active || plan.emergency_action_active) {
                m.min_rem_man = std::min(m.min_rem_man, plan.remaining_manoeuvrability);
            }
            if (plan.avoidance_state == AvoidanceState::MONITOR) ++m.monitor_calls;
            if (plan.manoeuvre_active && !plan.infeasible) ++m.active_avoid_calls;
            if (plan.emergency_action_active) ++m.emergency_action_calls;
            if (plan.infeasible) {
                ++m.infeasible_calls;
                if (plan.cmd_speed_mps < 3.0) ++m.slow53_fallback_calls;
                if (m.sample_reason.empty()) {
                    m.sample_reason = plan.replan_reason;
                    m.sample_pv = plan.pv_text;
                }
            }
        }
    }

    m.reversals = gen->cmd_reversal_count();
    m.replans = plan.replan_count;
    m.switches = plan.plan_switch_count;
    m.route_progress_pct = snap->route_progress.route_progress_frac * 100.0;
    m.mean_speed_mps = (total_steps > 0) ? (sum_spd / total_steps) : 0.0;
    m.mean_search_us = (m.eval_calls > 0) ? (sum_search_us / m.eval_calls) : 0.0;
    if (m.sample_pv.empty()) m.sample_pv = plan.pv_text;
    if (m.sample_reason.empty()) m.sample_reason = plan.replan_reason;
    return m;
}

TrafficVesselTelemetry make_actor_tgt(uint32_t id, double e, double n, double psi, double spd, double loa = 90.0) {
    TrafficVesselTelemetry t;
    t.vessel_id = id;
    t.active = 1;
    t.has_ais = 1;
    t.has_radar = 1;
    t.loa_m = loa;
    t.beam_m = loa * 0.16;
    t.state = {e, n, wrap_pi(psi), spd, 0.0, 0.0};
    auto vg = body_to_earth_vel({spd, 0.0}, wrap_pi(psi));
    t.sog_mps = std::hypot(vg[0], vg[1]);
    t.cog_rad = std::atan2(vg[0], vg[1]);
    t.pos_std_m = 2.5;
    return t;
}

ScenarioBenchMetrics run_crafted_static_encounter(
    const std::string& label,
    const std::vector<TrafficVesselTelemetry>& initial_tgts,
    double duration_s
) {
    auto risk_eng = std::make_unique<CollisionRiskEngine>();
    StrategicPlannerConfig ncfg;
    ncfg.worker_threads = g_worker_threads;
    auto nav = std::make_unique<StrategicNavigator>(ncfg);
    auto rp = std::make_unique<RoutePlanner>();
    auto ctrl = std::make_unique<SimulatedVesselController>();
    auto vp = VesselParams::default_darus_patrol();

    rp->set_plan(RoutePlanner::build_preset_route("open_sea"));
    State6 own{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    ctrl->reset(18.85, 0.0);

    std::vector<TrafficVesselTelemetry> tgts = initial_tgts;
    std::vector<VesselPredictionResult> tpreds(tgts.size());
    std::vector<TargetCollisionRisk> risks(tgts.size());

    ScenarioBenchMetrics m;
    m.name = label;
    m.world_vessels = static_cast<uint32_t>(tgts.size());
    m.duration_s = duration_s;

    int total_steps = static_cast<int>(std::round(duration_s / 0.1));
    CandidateManoeuvrePlan plan{};
    double sum_search_us = 0.0;
    double sum_spd = 0.0;

    for (int step = 0; step < total_steps; ++step) {
        double t_s = step * 0.1;
        auto prog = rp->evaluate_and_advance(own);
        uint8_t leg = 0;
        double hdg_sp = 0.0;
        bool av = false, ret = false;
        Control4 u_ctrl = ctrl->compute_control(
            0.1, t_s, "crafted", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
            own, prog, (step > 0) ? &plan : nullptr, leg, hdg_sp, av, ret
        );
        own = base_imex_step(vp, own, u_ctrl, 0.1);
        sum_spd += own[3];

        bool c100 = false, coll = false;
        for (auto& tg : tgts) {
            auto vg = body_to_earth_vel({tg.state[3], tg.state[4]}, tg.state[2]);
            tg.state[0] += vg[0] * 0.1;
            tg.state[1] += vg[1] * 0.1;
            double d = std::hypot(tg.state[0] - own[0], tg.state[1] - own[1]);
            double hc = d - 0.5 * (vp.lbp + tg.loa_m) * 0.45;
            m.min_ref_sep_m = std::min(m.min_ref_sep_m, d);
            m.min_hull_clearance_m = std::min(m.min_hull_clearance_m, hc);
            if (d < 100.0) c100 = true;
            if (hc < 0.0) coll = true;
        }
        if (c100) ++m.close_call_lt100_ticks;
        if (coll) ++m.hull_collision_ticks;

        if (step % 5 == 0) {
            for (size_t i = 0; i < tgts.size(); ++i) tpreds[i] = make_cv_pred(tgts[i]);
            auto own_p = make_own_cv_pred(own);
            size_t rc = risk_eng->evaluate_all(
                own, own_p, tgts.data(), tpreds.data(), tgts.size(),
                risks.data(), tgts.size(), t_s
            );
            plan = nav->evaluate(
                t_s, static_cast<uint64_t>(step), 0ULL, 1, true,
                VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
                own, prog, tgts.data(), tpreds.data(), risks.data(), rc
            );
            if (!g_diag_target.empty() && label.find(g_diag_target) != std::string::npos && (step % 50 == 0)) {
                double d_near = 1e9;
                uint32_t near_id = 0;
                for (size_t i = 0; i < tgts.size(); ++i) {
                    double d = std::hypot(tgts[i].state[0] - own[0], tgts[i].state[1] - own[1]);
                    if (d < d_near) { d_near = d; near_id = tgts[i].vessel_id; }
                }
                std::printf("[DIAG %s t=%.1f] near=#%u(%.0fm) st=%s prof=%s act=%u inf=%u hdg=%.0f spd=%.1fkn cpa=%.0f hull=%.0f d=%u corr=%u free=%.0f%% %s\n",
                            label.c_str(), t_s, near_id, d_near,
                            StrategicNavigator::state_name(plan.avoidance_state),
                            StrategicNavigator::profile_name(plan.search_profile),
                            plan.manoeuvre_active, plan.infeasible,
                            plan.cmd_heading_rad * 180.0 / kPi, plan.cmd_speed_mps * 1.94384,
                            plan.min_predicted_cpa_m, plan.min_hull_clearance_m,
                            plan.completed_depth, plan.escape_corridor_count,
                            plan.remaining_manoeuvrability * 100.0, plan.diagnostic_text);
            }
            ++m.eval_calls;
            sum_search_us += plan.search_us;
            m.max_search_us = std::max(m.max_search_us, plan.search_us);
            m.max_nodes = std::max(m.max_nodes, static_cast<double>(plan.nodes_evaluated));
            if (plan.avoidance_state == AvoidanceState::MONITOR) ++m.monitor_calls;
            if (plan.manoeuvre_active && !plan.infeasible) ++m.active_avoid_calls;
            if (plan.infeasible) {
                ++m.infeasible_calls;
                if (plan.cmd_speed_mps < 3.0) ++m.slow53_fallback_calls;
                if (m.sample_reason.empty()) {
                    m.sample_reason = plan.replan_reason;
                    m.sample_pv = plan.pv_text;
                }
            }
        }
    }

    m.reversals = ctrl->reversal_count();
    m.replans = plan.replan_count;
    m.switches = plan.plan_switch_count;
    m.mean_speed_mps = sum_spd / std::max(1, total_steps);
    m.mean_search_us = (m.eval_calls > 0) ? (sum_search_us / m.eval_calls) : 0.0;
    if (m.sample_pv.empty()) m.sample_pv = plan.pv_text;
    if (m.sample_reason.empty()) m.sample_reason = plan.replan_reason;
    return m;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_json;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--out" && i + 1 < argc) out_json = argv[++i];
        else if (a == "--diag" && i + 1 < argc) g_diag_target = argv[++i];
        else if (a == "--threads" && i + 1 < argc) g_worker_threads = static_cast<uint32_t>(std::stoi(argv[++i]));
        else if (a == "--ref-audit") g_run_ref_audit = true;
    }

    auto want = [&](const char* nm) {
        return g_diag_target.empty() || std::string(nm).find(g_diag_target) != std::string::npos;
    };
    std::vector<ScenarioBenchMetrics> rows;
    if (want("open_sea_clear_6v")) rows.push_back(run_world_scenario("open_sea_clear_6v", "open_sea", 6, 20261215ULL, 0, false, 90.0));
    if (want("port_approach_12v")) rows.push_back(run_world_scenario("port_approach_12v", "port_approach", 12, 20261215ULL, 0, true, 120.0));
    if (want("mixed_256_dense")) rows.push_back(run_world_scenario("mixed_256_dense", "mixed_maritime", 256, 20261215ULL, 0, true, 150.0));
    if (want("fishing_128_erratic")) rows.push_back(run_world_scenario("fishing_128_erratic", "fishing_grounds", 128, 424242ULL, 0, true, 150.0));
    if (want("swarm_50pct_64v")) rows.push_back(run_world_scenario("swarm_50pct_64v", "mixed_maritime", 64, 20261215ULL, 50, true, 150.0));
    if (want("swarm_100pct_48v")) rows.push_back(run_world_scenario("swarm_100pct_48v", "open_sea", 48, 8080ULL, 100, true, 150.0));
    if (want("scaled_2048_mixed25")) rows.push_back(run_world_scenario("scaled_2048_mixed25", "mixed_maritime", 2048, 777777ULL, 25, true, 120.0));

    // Crafted Scenario A: Needs multi-step starboard-then-port / speed sequence (180s fixed hold hits secondary!)
    if (want("synth_two_stage_escape")) rows.push_back(run_crafted_static_encounter(
        "synth_two_stage_escape",
        {
            make_actor_tgt(901, 45.0, 520.0, kPi, 6.0),             // Head-on blocker
            make_actor_tgt(902, -320.0, 420.0, kPi * 0.5, 5.5),     // Port bow blocking port turn
            make_actor_tgt(903, 980.0, 860.0, -kPi * 0.72, 6.2),    // Secondary hazard blocking long 180s +45deg hold
            make_actor_tgt(904, 1200.0, 320.0, -kPi * 0.5, 5.8)     // Wide starboard beam blocker for extreme +75deg hold
        },
        160.0
    ));

    // Crafted Scenario B: Narrow fine corridor ~+10 deg (coarse 0/+16/+26/-18 fails!)
    if (want("synth_narrow_gap_10deg")) rows.push_back(run_crafted_static_encounter(
        "synth_narrow_gap_10deg",
        {
            make_actor_tgt(911, 0.0, 620.0, kPi, 6.0),              // Dead ahead reciprocal -> blocks 0 deg
            make_actor_tgt(912, 310.0, 620.0, kPi, 6.0),            // Stbd lane -> blocks +24..+35 deg
            make_actor_tgt(913, -240.0, 620.0, kPi, 6.0),           // Port lane -> blocks port turns
            make_actor_tgt(914, 580.0, 540.0, kPi, 6.0)             // Outer stbd
        },
        130.0
    ));

    // Crafted Scenario C: Physical surround trap at short range -> must honestly report unresolved risk!
    if (want("synth_true_physical_trap")) {
        std::vector<TrafficVesselTelemetry> trap;
        for (int i = 0; i < 8; ++i) {
            double a = i * (2.0 * kPi / 8.0);
            trap.push_back(make_actor_tgt(static_cast<uint32_t>(950 + i), std::sin(a) * 195.0, std::cos(a) * 195.0, wrap_pi(a + kPi), 6.0));
        }
        rows.push_back(run_crafted_static_encounter("synth_true_physical_trap", trap, 35.0));
    }

    std::cout << "Scenario                       | N     | Swm | Evals | Active | Inf  | EmAct | MinSep_m | HullClr | Close | D | Corr | Rev | Sw | MeanUs  | MaxUs   | Reason\n";
    std::cout << "-------------------------------+-------+-----+-------+--------+------+-------+----------+---------+-------+---+------+-----+----+---------+---------+--------------------------\n";
    for (const auto& r : rows) {
        std::printf(
            "%-30s | %5u | %2u%% | %5u | %6u | %4u | %5u | %8.1f | %7.1f | %5u | %1u | %4u | %3u | %2u | %7.1f | %7.1f | %s\n",
            r.name.c_str(), r.world_vessels, r.swarm_pct, r.eval_calls, r.active_avoid_calls,
            r.infeasible_calls, r.emergency_action_calls, r.min_ref_sep_m, r.min_hull_clearance_m,
            r.close_call_lt100_ticks, r.max_depth, r.max_corridors, r.reversals, r.switches,
            r.mean_search_us, r.max_search_us, r.sample_reason.c_str()
        );
    }

    auto esc = [](const std::string& s) {
        std::string r;
        r.reserve(s.size() + 4);
        for (char c : s) {
            if (c == '"' || c == '\\') r.push_back('\\');
            r.push_back(c);
        }
        return r;
    };
    if (g_run_ref_audit) {
        auto audit_case = [&](const char* nm, const std::string& preset, uint32_t wn, uint64_t sd, uint32_t sw) {
            auto gen = std::make_unique<MaritimeScenarioGenerator>();
            auto re = std::make_unique<CollisionRiskEngine>();
            auto nav_on = std::make_unique<StrategicNavigator>();
            auto snap = std::make_unique<TelemetrySnapshot>();
            VesselParams vp = VesselParams::default_darus_patrol();
            FaultControlState f{};
            f.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
            f.target_vessel_count = wn;
            f.world_seed = sd;
            f.swarm_enabled = (sw > 0) ? 1 : 0;
            f.swarm_ratio_pct = static_cast<uint8_t>(sw);
            std::snprintf(f.scenario_name, sizeof(f.scenario_name), "%s", preset.c_str());
            gen->configure(preset, vp, wn, sd);
            gen->step_and_emit_into(0.1, f, *snap);
            uint32_t tc = std::min<uint32_t>(snap->traffic_count, kMaxVessels);
            std::vector<VesselPredictionResult> tpreds(tc);
            std::vector<TargetCollisionRisk> rks(tc);
            for (uint32_t i = 0; i < tc; ++i) tpreds[i] = make_cv_pred(snap->traffic[i]);
            size_t rc = re->evaluate_all(snap->own_truth, make_own_cv_pred(snap->own_truth),
                                         snap->traffic, tpreds.data(), tc, rks.data(), tc,
                                         snap->sim_time_s, snap->visibility, snap->waterway);
            HelmfishScenarioInput hi{};
            hi.sim_time_s = snap->sim_time_s;
            hi.visibility = snap->visibility;
            hi.waterway = snap->waterway;
            hi.own_state = snap->own_truth;
            hi.route = snap->route_progress;
            hi.targets = snap->traffic;
            hi.target_preds = tpreds.data();
            hi.risks = rks.data();
            hi.target_count = rc;
            hi.hazard_zones = gen->hazard_zones().data();
            hi.hazard_zone_count = gen->hazard_zones().size();
            hi.swarm_active = (sw > 0);
            CandidateManoeuvrePlan p_on = nav_on->evaluate(
                hi.sim_time_s, 1, 0ULL, 1, true, hi.visibility, hi.waterway,
                hi.own_state, hi.route, hi.targets, hi.target_preds, hi.risks, hi.target_count,
                SearchProfile::AUTO, hi.swarm_active, hi.hazard_zones, hi.hazard_zone_count
            );
            CandidateManoeuvrePlan p_ref = nav_on->search_offline_reference(hi, 180000.0);
            std::printf("[REF-AUDIT %-20s] online(inf=%u act=%u d=%u %.1fms CPA=%.0fm) vs offline_180ms(inf=%u act=%u d=%u %.1fms CPA=%.0fm)\n",
                        nm, p_on.infeasible, p_on.manoeuvre_active, p_on.completed_depth, p_on.search_us / 1000.0, p_on.min_predicted_cpa_m,
                        p_ref.infeasible, p_ref.manoeuvre_active, p_ref.completed_depth, p_ref.search_us / 1000.0, p_ref.min_predicted_cpa_m);
        };
        audit_case("port_approach_12v", "port_approach", 12, 20261215ULL, 0);
        audit_case("fishing_128_erratic", "fishing_grounds", 128, 424242ULL, 0);
        audit_case("mixed_256_dense", "mixed_maritime", 256, 20261215ULL, 0);
        audit_case("swarm_50pct_64v", "mixed_maritime", 64, 20261215ULL, 50);
    }

    if (!out_json.empty()) {
        std::ofstream ofs(out_json);
        ofs << "{\n  \"platform\": \"" << platform::runtime_platform_name() << "\",\n  \"results\": [\n";
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& r = rows[i];
            ofs << "    {\"name\":\"" << esc(r.name)
                << "\",\"world_vessels\":" << r.world_vessels
                << ",\"swarm_pct\":" << r.swarm_pct
                << ",\"eval_calls\":" << r.eval_calls
                << ",\"active_avoid_calls\":" << r.active_avoid_calls
                << ",\"infeasible_calls\":" << r.infeasible_calls
                << ",\"slow53_fallback_calls\":" << r.slow53_fallback_calls
                << ",\"monitor_calls\":" << r.monitor_calls
                << ",\"min_ref_sep_m\":" << r.min_ref_sep_m
                << ",\"min_hull_clearance_m\":" << r.min_hull_clearance_m
                << ",\"close_call_lt100_ticks\":" << r.close_call_lt100_ticks
                << ",\"hull_collision_ticks\":" << r.hull_collision_ticks
                << ",\"reversals\":" << r.reversals
                << ",\"replans\":" << r.replans
                << ",\"switches\":" << r.switches
                << ",\"mean_speed_mps\":" << r.mean_speed_mps
                << ",\"mean_search_us\":" << r.mean_search_us
                << ",\"max_search_us\":" << r.max_search_us
                << ",\"max_nodes\":" << r.max_nodes
                << ",\"sample_reason\":\"" << esc(r.sample_reason) << "\""
                << ",\"sample_pv\":\"" << esc(r.sample_pv) << "\"}";
            if (i + 1 < rows.size()) ofs << ",";
            ofs << "\n";
        }
        ofs << "  ]\n}\n";
    }
    return 0;
}
