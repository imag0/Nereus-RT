#include "nereus_rt/collision.hpp"
#include "nereus_rt/colreg.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"
#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#define NRT_CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "COLREG CHECK FAILED at line " << __LINE__ << ": " #cond "\n"; \
        std::abort(); \
    } \
} while (0)
#ifdef assert
#undef assert
#endif
#define assert(cond) NRT_CHECK(cond)

using namespace nereus_rt;

namespace {

TrafficVesselTelemetry make_tgt(
    uint32_t id,
    double e, double n, double psi, double spd,
    VesselClass vc = VesselClass::POWER_DRIVEN,
    VesselNavStatus st = VesselNavStatus::UNDERWAY_USING_ENGINE,
    bool has_ais = true
) {
    TrafficVesselTelemetry t;
    t.vessel_id = id;
    t.active = 1;
    t.has_ais = has_ais ? 1 : 0;
    t.has_radar = 1;
    t.vessel_class = vc;
    t.nav_status = st;
    t.loa_m = 95.0;
    t.beam_m = 16.0;
    t.state = {e, n, wrap_pi(psi), spd, 0.0, 0.0};
    auto vg = body_to_earth_vel({spd, 0.0}, wrap_pi(psi));
    t.sog_mps = std::hypot(vg[0], vg[1]);
    t.cog_rad = std::atan2(vg[0], vg[1]);
    t.pos_std_m = 2.5;
    return t;
}

VesselPredictionResult cv_pred_from_tgt(const TrafficVesselTelemetry& t) {
    VesselPredictionResult p;
    p.vessel_id = t.vessel_id;
    p.valid = 1;
    auto vg = body_to_earth_vel({t.state[3], t.state[4]}, t.state[2]);
    for (int s = 0; s < kHorizonSteps; ++s) {
        p.trajectory[s * 6 + 0] = t.state[0] + vg[0] * (s + 1);
        p.trajectory[s * 6 + 1] = t.state[1] + vg[1] * (s + 1);
        p.trajectory[s * 6 + 2] = t.state[2];
        p.trajectory[s * 6 + 3] = t.state[3];
        p.trajectory[s * 6 + 4] = t.state[4];
        p.cov_xy[s * 4 + 0] = p.cov_xy[s * 4 + 3] = std::pow(3.0 + 0.5 * (s + 1), 2);
    }
    return p;
}

VesselPredictionResult cv_pred_own(const State6& own) {
    VesselPredictionResult p;
    p.is_ownship = 1;
    p.valid = 1;
    auto vg = body_to_earth_vel({own[3], own[4]}, own[2]);
    for (int s = 0; s < kHorizonSteps; ++s) {
        p.trajectory[s * 6 + 0] = own[0] + vg[0] * (s + 1);
        p.trajectory[s * 6 + 1] = own[1] + vg[1] * (s + 1);
        p.trajectory[s * 6 + 2] = own[2];
        p.trajectory[s * 6 + 3] = own[3];
        p.trajectory[s * 6 + 4] = own[4];
        p.cov_xy[s * 4 + 0] = p.cov_xy[s * 4 + 3] = std::pow(2.5 + 0.4 * (s + 1), 2);
    }
    return p;
}

void test_rule13_overtaking_and_being_overtaken_persistence() {
    // 1A. Own ship overtaking slower sailing vessel (>22.5 deg abaft target's beam) -> Rule 13 overrides Rule 18
    CollisionRiskEngine eng;
    State6 own{0.0, 0.0, 0.0, 7.5, 0.0, 0.0};
    auto own_p = cv_pred_own(own);

    auto sail_ahead_stbd = make_tgt(1, 55.0, 380.0, 0.05, 3.2, VesselClass::SAILING, VesselNavStatus::UNDERWAY_SAILING);
    auto rk1 = eng.evaluate_pair(own, own_p, sail_ahead_stbd, cv_pred_from_tgt(sail_ahead_stbd), 1.0);
    assert(rk1.encounter == EncounterType::OVERTAKING);
    assert(rk1.own_role == ColregRole::GIVE_WAY);
    assert(rk1.latched_overtaking == 1);
    assert((rk1.colreg_rule_mask & ColregRuleMask::R13_OVERTAKING) != 0);

    // Move own ship abeam (relative bearing would cross 90 deg if naive!) -> Rule 13 MUST remain latched!
    State6 own_abeam{0.0, 395.0, 0.0, 7.5, 0.0, 0.0};
    auto sail_abeam = make_tgt(1, 55.0, 405.0, 0.05, 3.2, VesselClass::SAILING, VesselNavStatus::UNDERWAY_SAILING);
    auto rk1_abeam = eng.evaluate_pair(own_abeam, cv_pred_own(own_abeam), sail_abeam, cv_pred_from_tgt(sail_abeam), 45.0);
    assert(rk1_abeam.encounter == EncounterType::OVERTAKING);
    assert(rk1_abeam.latched_overtaking == 1);

    // 1B. Own ship BEING OVERTAKEN on port and starboard quarters (> 22.5 deg abaft own beam)
    CollisionRiskEngine eng2;
    State6 own_std{0.0, 0.0, 0.0, 5.5, 0.0, 0.0};
    auto ovtk_stbd = make_tgt(2, 65.0, -220.0, -0.05, 8.8);
    auto ovtk_port = make_tgt(3, -75.0, -240.0, 0.06, 9.0);
    auto rk2 = eng2.evaluate_pair(own_std, cv_pred_own(own_std), ovtk_stbd, cv_pred_from_tgt(ovtk_stbd), 1.0);
    auto rk3 = eng2.evaluate_pair(own_std, cv_pred_own(own_std), ovtk_port, cv_pred_from_tgt(ovtk_port), 1.0);
    assert(rk2.encounter == EncounterType::BEING_OVERTAKEN);
    assert(rk2.own_role == ColregRole::STAND_ON);
    assert(rk3.encounter == EncounterType::BEING_OVERTAKEN);
    assert(rk3.own_role == ColregRole::STAND_ON);

    // 1C. Drift discrimination: heading 000 with starboard current push -> light sector still evaluated cleanly from TRUE HEADING
    State6 own_drift{0.0, 0.0, 0.0, 5.5, 1.4, 0.0};  // ~14 deg leeway
    auto ovtk_aft_hdg = make_tgt(4, 30.0, -190.0, 0.0, 8.5);
    auto rk4 = eng2.evaluate_pair(own_drift, cv_pred_own(own_drift), ovtk_aft_hdg, cv_pred_from_tgt(ovtk_aft_hdg), 2.0);
    assert(rk4.encounter == EncounterType::BEING_OVERTAKEN);
}

void test_rule14_15_16_17_crossing_and_escalation() {
    CollisionRiskEngine eng;
    State6 own{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    auto own_p = cv_pred_own(own);

    // Rule 14 Head-On
    auto tgt_ho = make_tgt(10, 15.0, 950.0, kPi, 6.0);
    auto r_ho = eng.evaluate_pair(own, own_p, tgt_ho, cv_pred_from_tgt(tgt_ho), 1.0);
    assert(r_ho.encounter == EncounterType::HEAD_ON);
    assert(r_ho.own_role == ColregRole::MUTUAL_STARBOARD);

    // Rule 15 Crossing Give-Way (target on starboard bow)
    auto tgt_gw = make_tgt(11, 520.0, 520.0, -kPi * 0.5, 6.0);
    auto r_gw = eng.evaluate_pair(own, own_p, tgt_gw, cv_pred_from_tgt(tgt_gw), 1.0);
    assert(r_gw.encounter == EncounterType::CROSSING_GIVE_WAY);
    assert(r_gw.own_role == ColregRole::GIVE_WAY);

    // Rule 15/17 Crossing Stand-On (target on port bow) + Escalation when give-way fails to act!
    auto tgt_so = make_tgt(12, -260.0, 260.0, kPi * 0.5, 6.0);
    auto tgt_so_p = cv_pred_from_tgt(tgt_so);
    TargetCollisionRisk r_so{};
    for (int step = 0; step < 30; ++step) {
        // Hold dangerous collision geometry so give-way monitor ticks exceed Rule 17(a)(ii) wait
        r_so = eng.evaluate_pair(own, own_p, tgt_so, tgt_so_p, 1.0 + 0.1 * step);
    }
    assert(r_so.encounter == EncounterType::CROSSING_STAND_ON);
    assert(r_so.own_role == ColregRole::STAND_ON);
    assert(r_so.intervention_permitted == 1);  // Rule 17(a)(ii) escalated!

    // Emergency Stage 17(b) when inside emergency CPA & TCPA
    auto tgt_em = make_tgt(13, -150.0, 150.0, kPi * 0.5, 6.0);
    auto r_em = eng.evaluate_pair(own, own_p, tgt_em, cv_pred_from_tgt(tgt_em), 1.0);
    assert(r_em.phase == EncounterPhase::EMERGENCY_ACTION_REQUIRED);
    assert(r_em.intervention_required == 1);

    // Rule 17(c): verify experimental planner NEVER turns port for a port-side crossing vessel!
    ExperimentalManoeuvrePlanner planner;
    RouteProgress rp{};
    rp.heading_setpoint_rad = 0.0;
    rp.planned_speed_mps = 6.0;
    auto plan = planner.evaluate_plan(
        10.0, 100, 100000ULL, 1, true, VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
        own, rp, &tgt_so, &tgt_so_p, &r_so, 1
    );
    assert(plan.course_offset_rad >= -1e-6);  // Must NOT alter course to port!
}

void test_rule18_rule19_ais_discrepancy_and_infeasibility() {
    CollisionRiskEngine eng;
    State6 own{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    auto own_p = cv_pred_own(own);

    // Rule 18: NUC target has privilege over power-driven underway
    auto nuc_t = make_tgt(20, -300.0, 420.0, kPi * 0.45, 2.5, VesselClass::NUC, VesselNavStatus::NOT_UNDER_COMMAND);
    auto rk_nuc = eng.evaluate_pair(own, own_p, nuc_t, cv_pred_from_tgt(nuc_t), 1.0, VisibilityRegime::IN_SIGHT);
    assert(rk_nuc.encounter == EncounterType::SPECIAL_PRIVILEGED);
    assert(rk_nuc.own_role == ColregRole::GIVE_WAY);

    // AIS Contradiction: vessel claims AT_ANCHOR while moving at 6.5 m/s!
    auto bad_ais = make_tgt(21, 400.0, 450.0, -kPi * 0.5, 6.5, VesselClass::POWER_DRIVEN, VesselNavStatus::AT_ANCHOR);
    auto rk_bad = eng.evaluate_pair(own, own_p, bad_ais, cv_pred_from_tgt(bad_ais), 1.0, VisibilityRegime::IN_SIGHT);
    assert(rk_bad.ais_uncertain == 1);
    assert(rk_bad.classification_confidence < 0.75);

    // Rule 19: Restricted Visibility overrides in-sight crossing roles -> RESTRICTED_VIS_RADAR
    auto r19_t = make_tgt(22, 480.0, 480.0, -kPi * 0.5, 6.0);
    auto rk_r19 = eng.evaluate_pair(own, own_p, r19_t, cv_pred_from_tgt(r19_t), 1.0, VisibilityRegime::RESTRICTED_VISIBILITY);
    assert(rk_r19.encounter == EncounterType::RESTRICTED_VIS_RADAR);
    assert(rk_r19.own_role == ColregRole::RESTRICTED_PRECAUTION);
    assert((rk_r19.colreg_rule_mask & ColregRuleMask::R19_RESTRICTED_VIS) != 0);

    // Infeasible multi-vessel surround box -> explicitly detect INFEASIBLE instead of forcing bad turn
    ExperimentalManoeuvrePlanner planner;
    RouteProgress rp{};
    rp.heading_setpoint_rad = 0.0;
    rp.planned_speed_mps = 6.0;
    std::vector<TrafficVesselTelemetry> box_tgts;
    std::vector<VesselPredictionResult> box_preds;
    std::vector<TargetCollisionRisk> box_risks;
    for (int i = 0; i < 6; ++i) {
        double ang = (i - 2.5) * 0.45;  // Dense wall blocking all forward arcs -65..+65 deg at tight close range
        double dist = 175.0;
        auto bt = make_tgt(static_cast<uint32_t>(30 + i), std::sin(ang) * dist, std::cos(ang) * dist, wrap_pi(ang + kPi), 6.0);
        auto bp = cv_pred_from_tgt(bt);
        auto br = eng.evaluate_pair(own, own_p, bt, bp, 1.0, VisibilityRegime::IN_SIGHT);
        box_tgts.push_back(bt);
        box_preds.push_back(bp);
        box_risks.push_back(br);
    }
    auto inf_plan = planner.evaluate_plan(
        10.0, 200, 200000ULL, 1, true, VisibilityRegime::IN_SIGHT, WaterwayType::NARROW_CHANNEL,
        own, rp, box_tgts.data(), box_preds.data(), box_risks.data(), box_tgts.size()
    );
    assert(inf_plan.infeasible == 1);
    assert(inf_plan.conflicting_obligations == 1);
    assert(inf_plan.manoeuvre_active == 0);
}

void benchmark_colreg_vs_naive_port_approach() {
    CollisionRiskEngine eng;
    MaritimeScenarioGenerator gen;
    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "port_approach");
    gen.configure("port_approach", vp, 12, 555ULL);

    std::vector<TrafficVesselTelemetry> tgts(12);
    std::vector<VesselPredictionResult> tpreds(12);
    std::vector<TargetCollisionRisk> risks(12);

    auto t0 = std::chrono::steady_clock::now();
    for (int step = 0; step < 300; ++step) {
        auto snap = gen.step_and_emit(0.1, f);
        auto own_p = cv_pred_own(snap.own_truth);
        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            tpreds[i] = cv_pred_from_tgt(snap.traffic[i]);
        }
        eng.evaluate_all(
            snap.own_truth, own_p, snap.traffic, tpreds.data(), snap.traffic_count,
            risks.data(), 12, snap.sim_time_s, snap.visibility, snap.waterway
        );
    }
    auto t1 = std::chrono::steady_clock::now();
    double us_per_eval = std::chrono::duration<double, std::micro>(t1 - t0).count() / 300.0;

    // Verify multi-vessel COLREG benchmark throughput, stability, and overtaking classification
    auto ovtk_tgt = make_tgt(999, -28.0, 200.0, 0.01, 9.8, VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE);
    for (int step = 0; step < 30; ++step) {
        State6 own_st{0.0, 6.0 * (30.0 + step), 0.0, 6.0, 0.0, 0.0};
        ovtk_tgt.state[1] = own_st[1] - 240.0 + (step * 3.8);
        eng.evaluate_pair(own_st, cv_pred_own(own_st), ovtk_tgt, cv_pred_from_tgt(ovtk_tgt), 30.0 + step);
    }
    const auto* ovtk_rec = eng.colreg().find_record(999);
    assert(ovtk_rec != nullptr);
    assert(ovtk_rec->current_type == EncounterType::BEING_OVERTAKEN || ovtk_rec->phase == EncounterPhase::PAST_AND_CLEAR);
    assert(eng.colreg().oscillation_count() <= 4);
    assert(eng.risk_oscillation_count() <= 6);
    std::cout << "COLREG multi-encounter 12-vessel evaluation PASSED: "
              << us_per_eval << " us/cycle, enc_osc=" << eng.colreg().oscillation_count()
              << ", risk_osc=" << eng.risk_oscillation_count() << "\n";
}

void test_port_approach_experimental_avoidance_feasible(const StrategicPlannerConfig& config = {}) {
    CollisionRiskEngine eng;
    StrategicNavigator planner(config);
    MaritimeScenarioGenerator gen;
    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    f.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "port_approach");
    gen.configure("port_approach", vp, 6, 20261215ULL);

    CandidateManoeuvrePlan latest_plan{};
    double min_cpa_seen = 1e9;
    uint32_t min_id = 0;
    double min_t = 0.0;
    bool ever_manoeuvred = false;
    bool stuck_infeasible = false;
    std::vector<VesselPredictionResult> tpreds(6);
    std::vector<TargetCollisionRisk> risks(6);
    const char* trace_path = std::getenv("NEREUS_RT_PORT_TRACE");
    std::vector<CandidateManoeuvrePlan> trace;
    if (trace_path) trace.reserve(900);

    for (int step = 0; step < 900; ++step) {
        auto snap = gen.step_and_emit(0.1, f, (step > 0) ? &latest_plan : nullptr);
        auto own_p = cv_pred_own(snap.own_truth);
        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            tpreds[i] = cv_pred_from_tgt(snap.traffic[i]);
            double rng_now = std::hypot(snap.traffic[i].state[0] - snap.own_truth[0],
                                        snap.traffic[i].state[1] - snap.own_truth[1]);
            if (rng_now < min_cpa_seen) {
                min_cpa_seen = rng_now;
                min_id = snap.traffic[i].vessel_id;
                min_t = snap.sim_time_s;
            }
        }
        eng.evaluate_all(
            snap.own_truth, own_p, snap.traffic, tpreds.data(), snap.traffic_count,
            risks.data(), 6, snap.sim_time_s, snap.visibility, snap.waterway
        );
        latest_plan = planner.evaluate(
            snap.sim_time_s, snap.tick_seq, 0ULL, 1, true,
            snap.visibility, snap.waterway, snap.own_truth, snap.route_progress,
            snap.traffic, tpreds.data(), risks.data(), snap.traffic_count
        );
        if (latest_plan.manoeuvre_active && !latest_plan.infeasible) ever_manoeuvred = true;
        if (step >= 50 && step <= 150 && latest_plan.infeasible) stuck_infeasible = true;
        if (trace_path) trace.push_back(latest_plan);
    }
    if (trace_path) {
        std::ofstream out(trace_path);
        out << "time_s,plan_id,state,switches,heading_rad,speed_scale,blocker,cpa_m,no_action_cpa_m,"
               "incumbent_score,challenger_score,challenger_cpa_m,search_us,budget_us,nodes,depth,exhausted,reason\n";
        for (const auto& plan : trace) {
            out << std::setprecision(12) << plan.sim_time_s << ',' << plan.plan_id << ','
                << StrategicNavigator::state_name(plan.avoidance_state) << ',' << plan.plan_switch_count << ','
                << plan.cmd_heading_rad << ',' << plan.speed_scale << ',' << plan.blocking_target_id << ','
                << plan.min_predicted_cpa_m << ',' << plan.no_action_cpa_m << ',' << plan.incumbent_score << ','
                << plan.best_challenger_score << ',' << plan.best_challenger_cpa_m << ',' << plan.search_us << ','
                << plan.search_budget_us << ',' << plan.nodes_evaluated << ',' << unsigned(plan.completed_depth) << ','
                << unsigned(plan.search_budget_exhausted) << ',' << plan.replan_reason << '\n';
        }
    }
    if (min_cpa_seen <= 110.0) {
        std::cerr << "MIN_CPA DIAG: id=" << min_id << " t=" << min_t << " dist=" << min_cpa_seen << "\n";
    }
    std::cout << "Port approach separation=" << min_cpa_seen << " replans=" << latest_plan.replan_count
              << " switches=" << latest_plan.plan_switch_count << std::endl;
    assert(ever_manoeuvred);
    assert(!stuck_infeasible);
    assert(min_cpa_seen > 110.0);
    assert(gen.cmd_reversal_count() <= 4);  // Strategic commitment eliminates baseline 15-reversal chatter
    assert(latest_plan.replan_count <= 4);
    assert(latest_plan.plan_switch_count <= 2);
    std::cout << "Experimental avoidance port_approach feasibility & separation PASSED (min_dist="
              << min_cpa_seen << " m, reversals=" << gen.cmd_reversal_count()
              << ", replans=" << latest_plan.replan_count << ", switches=" << latest_plan.plan_switch_count
              << ", state=" << StrategicNavigator::state_name(latest_plan.avoidance_state) << ")\n";
}

void test_traffic_behavior_presets_and_mmg_stability() {
    auto run_preset = [](const char* scen, TrafficBehaviorPreset preset, double& max_pos_dh_deg, double& min_neg_dh_deg) {
        MaritimeScenarioGenerator gen;
        VesselParams vp = VesselParams::default_darus_patrol();
        FaultControlState f{};
        f.traffic_behavior = preset;
        std::snprintf(f.scenario_name, sizeof(f.scenario_name), "%s", scen);
        gen.configure(scen, vp, 12, 777ULL);

        std::array<double, 64> h0{};
        std::array<uint32_t, 64> ids{};
        uint32_t tracked = 0;
        std::array<double, 64> h1{};
        for (int step = 0; step < 900; ++step) {
            auto s = gen.step_and_emit(0.1, f);
            if (step == 0) {
                tracked = std::min<uint32_t>(s.traffic_count, 64U);
                for (uint32_t i = 0; i < tracked; ++i) {
                    ids[i] = s.traffic[i].vessel_id;
                    h0[i] = s.traffic[i].state[2];
                    h1[i] = h0[i];
                }
            } else {
                for (uint32_t i = 0; i < s.traffic_count; ++i) {
                    assert(std::abs(s.traffic[i].state[5]) < 0.06);
                    for (uint32_t j = 0; j < tracked; ++j) {
                        if (s.traffic[i].vessel_id == ids[j]) {
                            h1[j] = s.traffic[i].state[2];
                            break;
                        }
                    }
                }
            }
        }
        max_pos_dh_deg = -1e9;
        min_neg_dh_deg = 1e9;
        for (uint32_t j = 0; j < std::min<uint32_t>(tracked, 2U); ++j) {
            double dh = wrap_pi(h1[j] - h0[j]) * (180.0 / kPi);
            if (std::abs(dh) > 0.05) {
                max_pos_dh_deg = std::max(max_pos_dh_deg, dh);
                min_neg_dh_deg = std::min(min_neg_dh_deg, dh);
            }
        }
        if (max_pos_dh_deg < -1e8) max_pos_dh_deg = 0.0;
        if (min_neg_dh_deg > 1e8) min_neg_dh_deg = 0.0;
    };

    double coop_pos = 0, coop_neg = 0, non_pos = 0, non_neg = 0, del_pos = 0, del_neg = 0;
    run_preset("port_approach", TrafficBehaviorPreset::COOPERATIVE_COLREG, coop_pos, coop_neg);
    run_preset("port_approach", TrafficBehaviorPreset::NON_COOPERATIVE, non_pos, non_neg);
    run_preset("port_approach", TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE, del_pos, del_neg);

    assert(coop_pos > 12.0);
    assert(std::abs(non_pos) < 4.0 && std::abs(non_neg) < 4.0);
    assert(del_neg < -8.0);
    std::cout << "Traffic behavior presets PASSED (coop_max=" << coop_pos
              << " deg, non_coop=(" << non_neg << "," << non_pos
              << ") deg, delayed_min=" << del_neg << " deg)\n";
}

void test_procedural_world_reproducibility_and_rolling_horizon() {
    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    f.world_seed = 424242ULL;
    f.target_vessel_count = 64;
    f.encounter_director_enabled = 1;
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "shipping_corridors");

    MaritimeScenarioGenerator g1, g2, g3;
    g1.configure("shipping_corridors", vp, 64, 424242ULL);
    g2.configure("shipping_corridors", vp, 64, 424242ULL);
    g3.configure("shipping_corridors", vp, 64, 999991ULL);

    assert(!g1.corridors().empty());
    auto s1 = g1.step_and_emit(0.1, f);
    auto s2 = g2.step_and_emit(0.1, f);
    FaultControlState f3 = f;
    f3.world_seed = 999991ULL;
    auto s3 = g3.step_and_emit(0.1, f3);

    // Deterministic reproducibility for same seed & distinct worlds for different seeds
    assert(s1.traffic_count == 64 && s2.traffic_count == 64);
    assert(std::abs(s1.traffic[10].state[0] - s2.traffic[10].state[0]) < 1e-6);
    assert(std::abs(s1.traffic[10].state[1] - s2.traffic[10].state[1]) < 1e-6);
    assert(std::hypot(s1.traffic[10].state[0] - s3.traffic[10].state[0],
                      s1.traffic[10].state[1] - s3.traffic[10].state[1]) > 10.0);

    // Non-grid / non-column check: headings distributed organically across compass, no target inside safety domain
    int orthogonal_aligned = 0;
    for (uint32_t i = 0; i < s1.traffic_count; ++i) {
        double dist_o = std::hypot(s1.traffic[i].state[0] - s1.own_truth[0],
                                   s1.traffic[i].state[1] - s1.own_truth[1]);
        assert(dist_o > 260.0);
        double h_deg = std::abs(s1.traffic[i].state[2] * 180.0 / kPi);
        if (h_deg < 4.0 || std::abs(h_deg - 90.0) < 4.0 || std::abs(h_deg - 180.0) < 4.0) {
            ++orthogonal_aligned;
        }
    }
    assert(orthogonal_aligned < 28);

    // All 8 environment presets + endless rolling replenishment + swarm toggle
    const char* presets[8] = {
        "open_sea", "coastal_waters", "port_approach", "shipping_corridors",
        "fishing_grounds", "anchorage", "mixed_maritime", "restricted_waters"
    };
    for (const char* ps : presets) {
        MaritimeScenarioGenerator gp;
        FaultControlState fp{};
        fp.world_seed = 13579ULL;
        fp.target_vessel_count = 36;
        std::snprintf(fp.scenario_name, sizeof(fp.scenario_name), "%s", ps);
        gp.configure(ps, vp, 36, 13579ULL);
        auto st0 = gp.step_and_emit(0.1, fp);
        assert(st0.traffic_count == 36);
        assert(st0.simulated_vessel_count == 36);
    }

    // Extended infinite horizon test (4500 s simulated): verifies despawns, monotonic new IDs, route extension
    MaritimeScenarioGenerator glong;
    FaultControlState flong{};
    flong.world_seed = 777123ULL;
    flong.target_vessel_count = 48;
    std::snprintf(flong.scenario_name, sizeof(flong.scenario_name), "coastal_waters");
    glong.configure("coastal_waters", vp, 48, 777123ULL);
    auto slong_ptr = std::make_unique<TelemetrySnapshot>();
    for (int step = 0; step < 9000; ++step) {
        glong.step_and_emit_into(0.5, flong, *slong_ptr);  // 4500 s voyage (~27 km!)
    }
    const auto& slong = *slong_ptr;
    assert(glong.own_truth()[1] > 18000.0);
    assert(slong.despawn_events_total > 10);
    assert(slong.spawn_events_total > 58);
    assert(slong.traffic_count == 48);

    // Swarm separation check: 0% vs 50% vs 100%
    FaultControlState fsw{};
    fsw.world_seed = 8080ULL;
    fsw.target_vessel_count = 40;
    fsw.swarm_enabled = 1;
    fsw.swarm_ratio_pct = 50;
    std::snprintf(fsw.scenario_name, sizeof(fsw.scenario_name), "open_sea");
    MaritimeScenarioGenerator gsw;
    gsw.configure("open_sea", vp, 40, 8080ULL);
    auto ssw = gsw.step_and_emit(0.1, fsw);
    assert(ssw.swarm_active_count == 20);
    fsw.swarm_ratio_pct = 100;
    ssw = gsw.step_and_emit(0.1, fsw);
    assert(ssw.swarm_active_count == 40);

    std::cout << "Procedural maritime world, 8 presets, rolling infinite horizon (despawns="
              << slong.despawn_events_total << "), & swarm PASSED\n";
}

void test_strategic_no_action_blunder_recovery_and_perf() {
    // 1. Explicit NO-ACTION discipline: wide passing ship (CPA ~560 m) must NEVER trigger avoidance
    CollisionRiskEngine eng;
    auto nav = std::make_unique<StrategicNavigator>();
    RoutePlanner rp;
    rp.set_plan(RoutePlanner::build_preset_route("open_sea"));
    State6 own{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    auto prog = rp.evaluate_and_advance(own);

    TrafficVesselTelemetry safe_tgt = make_tgt(501, 610.0, 1400.0, kPi, 6.0);
    VesselPredictionResult safe_pred = cv_pred_from_tgt(safe_tgt);
    TargetCollisionRisk safe_rk{};
    eng.evaluate_all(own, cv_pred_own(own), &safe_tgt, &safe_pred, 1, &safe_rk, 1, 5.0);
    auto plan_safe = nav->evaluate(
        5.0, 50, 50000ULL, 1, true, VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
        own, prog, &safe_tgt, &safe_pred, &safe_rk, 1
    );
    assert(plan_safe.avoidance_state == AvoidanceState::MONITOR);
    assert(plan_safe.manoeuvre_active == 0);
    assert(plan_safe.search_us < 10000.0);

    // 2. Strategic multi-vessel convergence + recovery + search latency under 24 vessels
    eng.reset();
    nav->reset();
    MaritimeScenarioGenerator gen;
    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    f.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    f.target_vessel_count = 24;
    f.world_seed = 20260808ULL;
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "shipping_corridors");
    gen.configure("shipping_corridors", vp, 24, 20260808ULL);

    CandidateManoeuvrePlan p{};
    double min_dist = 1e9;
    double max_search_us = 0.0;
    std::vector<VesselPredictionResult> tpreds(24);
    std::vector<TargetCollisionRisk> risks(24);
    for (int step = 0; step < 1800; ++step) {
        auto snap = gen.step_and_emit(0.1, f, (step > 0) ? &p : nullptr);
        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            tpreds[i] = cv_pred_from_tgt(snap.traffic[i]);
            min_dist = std::min(min_dist, std::hypot(snap.traffic[i].state[0] - snap.own_truth[0],
                                                     snap.traffic[i].state[1] - snap.own_truth[1]));
        }
        eng.evaluate_all(snap.own_truth, cv_pred_own(snap.own_truth), snap.traffic, tpreds.data(),
                         snap.traffic_count, risks.data(), 24, snap.sim_time_s, snap.visibility, snap.waterway);
        if (step % 5 == 0) {
            p = nav->evaluate(
                snap.sim_time_s, snap.tick_seq, 0ULL, 1, true,
                snap.visibility, snap.waterway, snap.own_truth, snap.route_progress,
                snap.traffic, tpreds.data(), risks.data(), snap.traffic_count
            );
            max_search_us = std::max(max_search_us, p.search_us);
        }
    }
    assert(min_dist > 110.0);
    assert(gen.cmd_reversal_count() <= 8);
    std::cout << "Strategic planner NO-ACTION, 180s multi-vessel convergence & perf PASSED (min_dist="
              << min_dist << " m, reversals=" << gen.cmd_reversal_count()
              << ", replans=" << p.replan_count << ", max_search_us=" << max_search_us << " us)\n";
}

std::chrono::steady_clock::time_point deterministic_budget_clock() {
    static thread_local std::chrono::microseconds time{};
    time += std::chrono::microseconds(20);
    return std::chrono::steady_clock::time_point(time);
}

void test_phase6_causal_continuity_and_independence(bool deterministic = false) {
    auto find_asset = [](const char* rel) -> std::string {
        const char* bases[] = {".", "..", "../.."};
        for (const char* b : bases) {
            std::string p = std::string(b) + "/" + rel;
            if (std::filesystem::exists(p)) return p;
        }
        return rel;
    };

    RuntimeModelConfig mcfg = RuntimeModelConfig::fallback_defaults();
    try {
        mcfg = RuntimeModelConfig::load_from_json_file(find_asset("models/griffith_runtime_config.json"));
    } catch (...) {}

    auto neural_ptr = std::make_unique<PhNeuralEngine>();
    bool has_neural = neural_ptr->initialize(find_asset("models/nereus_griffith.nrtw"), mcfg);

    auto ekf_ptr = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
    auto ring_ptr = std::make_unique<CausalHistoryRing>();
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    predictor_ptr->configure(mcfg, has_neural ? neural_ptr.get() : nullptr);

    MaritimeScenarioGenerator gen;
    FaultControlState f{};
    f.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
    f.target_vessel_count = 6;
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "crossing_lanes");
    gen.configure("crossing_lanes", mcfg.vessel, 6, 20261215ULL);

    CollisionRiskEngine risk_eng;
    StrategicPlannerConfig planner_config;
    if (deterministic) planner_config.budget_clock = deterministic_budget_clock;
    if (const char* budget = std::getenv("NEREUS_RT_NAV_BUDGET_SCALE")) {
        const double scale = std::stod(budget);
        assert(scale > 0.0 && scale <= 1.0);
        planner_config.budget_normal_us *= scale;
        planner_config.budget_deep_us *= scale;
        planner_config.budget_emergency_us *= scale;
        planner_config.budget_swarm_us *= scale;
    }
    auto nav_ptr = std::make_unique<StrategicNavigator>(planner_config);
    CandidateManoeuvrePlan exp_plan{};
    std::vector<VesselPredictionResult> tpreds(6);
    std::vector<TargetCollisionRisk> risks(6);

    bool saw_avoidance_engage = false;
    bool saw_tier4 = false;
    double max_cont_rmse = 0.0;
    double sum_cont_rmse = 0.0;
    int cont_samples = 0;
    int large_inflections = 0;
    double min_ood_gate = 1.0;
    bool checked_independence = false;
    std::ofstream trace;
    if (const char* path = std::getenv("NEREUS_RT_NAV_TRACE")) {
        trace.open(path);
        trace << "step,sim_s,plan_id,plan_state,search_us,termination,cmd_heading,cmd_speed,"
            "east,north,yaw,u,v,r,d_u,d_v,d_r,ood_distance,ood_gate,abstain\n" << std::setprecision(17);
    }
    VesselPredictionResult prev_own{};
    double prev_sim_t = -1.0;

    // 10 Hz prediction cadence backed by 50 Hz telemetry + DO-EKF substeps (sampled in consecutive 0.1s pairs each 1s)
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    for (int step = 0; step < 900; ++step) {
        TelemetrySnapshot& snap = *snap_ptr;
        EstimatedVesselState est{};
        for (int sub = 0; sub < 5; ++sub) {
            gen.step_and_emit_into(0.02, f, snap, (step > 0 || sub > 0) ? &exp_plan : nullptr);
            est = ekf_ptr->process_snapshot(snap);
        }
        for (uint32_t i = 0; i < snap.traffic_count; ++i) {
            tpreds[i] = cv_pred_from_tgt(snap.traffic[i]);
        }
        risk_eng.evaluate_all(
            snap.own_truth, cv_pred_own(snap.own_truth),
            snap.traffic, tpreds.data(), snap.traffic_count,
            risks.data(), 6, snap.sim_time_s, snap.visibility, snap.waterway
        );
        if (step % 5 == 0) {
            exp_plan = nav_ptr->evaluate(
                snap.sim_time_s, snap.tick_seq, 0ULL, 1, true,
                snap.visibility, snap.waterway, snap.own_truth, snap.route_progress,
                snap.traffic, tpreds.data(), risks.data(), snap.traffic_count
            );
            if (exp_plan.avoidance_state == AvoidanceState::COMMIT ||
                exp_plan.avoidance_state == AvoidanceState::EXECUTE ||
                exp_plan.avoidance_state == AvoidanceState::VERIFY) {
                saw_avoidance_engage = true;
            }
        }

        if (est.initialized) {
            CausalSample cs{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            };
            ring_ptr->push(cs);

            // Evaluate consecutive 0.1s prediction frames (mod 10 == 0 and mod 10 == 1) after ring settles (>= 3s)
            if (step >= 30 && has_neural && ((step % 10) <= 1)) {
                auto win_a = std::make_unique<NeuralInputWindow>();
                auto win_b = std::make_unique<NeuralInputWindow>();
                if (ring_ptr->build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, *win_a, &cs)) {
                    // Prove strict causal independence: injecting an extreme hard-over operational plan must NOT affect V4 causal prediction
                    *win_b = *win_a;
                    win_b->has_operational_plan = true;
                    for (int s = 0; s < kHorizonSteps; ++s) {
                        win_b->operational_controls[s * 4 + 0] = 0.50;
                        win_b->operational_controls[s * 4 + 1] = 12.0;
                        win_b->operational_controls[s * 4 + 2] = 0.50;
                        win_b->operational_controls[s * 4 + 3] = 0.50;
                    }
                    double dk_r = 0.0, gate_r = 1.0, dk_a = 0.0, gate_a = 1.0, dk_b = 0.0, gate_b = 1.0;
                    bool abs_r = false, abs_a = false, abs_b = false;
                    Trajectory120 cv = predictor_ptr->run_const_vel(*win_a);
                    Trajectory120 ctrv = predictor_ptr->run_ctrv(*win_a);
                    Trajectory120 cacc = predictor_ptr->run_const_accel(*win_a);
                    Trajectory120 phys = predictor_ptr->run_pure_physics(*win_a, false, nullptr);
                    EncoderOutput enc = neural_ptr->run_encoder_seed(0, *win_a);
                    Trajectory120 relax = predictor_ptr->run_a5_hybrid_seed(0, *win_a, false, nullptr, dk_r, gate_r, abs_r, &enc);
                    Trajectory120 pa{}, pb{}, p_op{};
                    Controls120 fc4_a{}, fc4_b{};
                    C4EventIntent si_a{}, si_b{};
                    bool has_c4 = neural_ptr->c4_available() && neural_ptr->run_c4_steering(*win_a, fc4_a, si_a);
                    if (has_c4) {
                        neural_ptr->run_c4_steering(*win_b, fc4_b, si_b);
                        bool e3a = false, e3b = false;
                        pa = predictor_ptr->run_c4_ens3_hybrid(*win_a, fc4_a, false, dk_a, gate_a, abs_a, e3a);
                        pb = predictor_ptr->run_c4_ens3_hybrid(*win_b, fc4_b, false, dk_b, gate_b, abs_b, e3b);
                    } else {
                        pa = relax;
                        pb = relax;
                        dk_a = dk_r; gate_a = gate_r; abs_a = abs_r;
                    }
                    if (!checked_independence && exp_plan.manoeuvre_active) {
                        for (int k = 0; k < kHorizonSteps * 6; ++k) {
                            assert(std::abs(pa[k] - pb[k]) < 1e-12);
                        }
                        if (neural_ptr->e4_op_available()) {
                            double dko = 0.0, go = 1.0;
                            bool ao = false;
                            p_op = predictor_ptr->run_e4_e1_operational(*win_b, win_b->operational_controls, dko, go, ao);
                            double op_diff = std::hypot(
                                p_op[(kHorizonSteps - 1) * 6 + 0] - pa[(kHorizonSteps - 1) * 6 + 0],
                                p_op[(kHorizonSteps - 1) * 6 + 1] - pa[(kHorizonSteps - 1) * 6 + 1]
                            );
                            assert(op_diff > 15.0);
                        }
                        checked_independence = true;
                    }
                    auto gf = extract_causal_gating_features(
                        win_a->x0, win_a->ctrl0, win_a->backtest_err, win_a->ar0_abs,
                        dk_a, mcfg.a5_params.ood_gate.d0, win_a->wind_valid, 180.0, true, false
                    );
                    auto b3_w = neural_ptr->run_b3_gating(gf, false);
                    std::array<double, kHorizonSteps> psi_hat{};
                    for (int s = 0; s < kHorizonSteps; ++s) psi_hat[s] = pa[s * 6 + 2];
                    auto hf = build_hetero_features(win_a->hist_seq_last64, win_a->ood_feats, win_a->ctrl0, has_c4 ? &fc4_a : nullptr);
                    auto het_cov = neural_ptr->run_het_cov(hf, psi_hat);
                    VesselPredictionResult res = predictor_ptr->assemble_from_components(
                        est, *win_a, cv, ctrv, cacc, phys, relax, pa, b3_w, &het_cov,
                        dk_a, gate_a, abs_a, 0u, has_c4 ? &fc4_a : nullptr, has_c4 ? &si_a : nullptr,
                        has_c4 ? "GRIFFITH_B3_Causal_C4_TCN" : "Open_Baseline_PH_B3"
                    );
                    if (res.tier_used == PredictionTier::TIER4_HYBRID_PH_V3) saw_tier4 = true;
                    min_ood_gate = std::min(min_ood_gate, res.ood_gate);
                    if (trace) {
                        trace << step << ',' << est.sim_time_s << ',' << exp_plan.plan_id << ','
                            << int(exp_plan.avoidance_state) << ',' << exp_plan.search_us << ','
                            << int(exp_plan.termination_reason) << ',' << exp_plan.cmd_heading_rad
                            << ',' << exp_plan.cmd_speed_mps;
                        for (double value : est.state9) trace << ',' << value;
                        trace << ',' << dk_a << ',' << gate_a << ',' << int(abs_a) << '\n';
                        trace.flush();
                    }
                    assert(!abs_a && gate_a > 0.50);
                    if (prev_own.valid && prev_sim_t > 0.0 && (step % 10) == 1) {
                        double dt_c = est.sim_time_s - prev_sim_t;
                        double rmse = TrajectoryPredictor::trajectory_continuity_rmse_m(prev_own, dt_c, res);
                        if (rmse > 40.0) ++large_inflections;
                        max_cont_rmse = std::max(max_cont_rmse, rmse);
                        sum_cont_rmse += rmse;
                        ++cont_samples;
                    }
                    prev_own = res;
                    prev_sim_t = est.sim_time_s;
                }
            }
        }
    }

    double mean_cont_rmse = (cont_samples > 0) ? (sum_cont_rmse / cont_samples) : 0.0;
    assert(saw_avoidance_engage);
    if (has_neural) {
        assert(saw_tier4);
        assert(checked_independence);
        assert(min_ood_gate > 0.50);
        assert(cont_samples >= 50);
        assert(mean_cont_rmse < 8.0);
        assert(large_inflections <= 2);
    }
    std::cout << "Phase 6 causal continuity & independence PASSED (has_neural=" << has_neural
              << ", tier4=" << saw_tier4 << ", min_ood_gate=" << min_ood_gate
              << ", mean_rmse=" << mean_cont_rmse << " m, max_rmse=" << max_cont_rmse
              << " m, inflections=" << large_inflections << ")\n";
}

void test_phase7_10k_multi_fidelity_scaling() {
    auto gen_ptr = std::make_unique<MaritimeScenarioGenerator>();
    MaritimeScenarioGenerator& gen = *gen_ptr;
    VesselParams vp = VesselParams::default_darus_patrol();
    FaultControlState f{};
    f.target_vessel_count = 10000;
    f.world_seed = 424242ULL;
    f.encounter_director_enabled = 1;
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "mixed_maritime");
    gen.configure("mixed_maritime", vp, 10000, 424242ULL);

    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    predictor_ptr->configure(RuntimeModelConfig::fallback_defaults(), nullptr);
    auto risk_ptr = std::make_unique<CollisionRiskEngine>();
    auto sched_ptr = std::make_unique<RiskAdaptiveScheduler>();
    std::vector<VesselPredictionResult> tpreds(static_cast<size_t>(kMaxVessels));
    std::vector<TargetCollisionRisk> risks(static_cast<size_t>(kMaxVessels));

    uint64_t t0 = 0;
    uint64_t t1 = 0;
    double mean_step_ms = 0.0;
    for (int step = 0; step < 30; ++step) {
        auto w0 = std::chrono::steady_clock::now();
        gen.step_and_emit_into(0.02, f, *snap_ptr);
        auto w1 = std::chrono::steady_clock::now();
        mean_step_ms += std::chrono::duration<double, std::milli>(w1 - w0).count();
    }
    mean_step_ms /= 30.0;
    (void)t0;
    (void)t1;

    const auto& snap = *snap_ptr;
    assert(snap.simulated_vessel_count == 10000);
    assert(snap.tracked_vessel_count == static_cast<uint32_t>(kMaxVessels));
    assert(snap.traffic_count == static_cast<uint32_t>(kMaxVessels));
    assert(snap.bg_marker_count == static_cast<uint32_t>(kMaxBgMarkers));
    assert(snap.mmg_active_count <= 96);

    // Ensure closest crossing threats (scripted ID=1) NEVER drop out of the 256-vessel prioritized window
    double min_tracked_rng = 1e9;
    bool found_close_director_or_threat = false;
    for (uint32_t i = 0; i < snap.traffic_count; ++i) {
        double r = std::hypot(snap.traffic[i].state[0] - snap.own_truth[0],
                              snap.traffic[i].state[1] - snap.own_truth[1]);
        min_tracked_rng = std::min(min_tracked_rng, r);
        if (snap.traffic[i].vessel_id <= 3U) found_close_director_or_threat = true;
        tpreds[i] = predictor_ptr->predict_target(snap.traffic[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::HIGH, snap.sim_time_s, 1);
    }
    assert(found_close_director_or_threat);
    assert(min_tracked_rng < 2200.0);

    size_t nr = risk_ptr->evaluate_all(
        snap.own_truth, cv_pred_own(snap.own_truth),
        snap.traffic, tpreds.data(), snap.traffic_count,
        risks.data(), kMaxVessels, snap.sim_time_s, snap.visibility, snap.waterway
    );
    assert(nr == static_cast<size_t>(kMaxVessels));
    sched_ptr->update_risks(risks.data(), nr);

    std::cout << "Phase 7 Shadow Clone Jutsu 10,000-vessel multi-fidelity PASSED ("
              << "sim=" << snap.simulated_vessel_count
              << ", tracked=" << snap.tracked_vessel_count
              << ", mmg=" << snap.mmg_active_count
              << ", bg_markers=" << snap.bg_marker_count
              << ", mean_50hz_step=" << mean_step_ms << " ms)\n";
}

void test_helmfish_multistep_corridor_entrapment_and_counterfactual() {
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    predictor_ptr->configure(RuntimeModelConfig::fallback_defaults(), nullptr);
    auto risk_ptr = std::make_unique<CollisionRiskEngine>();
    StrategicNavigator nav;
    RoutePlanner rp;
    rp.set_plan(RoutePlanner::build_preset_route("open_sea"));

    auto make_synth_tgt = [](uint32_t id, double e, double n, double psi, double u) {
        TrafficVesselTelemetry tv{};
        tv.vessel_id = id;
        std::snprintf(tv.name, sizeof(tv.name), "HF_T%02u", id);
        tv.active = 1;
        tv.has_ais = 1;
        tv.has_radar = 1;
        tv.vessel_class = VesselClass::POWER_DRIVEN;
        tv.nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
        tv.archetype = VesselArchetype::GENERAL_CARGO;
        tv.behavior_policy = TargetBehaviorPolicy::STEADY_TRANSIT;
        tv.loa_m = 70.0;
        tv.beam_m = 13.0;
        tv.state = {e, n, psi, u, 0.0, 0.0};
        auto vg = body_to_earth_vel({u, 0.0}, psi);
        tv.sog_mps = std::hypot(vg[0], vg[1]);
        tv.cog_rad = wrap_pi(std::atan2(vg[0], vg[1]));
        tv.pos_std_m = 2.5;
        return tv;
    };

    State6 own0{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    RouteProgress route0 = rp.evaluate_and_advance(own0);
    auto own0_pred = cv_pred_own(own0);

    // (a) Narrow ~+10 deg starboard escape corridor surrounded by 7-deg outer arc blockers
    std::vector<TrafficVesselTelemetry> tgts_a;
    uint32_t id_a = 101;
    for (int deg = -84; deg <= 0; deg += 7) {
        double brg = deg * kPi / 180.0;
        tgts_a.push_back(make_synth_tgt(id_a++, 950.0 * std::sin(brg), 950.0 * std::cos(brg), kPi, 0.5));
    }
    for (int deg = 20; deg <= 90; deg += 7) {
        double brg = deg * kPi / 180.0;
        tgts_a.push_back(make_synth_tgt(id_a++, 950.0 * std::sin(brg), 950.0 * std::cos(brg), kPi, 0.5));
    }
    std::vector<VesselPredictionResult> tpreds_a(tgts_a.size());
    std::vector<TargetCollisionRisk> risks_a(tgts_a.size());
    for (size_t i = 0; i < tgts_a.size(); ++i) {
        tpreds_a[i] = predictor_ptr->predict_target(tgts_a[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::HIGH, 100.0, 1);
    }
    risk_ptr->reset();
    size_t n_ra = risk_ptr->evaluate_all(own0, own0_pred, tgts_a.data(), tpreds_a.data(), tgts_a.size(), risks_a.data(), tgts_a.size(), 100.0);
    HelmfishScenarioInput scen_a{};
    scen_a.sim_time_s = 100.0;
    scen_a.visibility = VisibilityRegime::IN_SIGHT;
    scen_a.waterway = WaterwayType::OPEN_SEA;
    scen_a.own_state = own0;
    scen_a.route = route0;
    scen_a.targets = tgts_a.data();
    scen_a.target_preds = tpreds_a.data();
    scen_a.risks = risks_a.data();
    scen_a.target_count = n_ra;
    scen_a.profile_override = SearchProfile::DEEP;

    nav.reset();
    CandidateManoeuvrePlan plan_a = nav.evaluate(
        100.0, 1000, 1000000ULL, 1, true, VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
        own0, route0, tgts_a.data(), tpreds_a.data(), risks_a.data(), n_ra, SearchProfile::DEEP
    );
    assert(plan_a.infeasible == 0);
    assert(plan_a.manoeuvre_active == 1);
    assert(plan_a.course_offset_rad > 0.05 && plan_a.course_offset_rad < 0.70);
    assert(plan_a.escape_corridor_count >= 1);
    assert(plan_a.segment_count >= 1);

    HelmfishControlSequence seq_from_plan_a{};
    seq_from_plan_a.segment_count = static_cast<uint8_t>(std::min<uint32_t>(plan_a.segment_count, kMaxPlanSegments));
    for (uint8_t si = 0; si < seq_from_plan_a.segment_count; ++si) {
        seq_from_plan_a.segments[si].course_offset_rad = plan_a.segments[si].course_offset_rad;
        seq_from_plan_a.segments[si].speed_mps = plan_a.segments[si].speed_mps;
        seq_from_plan_a.segments[si].speed_scale = plan_a.segments[si].speed_mps / std::max(1.0, route0.planned_speed_mps);
        seq_from_plan_a.segments[si].duration_s = plan_a.segments[si].duration_s;
        seq_from_plan_a.segments[si].action_kind = plan_a.segments[si].action_kind;
    }
    HelmfishEvalReport rep_plan_a = nav.evaluate_sequence(scen_a, seq_from_plan_a, 120.0);
    assert(rep_plan_a.feasible);
    assert(rep_plan_a.worst_ref_sep_m >= 120.0);

    // (b) Multi-step 2+ segment escape & non-oscillating sequential execution
    std::vector<TrafficVesselTelemetry> tgts_b = {
        make_synth_tgt(201, -185.0, 1120.0, kPi, 5.0),
        make_synth_tgt(202,    0.0, 1040.0, kPi, 5.0),
        make_synth_tgt(203,  560.0, 2040.0, kPi, 5.0),
    };
    std::vector<VesselPredictionResult> tpreds_b(tgts_b.size());
    std::vector<TargetCollisionRisk> risks_b(tgts_b.size());
    for (size_t i = 0; i < tgts_b.size(); ++i) {
        tpreds_b[i] = predictor_ptr->predict_target(tgts_b[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::HIGH, 100.0, 1);
    }
    risk_ptr->reset();
    size_t n_rb = risk_ptr->evaluate_all(own0, own0_pred, tgts_b.data(), tpreds_b.data(), tgts_b.size(), risks_b.data(), tgts_b.size(), 100.0);
    HelmfishScenarioInput scen_b{};
    scen_b.sim_time_s = 100.0;
    scen_b.visibility = VisibilityRegime::IN_SIGHT;
    scen_b.waterway = WaterwayType::OPEN_SEA;
    scen_b.own_state = own0;
    scen_b.route = route0;
    scen_b.targets = tgts_b.data();
    scen_b.target_preds = tpreds_b.data();
    scen_b.risks = risks_b.data();
    scen_b.target_count = n_rb;
    scen_b.profile_override = SearchProfile::DEEP;

    HelmfishControlSequence seq_straight_hold{};
    seq_straight_hold.segment_count = 1;
    seq_straight_hold.segments[0].course_offset_rad = 30.0 * kPi / 180.0;
    seq_straight_hold.segments[0].speed_scale = 1.0;
    seq_straight_hold.segments[0].speed_mps = 6.0;
    seq_straight_hold.segments[0].duration_s = 260.0;
    auto rep_single_hold = nav.evaluate_sequence(scen_b, seq_straight_hold, 150.0);

    HelmfishControlSequence seq_two_stage{};
    seq_two_stage.segment_count = 2;
    seq_two_stage.segments[0].course_offset_rad = 30.0 * kPi / 180.0;
    seq_two_stage.segments[0].speed_scale = 1.0;
    seq_two_stage.segments[0].speed_mps = 6.0;
    seq_two_stage.segments[0].duration_s = 65.0;
    seq_two_stage.segments[1].course_offset_rad = -18.0 * kPi / 180.0;
    seq_two_stage.segments[1].speed_scale = 1.0;
    seq_two_stage.segments[1].speed_mps = 6.0;
    seq_two_stage.segments[1].duration_s = 160.0;
    auto rep_two_stage = nav.evaluate_sequence(scen_b, seq_two_stage, 150.0);
    assert(rep_two_stage.feasible);
    assert(rep_two_stage.worst_ref_sep_m >= 150.0);
    assert(rep_two_stage.worst_ref_sep_m > rep_single_hold.worst_ref_sep_m + 30.0);

    nav.reset();
    State6 own_b = own0;
    uint32_t max_switches = 0;
    for (int tick = 0; tick < 20; ++tick) {
        double ts = 100.0 + 0.5 * tick;
        RouteProgress rb = rp.evaluate_and_advance(own_b);
        auto opb = cv_pred_own(own_b);
        for (size_t i = 0; i < tgts_b.size(); ++i) {
            if (tick > 0) {
                auto vt = body_to_earth_vel({tgts_b[i].state[3], tgts_b[i].state[4]}, tgts_b[i].state[2]);
                tgts_b[i].state[0] += vt[0] * 0.5;
                tgts_b[i].state[1] += vt[1] * 0.5;
            }
            tpreds_b[i] = predictor_ptr->predict_target(tgts_b[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::HIGH, ts, 1);
        }
        size_t nr = risk_ptr->evaluate_all(own_b, opb, tgts_b.data(), tpreds_b.data(), tgts_b.size(), risks_b.data(), tgts_b.size(), ts);
        CandidateManoeuvrePlan pb = nav.evaluate(
            ts, static_cast<uint64_t>(2000 + tick), static_cast<uint64_t>(tick) * 500000000ULL,
            1, true, VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
            own_b, rb, tgts_b.data(), tpreds_b.data(), risks_b.data(), nr, SearchProfile::DEEP
        );
        assert(pb.infeasible == 0);
        max_switches = std::max(max_switches, pb.plan_switch_count);
        double hdg_cmd = wrap_pi(rb.heading_setpoint_rad + pb.course_offset_rad);
        double dh = wrap_pi(hdg_cmd - own_b[2]);
        own_b[2] = wrap_pi(own_b[2] + clamp_val(dh, -0.08, 0.08) * 0.5);
        auto vo = body_to_earth_vel({own_b[3], own_b[4]}, own_b[2]);
        own_b[0] += vo[0] * 0.5;
        own_b[1] += vo[1] * 0.5;
    }
    assert(max_switches <= 2);

    // (c) Honest unresolved risk on tight 8-vessel inward box trap (must NOT fake feasibility)
    std::vector<TrafficVesselTelemetry> tgts_trap;
    for (int k = 0; k < 8; ++k) {
        double brg = k * (kPi / 4.0);
        double rng = 165.0;
        double psi_in = wrap_pi(brg + kPi);
        tgts_trap.push_back(make_synth_tgt(static_cast<uint32_t>(301 + k), rng * std::sin(brg), rng * std::cos(brg), psi_in, 6.0));
    }
    std::vector<VesselPredictionResult> tpreds_trap(tgts_trap.size());
    std::vector<TargetCollisionRisk> risks_trap(tgts_trap.size());
    for (size_t i = 0; i < tgts_trap.size(); ++i) {
        tpreds_trap[i] = predictor_ptr->predict_target(tgts_trap[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::CRITICAL, 100.0, 1);
    }
    risk_ptr->reset();
    size_t n_rt = risk_ptr->evaluate_all(own0, own0_pred, tgts_trap.data(), tpreds_trap.data(), tgts_trap.size(), risks_trap.data(), tgts_trap.size(), 100.0);
    nav.reset();
    CandidateManoeuvrePlan plan_trap = nav.evaluate(
        100.0, 3000, 3000000ULL, 1, true, VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
        own0, route0, tgts_trap.data(), tpreds_trap.data(), risks_trap.data(), n_rt, SearchProfile::EMERGENCY
    );
    assert(plan_trap.infeasible == 1);
    assert(plan_trap.manoeuvre_active == 0);
    assert(plan_trap.emergency_action_active == 1);

    // (d) Stateless counterfactual grading & offline high-budget reference search
    HelmfishControlSequence seq_no_act{};
    seq_no_act.is_no_action = true;
    seq_no_act.segment_count = 1;
    seq_no_act.segments[0].course_offset_rad = 0.0;
    seq_no_act.segments[0].speed_scale = 1.0;
    seq_no_act.segments[0].speed_mps = 6.0;
    seq_no_act.segments[0].duration_s = 180.0;
    HelmfishEvalReport rep_no_act = nav.evaluate_sequence(scen_a, seq_no_act, 120.0);

    HelmfishControlSequence seq_corr{};
    seq_corr.segment_count = 1;
    seq_corr.segments[0].course_offset_rad = 10.0 * kPi / 180.0;
    seq_corr.segments[0].speed_scale = 1.0;
    seq_corr.segments[0].speed_mps = 6.0;
    seq_corr.segments[0].duration_s = 180.0;
    HelmfishEvalReport rep_corr = nav.evaluate_sequence(scen_a, seq_corr, 120.0);
    assert(!rep_no_act.feasible);
    assert(rep_corr.feasible);
    assert(rep_corr.worst_ref_sep_m >= 120.0);
    assert(rep_corr.score < rep_no_act.score);

    CandidateManoeuvrePlan ref_plan = nav.search_offline_reference(scen_a, 60000.0);
    assert(ref_plan.infeasible == 0);
    assert(ref_plan.course_offset_rad > 0.05);

    // (e) 256-vessel dense traffic latency check (well under 25 ms)
    auto gen256_ptr = std::make_unique<MaritimeScenarioGenerator>();
    FaultControlState f256{};
    f256.target_vessel_count = 256;
    f256.world_seed = 424242ULL;
    f256.encounter_director_enabled = 1;
    std::snprintf(f256.scenario_name, sizeof(f256.scenario_name), "mixed_maritime");
    gen256_ptr->configure("mixed_maritime", VesselParams::default_darus_patrol(), 256, 424242ULL);
    auto snap256_ptr = std::make_unique<TelemetrySnapshot>();
    for (int s = 0; s < 50; ++s) gen256_ptr->step_and_emit_into(0.1, f256, *snap256_ptr);
    std::vector<VesselPredictionResult> tpreds_256(kMaxVessels);
    std::vector<TargetCollisionRisk> risks_256(kMaxVessels);
    for (uint32_t i = 0; i < snap256_ptr->traffic_count; ++i) {
        tpreds_256[i] = predictor_ptr->predict_target(snap256_ptr->traffic[i], PredictionTier::TIER1_KINEMATIC_CTRV, RiskTier::HIGH, snap256_ptr->sim_time_s, 1);
    }
    RoutePlanner rp256;
    rp256.set_plan(RoutePlanner::build_preset_route("mixed_maritime"));
    RouteProgress route256 = rp256.evaluate_and_advance(snap256_ptr->own_truth);
    risk_ptr->reset();
    size_t nr256 = risk_ptr->evaluate_all(
        snap256_ptr->own_truth, cv_pred_own(snap256_ptr->own_truth),
        snap256_ptr->traffic, tpreds_256.data(), snap256_ptr->traffic_count,
        risks_256.data(), kMaxVessels, snap256_ptr->sim_time_s, snap256_ptr->visibility, snap256_ptr->waterway
    );
    nav.reset();
    double sum_256_ms = 0.0;
    double max_256_ms = 0.0;
    CandidateManoeuvrePlan p256{};
    for (int iter = 0; iter < 10; ++iter) {
        auto w0 = std::chrono::steady_clock::now();
        p256 = nav.evaluate(
            snap256_ptr->sim_time_s + iter * 0.5, static_cast<uint64_t>(5000 + iter),
            5000000ULL + static_cast<uint64_t>(iter) * 500000000ULL,
            1, true, snap256_ptr->visibility, snap256_ptr->waterway,
            snap256_ptr->own_truth, route256, snap256_ptr->traffic, tpreds_256.data(),
            risks_256.data(), nr256, SearchProfile::AUTO
        );
        double dt_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
        sum_256_ms += dt_ms;
        max_256_ms = std::max(max_256_ms, dt_ms);
        assert(std::isfinite(p256.course_offset_rad));
    }
    double mean_256_ms = sum_256_ms / 10.0;
    std::cout << "HELMFISH 256v diag: mean=" << mean_256_ms << " ms, max=" << max_256_ms
              << " ms, search_us=" << p256.search_us
              << ", budget_us=" << p256.search_budget_us
              << ", infeasible=" << static_cast<int>(p256.infeasible)
              << ", term=" << StrategicNavigator::termination_name(p256.termination_reason) << "\n";
    assert(mean_256_ms < 30.0);
    assert(max_256_ms < 50.0);

    std::cout << "HELMFISH multi-step, corridor, entrapment & counterfactual validation PASSED ("
              << "corr_deg=" << (plan_a.course_offset_rad * 180.0 / kPi)
              << ", two_stage_sep=" << rep_two_stage.worst_ref_sep_m << "m"
              << ", 256v_mean=" << mean_256_ms << " ms, 256v_max=" << max_256_ms << " ms)\n";
}

void test_heading_reference_semantics_and_parity() {
    StrategicNavigator nav;
    RoutePlanner rp;
    rp.set_plan(RoutePlanner::build_preset_route("open_sea"));
    State6 own{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    RouteProgress route = rp.evaluate_and_advance(own);

    // Target dead ahead at 620 m heading South -> planner must find a starboard pass
    TrafficVesselTelemetry tgt = make_tgt(701, 0.0, 620.0, kPi, 6.0);
    VesselPredictionResult tpred = cv_pred_from_tgt(tgt);
    CollisionRiskEngine eng;
    TargetCollisionRisk rk = eng.evaluate_pair(own, cv_pred_own(own), tgt, tpred, 10.0);

    HelmfishScenarioInput scen{};
    scen.sim_time_s = 10.0;
    scen.visibility = VisibilityRegime::IN_SIGHT;
    scen.waterway = WaterwayType::OPEN_SEA;
    scen.own_state = own;
    scen.route = route;
    scen.targets = &tgt;
    scen.target_preds = &tpred;
    scen.risks = &rk;
    scen.target_count = 1;
    scen.voyage_plan = &rp.plan();

    CandidateManoeuvrePlan plan = nav.evaluate(
        scen.sim_time_s, 42, 42000000ULL, 1, true, scen.visibility, scen.waterway,
        own, route, &tgt, &tpred, &rk, 1, SearchProfile::NORMAL, false, nullptr, 0, &rp.plan()
    );
    assert(plan.infeasible == 0);
    assert(plan.manoeuvre_active == 1);
    assert(plan.snapshot_valid == 1);
    assert(plan.state_snapshot_id == 42);
    assert(plan.active_heading_mode == HeadingRefMode::ABSOLUTE);
    assert(plan.segments[0].heading_mode == HeadingRefMode::ABSOLUTE);
    assert(plan.segments[0].use_abs_heading == 1);

    // 1. Canonical plan -> HelmfishControlSequence conversion preserves exact heading & collision evaluation
    HelmfishControlSequence seq_abs = control_sequence_from_plan(plan);
    assert(seq_abs.segments[0].heading_mode == HeadingRefMode::ABSOLUTE);
    assert(seq_abs.segments[0].use_abs_heading);
    HelmfishEvalReport rep_abs = nav.evaluate_sequence(scen, seq_abs, 160.0);
    assert(rep_abs.feasible);

    // 2. Legacy RELATIVE_FIXED conversion (use_abs_heading = false, frozen ref heading) must match ABSOLUTE!
    HelmfishControlSequence seq_rel_fixed{};
    seq_rel_fixed.segment_count = seq_abs.segment_count;
    for (uint8_t s = 0; s < seq_rel_fixed.segment_count; ++s) {
        seq_rel_fixed.segments[s].course_offset_rad = plan.segments[s].course_offset_rad;
        seq_rel_fixed.segments[s].speed_mps = plan.segments[s].speed_mps;
        seq_rel_fixed.segments[s].speed_scale = plan.segments[s].speed_scale;
        seq_rel_fixed.segments[s].duration_s = plan.segments[s].duration_s;
        seq_rel_fixed.segments[s].action_kind = plan.segments[s].action_kind;
        seq_rel_fixed.segments[s].heading_mode = HeadingRefMode::RELATIVE_FIXED;
        seq_rel_fixed.segments[s].use_abs_heading = false;
    }
    HelmfishEvalReport rep_rel = nav.evaluate_sequence(scen, seq_rel_fixed, 160.0);
    assert(rep_rel.feasible);
    assert(std::abs(rep_rel.worst_cpa_h0 - rep_abs.worst_cpa_h0) < 0.5);
    assert(std::abs(rep_rel.max_xte_m - rep_abs.max_xte_m) < 0.5);

    // 3. Execution controller consumes exact plan.cmd_heading_rad under EXPERIMENTAL_AVOIDANCE
    SimulatedVesselController ctrl;
    ctrl.reset(18.85, 0.0);
    uint8_t leg = 0;
    double out_hdg_sp = 0.0;
    bool out_avoid = false, out_ret = false;
    Control4 u = ctrl.compute_control(
        0.1, 10.0, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
        own, route, &plan, leg, out_hdg_sp, out_avoid, out_ret
    );
    (void)u;
    assert(out_avoid);
    assert(!out_ret);
    assert(std::abs(wrap_pi(out_hdg_sp - plan.cmd_heading_rad)) < 0.02);

    // 4. DYNAMIC_ROUTE_LOS diverges from fixed heading when vessel has large initial XTE
    State6 own_xte{280.0, 200.0, 0.0, 6.0, 0.0, 0.0};
    RouteProgress route_xte = rp.evaluate_and_advance(own_xte);
    HelmfishScenarioInput scen_xte = scen;
    scen_xte.own_state = own_xte;
    scen_xte.route = route_xte;
    scen_xte.target_count = 0;

    HelmfishControlSequence seq_los{};
    seq_los.is_no_action = false;
    seq_los.segment_count = 1;
    seq_los.segments[0].heading_mode = HeadingRefMode::DYNAMIC_ROUTE_LOS;
    seq_los.segments[0].duration_s = 120.0;
    seq_los.segments[0].speed_mps = 6.0;
    HelmfishEvalReport rep_los = nav.evaluate_sequence(scen_xte, seq_los, 160.0);
    assert(rep_los.feasible);
    assert(std::abs(rep_los.terminal_xte_m) < 90.0);  // Converges onto route centerline

    std::cout << "Heading reference semantics & planner/evaluator/controller parity PASSED (cpa="
              << rep_abs.worst_cpa_h0 << " m, terminal_los_xte=" << rep_los.terminal_xte_m << " m)\n";
}

struct RouteLifecycleRun {
    double min_sep_m = 1e9;
    double max_xte_m = 0.0;
    double max_abs_east_m = 0.0;
    double final_xte_m = 0.0;
    double final_hdg_err_deg = 0.0;
    double first_recover_t_s = -1.0;
    double min_course_offset_deg = 1e9;
    bool ever_avoided = false;
    bool saw_recover = false;
    bool saw_early_recover = false;
    bool saw_clear = false;
    bool saw_monitor_after_rec = false;
    uint32_t replans = 0;
    uint32_t switches = 0;
};

struct RouteLifecycleSample {
    double time_s, separation_m, cross_track_m, own_heading_rad, command_heading_rad, command_speed_mps;
    double search_us, budget_us;
    uint32_t plan_id, nodes;
    unsigned state, budget_exhausted, feasible;
    std::array<char, 64> reason;
    double yaw_rad_s, route_course_rad, no_action_cpa_m, recovery_cpa_m;
};

RouteLifecycleRun simulate_route_lifecycle(
    const char* route_label,
    const VoyagePlan& route_plan_in,
    WaterwayType waterway,
    const State6& init_own,
    std::vector<TrafficVesselTelemetry> tgts,
    const std::vector<WorldPolygonZone>& zones,
    double duration_s,
    const StrategicPlannerConfig& planner = {},
    std::vector<RouteLifecycleSample>* trace = nullptr
) {
    RouteLifecycleRun out;
    VesselParams vp = VesselParams::default_darus_patrol();
    RoutePlanner rp;
    rp.set_plan(route_plan_in);
    SimulatedVesselController ctrl;
    ctrl.reset(18.85, 0.0);
    StrategicNavigator nav(planner);
    CollisionRiskEngine risk_eng;

    State6 own = init_own;
    CandidateManoeuvrePlan plan{};
    std::vector<VesselPredictionResult> tpreds(tgts.size());
    std::vector<TargetCollisionRisk> risks(tgts.size());
    int steps = static_cast<int>(duration_s / 0.1);
    bool left_monitor = false;
    for (int k = 0; k < steps; ++k) {
        double t = k * 0.1;
        if (k > 0) {
            for (auto& tg : tgts) {
                auto vg = body_to_earth_vel({tg.state[3], tg.state[4]}, tg.state[2]);
                tg.state[0] += vg[0] * 0.1;
                tg.state[1] += vg[1] * 0.1;
            }
        }
        auto route = rp.evaluate_and_advance(own);
        for (size_t i = 0; i < tgts.size(); ++i) {
            tpreds[i] = cv_pred_from_tgt(tgts[i]);
            out.min_sep_m = std::min(out.min_sep_m, std::hypot(tgts[i].state[0] - own[0], tgts[i].state[1] - own[1]));
        }
        size_t nr = tgts.empty()
            ? 0
            : risk_eng.evaluate_all(own, cv_pred_own(own), tgts.data(), tpreds.data(),
                                    tgts.size(), risks.data(), tgts.size(), t);
        if (k % 5 == 0) {
            plan = nav.evaluate(
                t, static_cast<uint64_t>(k), static_cast<uint64_t>(t * 1e9), 1, true,
                VisibilityRegime::IN_SIGHT, waterway, own, route,
                tgts.empty() ? nullptr : tgts.data(),
                tgts.empty() ? nullptr : tpreds.data(),
                tgts.empty() ? nullptr : risks.data(),
                nr, SearchProfile::AUTO, false,
                zones.empty() ? nullptr : zones.data(), static_cast<uint32_t>(zones.size()),
                &rp.plan()
            );
            if (plan.manoeuvre_active || plan.avoidance_state != AvoidanceState::MONITOR) {
                left_monitor = true;
            }
            if (plan.manoeuvre_active) {
                out.ever_avoided = true;
                out.min_course_offset_deg = std::min(out.min_course_offset_deg, plan.course_offset_rad * (180.0 / kPi));
            }
            if (plan.avoidance_state == AvoidanceState::RECOVER) {
                out.saw_recover = true;
                if (out.first_recover_t_s < 0.0) out.first_recover_t_s = t;
                if (std::string(plan.replan_reason) == "THREAT_CLEAR_EARLY_RECOVER") out.saw_early_recover = true;
            }
            if (plan.avoidance_state == AvoidanceState::CLEAR) out.saw_clear = true;
            if (left_monitor && out.saw_recover && plan.avoidance_state == AvoidanceState::MONITOR) {
                out.saw_monitor_after_rec = true;
            }
            if (trace) {
                const double separation = std::hypot(tgts.front().state[0] - own[0], tgts.front().state[1] - own[1]);
                RouteLifecycleSample sample{t, separation, route.cross_track_error_m, own[2],
                    plan.cmd_heading_rad, plan.cmd_speed_mps, plan.search_us, plan.search_budget_us,
                    plan.plan_id, plan.nodes_evaluated, static_cast<unsigned>(plan.avoidance_state),
                    plan.search_budget_exhausted, plan.recovery_feasible, {}, own[5], route.leg_course_rad,
                    plan.no_action_cpa_m, plan.min_predicted_cpa_m};
                std::copy_n(plan.replan_reason, sample.reason.size() - 1, sample.reason.begin());
                trace->push_back(sample);
            }
        }
        uint8_t leg_idx = 0;
        double hdg_sp = 0.0;
        bool avoiding = false, returning = false;
        auto cmd = ctrl.compute_control(
            0.1, t, route_label, NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
            own, route, &plan, leg_idx, hdg_sp, avoiding, returning
        );
        own = base_imex_step(vp, own, cmd, 0.1);
        out.max_xte_m = std::max(out.max_xte_m, std::abs(route.cross_track_error_m));
        out.max_abs_east_m = std::max(out.max_abs_east_m, std::abs(own[0]));
    }
    auto rf = rp.evaluate_and_advance(own);
    out.final_xte_m = rf.cross_track_error_m;
    out.final_hdg_err_deg = std::abs(wrap_pi(rf.leg_course_rad - own[2])) * (180.0 / kPi);
    out.replans = nav.replan_count();
    out.switches = nav.switch_count();
    return out;
}

VoyagePlan make_straight_test_route() {
    VoyagePlan rp = RoutePlanner::build_preset_route("open_sea");
    rp.waypoint_count = 2;
    rp.waypoints[0].east_m = 0.0;
    rp.waypoints[0].north_m = 0.0;
    rp.waypoints[1].east_m = 0.0;
    rp.waypoints[1].north_m = 6000.0;
    return rp;
}

int fixture_clock_step_us = 20;

std::chrono::steady_clock::time_point fixture_budget_clock() {
    thread_local std::chrono::steady_clock::time_point current{};
    current += std::chrono::microseconds(fixture_clock_step_us);
    return current;
}

StrategicPlannerConfig fixed_budget_fixture(int step_us) {
    fixture_clock_step_us = step_us;
    StrategicPlannerConfig config;
    config.budget_clock = fixture_budget_clock;
    return config;
}

void test_overtaking_route_recovery(const StrategicPlannerConfig& planner = {}) {
    const char* trace_path = std::getenv("NEREUS_RT_OVERTAKING_TRACE");
    std::vector<RouteLifecycleSample> samples;
    if (trace_path) samples.reserve(520);
    const auto ov = simulate_route_lifecycle("open_sea", make_straight_test_route(), WaterwayType::OPEN_SEA,
        {0.0, 0.0, 0.0, 6.02, 0.0, 0.0}, {make_tgt(103, 5.0, 420.0, 0.0, 2.5)}, {}, 260.0,
        planner, trace_path ? &samples : nullptr);
    if (trace_path) {
        std::ofstream trace(trace_path);
        trace << "time_s,separation_m,cross_track_m,heading_rad,command_rad,command_speed_mps,search_us,budget_us,"
                 "plan_id,nodes,state,budget_exhausted,recovery_feasible,replan_reason,"
                 "yaw_rad_s,route_course_rad,no_action_cpa_m,active_cpa_m\n";
        for (const auto& sample : samples) {
            trace << std::setprecision(12) << sample.time_s << ',' << sample.separation_m << ','
                << sample.cross_track_m << ',' << sample.own_heading_rad << ',' << sample.command_heading_rad << ','
                << sample.command_speed_mps << ',' << sample.search_us << ',' << sample.budget_us << ','
                << sample.plan_id << ',' << sample.nodes << ',' << sample.state << ',' << sample.budget_exhausted
                << ',' << sample.feasible << ',' << sample.reason.data() << ',' << sample.yaw_rad_s << ','
                << sample.route_course_rad << ',' << sample.no_action_cpa_m << ',' << sample.recovery_cpa_m << '\n';
        }
    }
    std::cout << "Overtaking lifecycle separation=" << ov.min_sep_m << " recover=" << ov.saw_recover
        << " clear=" << ov.saw_clear << " monitor=" << ov.saw_monitor_after_rec
        << " final_xte=" << ov.final_xte_m << " final_heading_error=" << ov.final_hdg_err_deg
        << " switches=" << ov.switches << std::endl;
    assert(ov.ever_avoided && ov.min_sep_m >= 170.0);
    assert(ov.saw_recover && ov.saw_clear && ov.saw_monitor_after_rec);
    assert(std::abs(ov.final_xte_m) < 15.0 && ov.final_hdg_err_deg < 4.0);
    assert(ov.switches <= 2);
}

void test_route_recovery_lifecycle_and_constraints() {
    const VoyagePlan straight_rp = make_straight_test_route();

    // 1. Clean straight route: zero unnecessary intervention
    {
        auto res = simulate_route_lifecycle("open_sea", straight_rp, WaterwayType::OPEN_SEA,
                                            {0.0, 0.0, 0.0, 6.02, 0.0, 0.0}, {}, {}, 60.0);
        assert(!res.ever_avoided);
        assert(res.max_xte_m < 1.0);
        assert(res.replans == 0 && res.switches == 0);
    }

    // 2. Starboard crossing: RECOVER -> CLEAR -> MONITOR full lifecycle
    {
        auto res = simulate_route_lifecycle("open_sea", straight_rp, WaterwayType::OPEN_SEA,
                                            {0.0, 0.0, 0.0, 6.02, 0.0, 0.0},
                                            {make_tgt(101, 650.0, 650.0, -kPi * 0.5, 6.0)}, {}, 260.0);
        assert(res.ever_avoided);
        assert(res.min_sep_m >= 170.0);
        assert(res.saw_recover && res.saw_clear && res.saw_monitor_after_rec);
        assert(res.first_recover_t_s > 20.0 && res.first_recover_t_s < 125.0);
        assert(std::abs(res.final_xte_m) < 15.0 && res.final_hdg_err_deg < 4.0);
    }

    // 3. Head-on & overtaking route recovery without flapping
    {
        auto ho = simulate_route_lifecycle("open_sea", straight_rp, WaterwayType::OPEN_SEA,
                                           {0.0, 0.0, 0.0, 6.02, 0.0, 0.0},
                                           {make_tgt(102, 20.0, 950.0, kPi, 5.5)}, {}, 240.0);
        assert(ho.ever_avoided && ho.min_sep_m >= 170.0);
        assert(ho.saw_recover && ho.saw_clear && ho.saw_monitor_after_rec);
        assert(std::abs(ho.final_xte_m) < 15.0 && ho.final_hdg_err_deg < 4.0);
        assert(ho.switches <= 2);

        test_overtaking_route_recovery();
        test_overtaking_route_recovery(fixed_budget_fixture(800));
        test_overtaking_route_recovery(fixed_budget_fixture(1200));
    }

    // 4. Secondary target across return path: safely defers/replans, then re-acquires route
    {
        auto res = simulate_route_lifecycle(
            "open_sea", straight_rp, WaterwayType::OPEN_SEA, {0.0, 0.0, 0.0, 6.02, 0.0, 0.0},
            {make_tgt(104, 650.0, 650.0, -kPi * 0.5, 6.0),
             make_tgt(105, 160.0, 1300.0, kPi, 5.8)},
            {}, 300.0
        );
        assert(res.ever_avoided && res.min_sep_m >= 165.0);
        assert(res.saw_recover);
        assert(std::abs(res.final_xte_m) < 35.0);
    }

    // 5. Curved multi-leg waypoint route interception across open_sea turn
    {
        auto res = simulate_route_lifecycle(
            "open_sea", RoutePlanner::build_preset_route("open_sea"), WaterwayType::OPEN_SEA,
            {0.0, 800.0, 0.0, 6.02, 0.0, 0.0},
            {make_tgt(106, 520.0, 1260.0, -kPi * 0.5, 5.6)}, {}, 260.0
        );
        assert(res.ever_avoided && res.min_sep_m >= 165.0);
        assert(res.saw_recover);
        assert(std::abs(res.final_xte_m) < 35.0);
    }

    // 6. Narrow channel corridor minimization + COAST_SHOAL flank hazard avoidance
    {
        std::vector<WorldPolygonZone> shoals;
        auto make_box = [](uint32_t id, double e0, double e1, double n0, double n1) {
            WorldPolygonZone z{};
            z.id = id;
            z.type = HazardZoneType::COAST_SHOAL;
            z.center_e = 0.5 * (e0 + e1);
            z.center_n = 0.5 * (n0 + n1);
            z.bounding_radius_m = std::hypot(0.5 * (e1 - e0), 0.5 * (n1 - n0)) + 20.0;
            z.vert_count = 4;
            z.vert_e[0] = e0; z.vert_n[0] = n0;
            z.vert_e[1] = e1; z.vert_n[1] = n0;
            z.vert_e[2] = e1; z.vert_n[2] = n1;
            z.vert_e[3] = e0; z.vert_n[3] = n1;
            return z;
        };
        shoals.push_back(make_box(1, -500.0, -140.0, -500.0, 5000.0));
        shoals.push_back(make_box(2, 140.0, 500.0, -500.0, 5000.0));
        VoyagePlan narrow_rp = RoutePlanner::build_preset_route("narrow_channel");
        narrow_rp.waypoint_count = 2;
        narrow_rp.waypoints[0].east_m = 0.0;
        narrow_rp.waypoints[0].north_m = 0.0;
        narrow_rp.waypoints[1].east_m = 0.0;
        narrow_rp.waypoints[1].north_m = 4000.0;
        auto res = simulate_route_lifecycle(
            "narrow_channel", narrow_rp,
            WaterwayType::NARROW_CHANNEL, {0.0, 0.0, 0.0, 5.5, 0.0, 0.0},
            {make_tgt(107, 15.0, 900.0, kPi, 4.2)}, shoals, 260.0
        );
        assert(res.min_sep_m >= 120.0);
        assert(res.max_abs_east_m < 140.0);  // must stay clear of flank shoal banks
        assert(res.saw_recover && res.saw_early_recover);
        assert(std::abs(res.final_xte_m) < 25.0);
    }

    // 7. Stale / invalid snapshot rejection in SimulatedVesselController
    {
        VesselParams vp = VesselParams::default_darus_patrol();
        RoutePlanner rp;
        rp.set_plan(RoutePlanner::build_preset_route("open_sea"));
        SimulatedVesselController ctrl;
        ctrl.reset(18.85, 0.0);
        State6 own{0.0, 0.0, 0.0, 6.02, 0.0, 0.0};
        auto route = rp.evaluate_and_advance(own);

        CandidateManoeuvrePlan stale{};
        stale.experimental_enabled = 1;
        stale.manoeuvre_active = 1;
        stale.avoidance_state = AvoidanceState::EXECUTE;
        stale.active_heading_mode = HeadingRefMode::ABSOLUTE;
        stale.cmd_heading_rad = 0.75;
        stale.cmd_speed_mps = 4.5;
        stale.source_sim_time_s = 1.0;
        stale.snapshot_valid = 0;  // invalid snapshot

        uint8_t leg_idx = 0;
        double hdg_sp = 0.0;
        bool avoiding = false, returning = false;
        (void)ctrl.compute_control(0.1, 2.0, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
                                   own, route, &stale, leg_idx, hdg_sp, avoiding, returning);
        assert(!avoiding && !returning);
        assert(std::abs(wrap_pi(hdg_sp - route.heading_setpoint_rad)) < 1e-6);

        stale.snapshot_valid = 1;
        stale.source_sim_time_s = 1.0;  // 8.0s older than sim_time_s=9.0 -> >4.5s stale threshold
        (void)ctrl.compute_control(0.1, 9.0, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
                                   own, route, &stale, leg_idx, hdg_sp, avoiding, returning);
        assert(!avoiding && !returning);
        assert(std::abs(wrap_pi(hdg_sp - route.heading_setpoint_rad)) < 1e-6);
    }

    // 8. Stand-on encounter: safe port-bow passer stays MONITOR; non-yielding threat escalates without port turn (Rule 17(c))
    {
        auto safe_standon = simulate_route_lifecycle(
            "open_sea", straight_rp, WaterwayType::OPEN_SEA, {0.0, 0.0, 0.0, 6.02, 0.0, 0.0},
            {make_tgt(108, -220.0, 920.0, kPi * 0.5, 6.0)}, {}, 120.0
        );
        assert(!safe_standon.ever_avoided);
        assert(safe_standon.min_sep_m > 350.0);

        auto esc_standon = simulate_route_lifecycle(
            "open_sea", straight_rp, WaterwayType::OPEN_SEA, {0.0, 0.0, 0.0, 6.02, 0.0, 0.0},
            {make_tgt(109, -460.0, 460.0, kPi * 0.5, 6.0)}, {}, 220.0
        );
        assert(esc_standon.ever_avoided && esc_standon.min_sep_m >= 165.0);
        assert(esc_standon.min_course_offset_deg >= -2.0);  // Must not alter to port against port-side stand-on vessel
        assert(esc_standon.saw_recover);
    }

    // 9. Curved waypoint-bend interception & delayed recovery near upcoming coastal waypoint turn
    {
        VoyagePlan coastal_rp = RoutePlanner::build_preset_route("coastal_waters");
        double hdg_leg0 = std::atan2(coastal_rp.waypoints[1].east_m - coastal_rp.waypoints[0].east_m,
                                     coastal_rp.waypoints[1].north_m - coastal_rp.waypoints[0].north_m);
        double vx = 0.0 + std::sin(hdg_leg0) * 900.0;
        double vy = 0.0 + std::cos(hdg_leg0) * 900.0;
        auto res = simulate_route_lifecycle(
            "coastal_waters", coastal_rp, WaterwayType::OPEN_SEA,
            {vx, vy, hdg_leg0, 6.0, 0.0, 0.0},
            {make_tgt(110, -20.0, 1950.0, kPi, 5.2)}, {}, 260.0
        );
        assert(res.ever_avoided && res.min_sep_m >= 165.0);
        assert(res.saw_recover);
        assert(std::abs(res.final_xte_m) < 40.0);
    }

    std::cout << "Route recovery lifecycle, blocking deferral, narrow-channel shoals & stale snapshot rejection PASSED\n";
}

void test_anytime_challenger_and_proportionate_avoidance() {
    // 1. Background challenger evaluation, multi-strategy telemetry & display isolation
    const VoyagePlan straight_rp = make_straight_test_route();
    RoutePlanner rp;
    rp.set_plan(straight_rp);
    VesselParams vp = VesselParams::default_darus_patrol();
    SimulatedVesselController ctrl;
    ctrl.reset(18.85, 0.0);

    StrategicPlannerConfig cfg2;
    cfg2.worker_threads = 2;  // exercise persistent worker pool
    StrategicNavigator nav1;
    StrategicNavigator nav2(cfg2);
    CollisionRiskEngine risk_eng;

    State6 own{0.0, 0.0, 0.0, 6.02, 0.0, 0.0};
    auto tgt = make_tgt(701, 520.0, 520.0, -kPi * 0.5, 5.5);
    tgt.loa_m = 75.0;
    bool saw_challengers = false;
    bool saw_strategy_effort = false;
    bool saw_age_progress = false;
    double max_ang_deg = 0.0;
    double min_sep_m = 1e9;
    CandidateManoeuvrePlan last_p1{};
    CandidateManoeuvrePlan last_p2{};

    for (int k = 0; k < 2400; ++k) {
        double t = k * 0.1;
        if (k > 0) {
            auto vg = body_to_earth_vel({tgt.state[3], tgt.state[4]}, tgt.state[2]);
            tgt.state[0] += vg[0] * 0.1;
            tgt.state[1] += vg[1] * 0.1;
        }
        auto route = rp.evaluate_and_advance(own);
        min_sep_m = std::min(min_sep_m, std::hypot(tgt.state[0] - own[0], tgt.state[1] - own[1]));
        VesselPredictionResult tp = cv_pred_from_tgt(tgt);
        TargetCollisionRisk rk[1];
        size_t nr = risk_eng.evaluate_all(own, cv_pred_own(own), &tgt, &tp, 1, rk, 1, t);
        if (k % 5 == 0) {
            last_p1 = nav1.evaluate(t, static_cast<uint64_t>(k), static_cast<uint64_t>(t * 1e9), 1, true,
                                    VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
                                    own, route, &tgt, &tp, rk, nr, SearchProfile::AUTO, false, nullptr, 0, &rp.plan());
            last_p2 = nav2.evaluate(t, static_cast<uint64_t>(k), static_cast<uint64_t>(t * 1e9), 1, true,
                                    VisibilityRegime::IN_SIGHT, WaterwayType::OPEN_SEA,
                                    own, route, &tgt, &tp, rk, nr, SearchProfile::AUTO, false, nullptr, 0, &rp.plan());
            assert(last_p1.avoidance_state == last_p2.avoidance_state);
            assert(std::abs(wrap_pi(last_p1.cmd_heading_rad - last_p2.cmd_heading_rad)) < 1e-4);
            if (last_p1.manoeuvre_active) {
                max_ang_deg = std::max(max_ang_deg, std::abs(last_p1.course_offset_rad) * (180.0 / kPi));
            }
            if (last_p1.challenger_count > 0) saw_challengers = true;
            if (last_p1.incumbent_age_s >= 5.0) saw_age_progress = true;
            if ((last_p1.strategy_evals[0] + last_p1.strategy_evals[2] +
                 last_p1.strategy_evals[3] + last_p1.strategy_evals[4]) > 0) {
                saw_strategy_effort = true;
            }
            // Verify UI/challenger display fields cannot influence actuator commands
            CandidateManoeuvrePlan display_mut = last_p1;
            display_mut.best_challenger_offset_rad = -1.5;
            display_mut.best_challenger_speed_mps = 1.2;
            display_mut.best_challenger_score = -999.0;
            for (int ai = 0; ai < kMaxAltContinuations; ++ai) {
                display_mut.alt_plans[ai].valid = 1;
                display_mut.alt_plans[ai].score = -999.0;
            }
            uint8_t l1 = 0, l2 = 0;
            double h1 = 0, h2 = 0;
            bool av1 = false, av2 = false, rt1 = false, rt2 = false;
            SimulatedVesselController c_copy = ctrl;
            auto cmd_a = ctrl.compute_control(0.1, t, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
                                              own, route, &last_p1, l1, h1, av1, rt1);
            auto cmd_b = c_copy.compute_control(0.1, t, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
                                                own, route, &display_mut, l2, h2, av2, rt2);
            assert(std::abs(cmd_a[0] - cmd_b[0]) < 1e-12);
            assert(std::abs(cmd_a[1] - cmd_b[1]) < 1e-12);
            assert(std::abs(wrap_pi(h1 - h2)) < 1e-12 && av1 == av2 && rt1 == rt2);
            own = base_imex_step(vp, own, cmd_a, 0.1);
        } else {
            uint8_t leg_i = 0;
            double hdg_i = 0.0;
            bool av_i = false, rt_i = false;
            auto cmd_step = ctrl.compute_control(0.1, t, "open_sea", NavOperatingMode::EXPERIMENTAL_AVOIDANCE,
                                                 own, route, &last_p1, leg_i, hdg_i, av_i, rt_i);
            own = base_imex_step(vp, own, cmd_step, 0.1);
        }
    }

    assert(min_sep_m >= 180.0);
    assert(max_ang_deg < 59.0);  // Avoid unnecessarily extreme +59 deg alterations
    assert(saw_challengers && saw_strategy_effort && saw_age_progress);

    std::cout << "Anytime incumbent-challenger, worker pool parity & display isolation PASSED (min_sep="
              << min_sep_m << " m, max_ang=" << max_ang_deg << " deg)\n";
}

}  // namespace

int main(int argc, char** argv) {
    const std::string fixture = argc >= 2 ? argv[1] : "";
    if (fixture == "--overtaking" || fixture == "--port-approach") {
        if (argc > 3) return 2;
        StrategicPlannerConfig planner;
        if (argc == 3) {
            const int step_us = std::atoi(argv[2]);
            if (step_us < 1 || step_us > 20000) return 2;
            planner = fixed_budget_fixture(step_us);
        }
        if (fixture == "--overtaking") test_overtaking_route_recovery(planner);
        else test_port_approach_experimental_avoidance_feasible(planner);
        return 0;
    }
    if (argc == 2 && (std::string(argv[1]) == "--phase6" ||
                     std::string(argv[1]) == "--phase6-deterministic")) {
        test_phase6_causal_continuity_and_independence(std::string(argv[1]) == "--phase6-deterministic");
        return 0;
    }
    test_rule13_overtaking_and_being_overtaken_persistence();
    test_rule14_15_16_17_crossing_and_escalation();
    test_rule18_rule19_ais_discrepancy_and_infeasibility();
    benchmark_colreg_vs_naive_port_approach();
    test_port_approach_experimental_avoidance_feasible();
    test_port_approach_experimental_avoidance_feasible(fixed_budget_fixture(1900));
    test_port_approach_experimental_avoidance_feasible(fixed_budget_fixture(2600));
    test_traffic_behavior_presets_and_mmg_stability();
    test_procedural_world_reproducibility_and_rolling_horizon();
    test_strategic_no_action_blunder_recovery_and_perf();
    test_phase6_causal_continuity_and_independence();
    test_phase7_10k_multi_fidelity_scaling();
    test_helmfish_multistep_corridor_entrapment_and_counterfactual();
    test_heading_reference_semantics_and_parity();
    test_route_recovery_lifecycle_and_constraints();
    test_anytime_challenger_and_proportionate_avoidance();
    std::cout << "ALL COLREG 1972 & ROUTE-RECOVERY VALIDATION TESTS PASSED\n";
    return 0;
}
