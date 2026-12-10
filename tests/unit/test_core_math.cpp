#include "nereus_rt/collision.hpp"
#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"
#include "nereus_rt/telemetry.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

#define NRT_CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "CHECK FAILED at line " << __LINE__ << ": " #cond "\n"; \
        std::abort(); \
    } \
} while (0)
#ifdef assert
#undef assert
#endif
#define assert(cond) NRT_CHECK(cond)

using namespace nereus_rt;

namespace {

void test_publication_and_neural_reply_validation() {
    uint64_t generation = 0;
    std::array<int, 2> slot{1, 2}, observed{};
    uint64_t reported = 42;
    assert(!ipc::read_snapshot(generation, slot, observed, &reported));
    assert(reported == 42);
    ipc::publish_snapshot(generation, slot, std::array{3, 4});
    assert(ipc::read_snapshot(generation, slot, observed, &reported));
    assert(reported == 2 && observed == (std::array{3, 4}));
    generation = 3;  // A stopped writer left a partial update.
    slot[0] = 9;
    assert(!ipc::read_snapshot(generation, slot, observed));
    ipc::publish_snapshot(generation, slot, std::array{7, 8});
    assert(ipc::read_snapshot(generation, slot, observed, &reported));
    assert(reported == 4 && observed == (std::array{7, 8}));
    assert(!live_timestamp_is_fresh(0, 7));
    assert(!live_timestamp_is_fresh(8, 7));
    assert(live_timestamp_is_fresh(7, 7));
    assert(live_timestamp_is_fresh(7, 7 + kLiveDataMaxAgeNs));
    assert(!live_timestamp_is_fresh(7, 8 + kLiveDataMaxAgeNs));

    ipc::WireHeader header;
    header.msg_type = static_cast<uint16_t>(ipc::MsgType::NEURAL_INFER_RESP);
    header.seq = 20;
    auto response = std::make_unique<ipc::NeuralInferResponse>();
    header.payload_bytes = sizeof(*response);
    response->seq = header.seq;
    response->ok = 1;
    assert(ipc::valid_neural_reply(header, *response, 20));
    assert(!ipc::valid_neural_reply(header, *response, 21));
    ++header.seq;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    --header.seq;
    ++response->seq;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    --response->seq;
    --header.payload_bytes;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    ++header.payload_bytes;
    header.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
    assert(!ipc::valid_neural_reply(header, *response, 20));
    header.msg_type = static_cast<uint16_t>(ipc::MsgType::NEURAL_INFER_RESP);
    response->ok = 2;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    response->ok = 1;
    response->ood_gate = -0.01;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    response->ood_gate = 1.01;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    response->ood_gate = nan;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    response->ood_gate = 1.0;
    response->ood_dk = nan;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    response->ood_dk = 0.0;
    for (double* entry : {&response->a5_relax_traj.back(), &response->a5_traj.back(),
                          &response->b3_weights.back(), &response->het_cov.back()}) {
        *entry = nan;
        assert(!ipc::valid_neural_reply(header, *response, 20));
        *entry = 0.0;
    }
    response->e4_op_traj.back() = nan;
    response->c4_fc4.back() = nan;
    assert(ipc::valid_neural_reply(header, *response, 20));
    response->e4_op_used = 1;
    assert(!ipc::valid_neural_reply(header, *response, 20));
    response->e4_op_used = 0;
    response->c4_used = 1;
    assert(!ipc::valid_neural_reply(header, *response, 20));
}

void test_angle_wrapping_and_se2() {
    assert(std::abs(wrap_pi(3.0 * kPi) - (-kPi)) < 1e-12 || std::abs(wrap_pi(3.0 * kPi) - kPi) < 1e-12);
    assert(std::abs(wrap_pi(-2.0 * kPi)) < 1e-12);
    assert(std::abs(wrap_pi(0.5)) < 0.5 + 1e-12);

    // Straight northbound at u=5 m/s for 10s -> N=+50m, E=0
    double e = 0.0, n = 0.0, psi = 0.0;
    Vec3 nu{5.0, 0.0, 0.0};
    for (int i = 0; i < 10; ++i) se2_pose_step(e, n, psi, nu, nu, 1.0, false);
    assert(std::abs(e) < 1e-12);
    assert(std::abs(n - 50.0) < 1e-12);

    // Circular turn: r = 2*pi / 100 rad/s over 100s returns near origin
    e = 0.0; n = 0.0; psi = 0.0;
    nu = {5.0, 0.0, (2.0 * kPi) / 100.0};
    for (int i = 0; i < 100; ++i) se2_pose_step(e, n, psi, nu, nu, 1.0, true);
    assert(std::hypot(e, n) < 1e-9);
    assert(std::abs(wrap_pi(psi)) < 1e-9);
}

void test_mmg_and_imex_stability() {
    VesselParams vp = VesselParams::default_darus_patrol();
    State6 x{0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    Control4 c{0.10, 20.0, 0.10, 0.10};
    for (int i = 0; i < 120; ++i) {
        x = base_imex_step(vp, x, c, 0.5);
        for (double v : x) assert(std::isfinite(v));
    }
    assert(x[3] > 1.0 && x[3] < 15.0);

    MMGVesselParams mp = MMGVesselParams::coastal_cargo_default();
    State6 xm{0.0, 0.0, 0.0, 6.5, 0.0, 0.0};
    for (int i = 0; i < 120; ++i) {
        xm = mmg_rk4_step(mp, xm, -0.2, 3.0, 0.5);
        for (double v : xm) assert(std::isfinite(v));
    }
    assert(xm[3] > 0.5 && xm[3] < 15.0);
}

void test_ekf_gnss_denial_and_radar_recovery() {
    VesselParams vp = VesselParams::default_darus_patrol();
    DisturbanceObserverEKF ekf(vp);
    MaritimeScenarioGenerator gen;
    gen.configure("port_approach", vp, 4, 12345ULL);

    FaultControlState f{};
    EstimatedVesselState est;
    // Nominal convergence (5 seconds @ 10 Hz)
    for (int i = 0; i < 50; ++i) {
        auto snap = gen.step_and_emit(0.1, f);
        est = ekf.process_snapshot(snap);
    }
    assert(est.initialized == 1);
    assert(est.health.gnss_available == 1);
    double nom_std = std::sqrt(0.5 * (est.pos_cov_2x2[0] + est.pos_cov_2x2[3]));
    assert(nom_std < 3.0);

    // Trigger GNSS denial: uncertainty must inflate and radar landmarks must sustain tracking
    f.gnss_denied = 1;
    for (int i = 0; i < 60; ++i) {
        auto snap = gen.step_and_emit(0.1, f);
        est = ekf.process_snapshot(snap);
    }
    assert(est.health.gnss_available == 0);
    assert(est.health.gnss_denied_mode == 1);
    assert(est.health.radar_fixes_accepted > 0);
    assert(est.uncertainty_scale > 1.2);
    double denied_err = std::hypot(est.state9[0] - gen.own_truth()[0], est.state9[1] - gen.own_truth()[1]);
    assert(denied_err < 35.0);  // Sustained bounded error via radar + DO-EKF!

    // Corrupted GNSS spoofing test across 40 ticks (4s): NIS + disagreement gate must keep quarantining!
    f.gnss_denied = 0;
    f.gnss_corrupted = 1;
    uint32_t rej_before = est.health.gnss_rejected_count;
    for (int i = 0; i < 40; ++i) {
        auto snap = gen.step_and_emit(0.1, f);
        est = ekf.process_snapshot(snap);
    }
    assert(est.health.gnss_rejected_count > rej_before);
    assert(est.health.gnss_corrupted_active == 1);
    assert(est.health.sensor_disagreement == 1);
    double spoof_err = std::hypot(est.state9[0] - gen.own_truth()[0], est.state9[1] - gen.own_truth()[1]);
    assert(spoof_err < 35.0);  // Must NOT snap onto (+38m, -29m) spoofed GNSS!

    // Restore healthy GNSS and verify clean re-lock without infinite chatter
    f.gnss_corrupted = 0;
    for (int i = 0; i < 40; ++i) {
        auto snap = gen.step_and_emit(0.1, f);
        est = ekf.process_snapshot(snap);
    }
    assert(est.health.gnss_corrupted_active == 0);
    assert(est.health.gnss_available == 1);
}

void test_cpa_tcpa_and_collision_risk() {
    CollisionRiskEngine eng;
    State6 own{0.0, 0.0, 0.0, 10.0, 0.0, 0.0};  // Northbound 10 m/s
    VesselPredictionResult own_p;
    own_p.valid = 1;
    for (int s = 0; s < kHorizonSteps; ++s) {
        own_p.trajectory[s * 6 + 0] = 0.0;
        own_p.trajectory[s * 6 + 1] = 10.0 * (s + 1);
        own_p.cov_xy[s * 4 + 0] = 10.0;
        own_p.cov_xy[s * 4 + 3] = 10.0;
    }

    // Target crossing perpendicular from East (500m East, 500m North) moving West at 10 m/s -> hits (0, 500) at t=50s!
    TrafficVesselTelemetry tgt;
    tgt.vessel_id = 1;
    tgt.active = 1;
    tgt.loa_m = 100.0;
    tgt.state = {500.0, 500.0, -kPi / 2.0, 10.0, 0.0, 0.0};
    tgt.pos_std_m = 3.0;
    VesselPredictionResult tgt_p;
    tgt_p.valid = 1;
    for (int s = 0; s < kHorizonSteps; ++s) {
        tgt_p.trajectory[s * 6 + 0] = 500.0 - 10.0 * (s + 1);
        tgt_p.trajectory[s * 6 + 1] = 500.0;
        tgt_p.cov_xy[s * 4 + 0] = 10.0;
        tgt_p.cov_xy[s * 4 + 3] = 10.0;
    }

    auto rk = eng.evaluate_pair(own, own_p, tgt, tgt_p);
    assert(rk.linear_cpa_m < 1.0);
    assert(std::abs(rk.linear_tcpa_s - 50.0) < 0.5);
    assert(rk.nonlinear_cpa_m < 1.0);
    assert(std::abs(rk.nonlinear_tcpa_s - 50.0) < 1.0);
    assert(rk.risk_tier == RiskTier::CRITICAL);
    assert(rk.encounter == EncounterType::CROSSING_GIVE_WAY);
    assert(rk.domain_intrusion_prob > 0.9);
}

void test_risk_adaptive_scheduler_anti_starvation_and_hysteresis() {
    SchedulerPolicy pol;
    pol.demotion_dwell_cycles = 5;
    pol.starvation_floor_cycles = 10;
    RiskAdaptiveScheduler sched(pol);

    TargetCollisionRisk r[2]{};
    r[0].target_id = 1; r[0].risk_tier = RiskTier::CRITICAL;
    r[1].target_id = 2; r[1].risk_tier = RiskTier::LOW;
    sched.update_risks(r, 2);

    // Check low-risk target gets updated within starvation floor (every 10 cycles) and not starved
    int low_runs = 0;
    for (uint64_t c = 0; c < 30; ++c) {
        auto d1 = sched.plan_target(1, c, 1000.0);
        if (d1.run_this_cycle) sched.mark_updated(1, c);
        assert(d1.run_this_cycle);  // CRITICAL runs every cycle

        auto d2 = sched.plan_target(2, c, 1000.0);
        if (d2.run_this_cycle) {
            ++low_runs;
            sched.mark_updated(2, c);
        }
    }
    assert(low_runs >= 3 && low_runs <= 6);

    // Check hysteresis prevents immediate demotion when target 1 drops to LOW
    r[0].risk_tier = RiskTier::LOW;
    for (int k = 0; k < 3; ++k) {
        sched.update_risks(r, 2);
        auto d = sched.plan_target(1, 30 + k, 1000.0);
        assert(d.effective_risk == RiskTier::CRITICAL);  // Still held by dwell counter
    }
    for (int k = 0; k < 5; ++k) sched.update_risks(r, 2);
    auto d_after = sched.plan_target(1, 40, 1000.0);
    assert(d_after.effective_risk == RiskTier::LOW);

    // Check deadline shedding drops lower priority under load
    auto d_shed = sched.plan_target(2, 50, 90000.0);
    if (d_shed.run_this_cycle) {
        assert(d_shed.deadline_shed);
        assert(d_shed.fidelity == PredictionTier::TIER0_KINEMATIC_CV);
    }
}

void test_latency_histogram() {
    LatencyHistogram h(100000.0);
    for (int i = 1; i <= 100; ++i) h.record_us(static_cast<double>(i) * 100.0);
    h.record_us(120000.0);  // 1 deadline miss
    auto st = h.compute_stats(100000.0);
    assert(st.cycle_count == 101);
    assert(st.deadline_misses == 1);
    assert(st.min_us == 100.0);
    assert(st.max_us == 120000.0);
    assert(st.p99_us >= 10000.0);
}

void test_straight_cruise_and_turning_circle_physics() {
    VesselParams vp = VesselParams::default_darus_patrol();
    DisturbanceObserverEKF ekf(vp);
    MaritimeScenarioGenerator gen;
    FaultControlState f{};
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "straight_cruise");
    gen.configure("straight_cruise", vp, 6, 424242ULL);

    EstimatedVesselState est;
    double max_abs_r = 0.0;
    double max_abs_du = 0.0;
    double max_abs_dr = 0.0;
    for (int i = 0; i < 600; ++i) {
        auto snap = gen.step_and_emit(0.1, f);  // 60 s straight cruise
        est = ekf.process_snapshot(snap);
        max_abs_r = std::max(max_abs_r, std::abs(est.state9[5]));
        max_abs_du = std::max(max_abs_du, std::abs(est.state9[6]));
        max_abs_dr = std::max(max_abs_dr, std::abs(est.state9[8]));
    }
    assert(gen.own_truth()[1] > 300.0);
    assert(std::abs(gen.own_truth()[0]) < 25.0);
    assert(std::abs(wrap_pi(gen.own_truth()[2])) < 0.05);
    assert(max_abs_r < 0.015);
    assert(max_abs_du < 3.0e4);
    assert(max_abs_dr < 4.0e5);
    assert(est.health.gnss_rejected_count == 0);
    assert(est.health.do_surge_saturated == 0);
    assert(est.health.do_yaw_saturated == 0);

    // Turning trial: verify controlled yaw rate and plausible turning circle radius
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "turning_circle");
    f.reset_epoch = 2;
    gen.configure("turning_circle", vp, 4, 424242ULL);
    ekf.reset();
    for (int i = 0; i < 600; ++i) {
        auto snap = gen.step_and_emit(0.1, f);  // includes 12s straight + 48s controlled turn
        est = ekf.process_snapshot(snap);
    }
    double r_turn = std::abs(gen.own_truth()[5]);
    double u_turn = gen.own_truth()[3];
    assert(r_turn > 0.012 && r_turn < 0.055);  // ~0.7 to 3.1 deg/s
    double turn_diam = 2.0 * (u_turn / r_turn);
    assert(turn_diam > 150.0 && turn_diam < 1000.0);  // Plausible 3..19 LBP
    assert(est.health.gnss_rejected_count == 0);
}

void test_target_tracker_and_dense_fleet() {
    auto tracker = std::make_unique<TargetTrackFilter>();
    std::vector<TrafficVesselTelemetry> raw(kMaxVessels);
    std::vector<TrafficVesselTelemetry> filtered(kMaxVessels);
    for (int step = 0; step < 30; ++step) {
        double t = step * 0.1;
        for (int i = 0; i < kMaxVessels; ++i) {
            raw[i] = TrafficVesselTelemetry{};
            raw[i].vessel_id = static_cast<uint32_t>(i + 1);
            raw[i].active = 1;
            double noise = (step % 2 == 0 ? 1.5 : -1.5);
            raw[i].state = {100.0 + i * 20.0 + noise, 50.0 - 5.0 * t - noise,
                            wrap_pi(kPi + ((i % 2 == 0) ? 0.02 : -0.02)), 5.0, 0.0, 0.0};
            raw[i].pos_std_m = 2.5;
            raw[i].timestamp_s = t;
        }
        tracker->smooth_targets(1, t, raw.data(), filtered.data(), static_cast<uint32_t>(kMaxVessels));
    }
    // Filtered heading stays smoothly near pi without 0/2pi wrap jump; position noise attenuated
    assert(std::abs(wrap_pi(filtered[0].state[2] - kPi)) < 0.1);
    double true_n = 50.0 - 5.0 * 2.9;
    assert(std::abs(filtered[0].state[1] - true_n) < 1.2);
}

void test_route_planning_and_open_loop_independence() {
    RoutePlanner rp;
    rp.set_plan(RoutePlanner::build_preset_route("port_approach"));
    assert(rp.plan().waypoint_count == 5);
    assert(rp.add_waypoint(150.0, 6800.0, 5.5, "EXTRA_BERTH"));
    assert(rp.plan().waypoint_count == 6);
    assert(rp.move_waypoint(6, 180.0, 6900.0));
    assert(rp.set_planned_speed(6.2, 0));
    assert(rp.delete_waypoint(6));
    assert(rp.reverse_route());
    assert(rp.reverse_route());

    VesselParams vp = VesselParams::default_darus_patrol();
    MaritimeScenarioGenerator gen1, gen2;
    FaultControlState f1{}, f2{};
    std::snprintf(f1.scenario_name, sizeof(f1.scenario_name), "port_approach");
    std::snprintf(f2.scenario_name, sizeof(f2.scenario_name), "port_approach");
    f1.target_vessel_count = 6;
    f2.target_vessel_count = 48;  // Completely different surrounding traffic density!
    gen1.configure("port_approach", vp, 6, 7777ULL);
    gen2.configure("port_approach", vp, 48, 7777ULL);

    double max_xte_after_settle = 0.0;
    for (int step = 0; step < 3000; ++step) {
        auto s1 = gen1.step_and_emit(0.1, f1);
        auto s2 = gen2.step_and_emit(0.1, f2);
        // Verify bit-exact independence of open-loop Route Following from surrounding collision risks
        assert(std::abs(s1.own_truth[0] - s2.own_truth[0]) < 1e-10);
        assert(std::abs(s1.own_truth[1] - s2.own_truth[1]) < 1e-10);
        if (step > 400 && step < 900) {
            max_xte_after_settle = std::max(max_xte_after_settle, std::abs(s1.route_progress.cross_track_error_m));
        }
    }
    assert(gen1.latest_route_progress().route_progress_frac > 0.25);
    assert(gen1.latest_route_progress().active_leg_idx >= 1);  // Clean waypoint transition occurred
    assert(gen1.cmd_reversal_count() <= 16);                  // Smooth commercial helm without oscillation
    assert(max_xte_after_settle < 95.0);

    // Scripted turning trial recovers cleanly back to route when switched back to ROUTE_FOLLOWING
    MaritimeScenarioGenerator gen3;
    FaultControlState f3{};
    std::snprintf(f3.scenario_name, sizeof(f3.scenario_name), "open_sea");
    f3.nav_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
    gen3.configure("open_sea", vp, 6, 8888ULL);
    for (int i = 0; i < 650; ++i) gen3.step_and_emit(0.1, f3);  // scripted +20 deg excursion
    double xte_dev = std::abs(gen3.latest_route_progress().cross_track_error_m);
    assert(xte_dev > 40.0);
    f3.nav_mode = NavOperatingMode::ROUTE_FOLLOWING;
    for (int i = 0; i < 1200; ++i) gen3.step_and_emit(0.1, f3);  // route recovery
    assert(std::abs(gen3.latest_route_progress().cross_track_error_m) < 25.0);
}

void test_live_history_time_grid() {
    const auto sample = [](double t) {
        CausalSample s;
        s.time_s = t;
        s.u = 6.0 + 0.4 * t;
        s.east = 6.0 * t + 0.2 * t * t;
        s.psi = wrap_pi(3.05 + 0.10 * t);
        s.ctrl[1] = 18.0 + 2.0 * t;
        s.wind_valid = true;
        s.wind_en = {3.0 + 0.3 * t, -2.0 + 0.2 * t};
        return s;
    };
    auto ring = std::make_unique<CausalHistoryRing>();
    for (double t : {0.0, 0.94, 1.91}) ring->push(sample(t));
    const auto vessel = VesselParams::default_open_patrol();
    auto window = std::make_unique<NeuralInputWindow>();
    for (double t : {2.409, 2.411, 2.809, 2.811, 3.0, 3.1}) {
        const auto live = sample(t);
        ring->push(live);
        assert(ring->build_window(vessel, {}, *window, &live));
        for (int ago : {0, 1, 2, 3, 119}) {
            const auto row = (119 - ago) * 13;
            const auto expected = sample(std::max(t - ago, 0.0));
            assert(std::abs(window->hist_seq[row] - expected.u / 10.0) < 1e-6);
            const auto wind_body = earth_to_body_vel(expected.wind_en, expected.psi);
            assert(std::abs(window->hist_seq[row + 10] - wind_body[0] / 15.0) < 1e-6);
            assert(std::abs(window->hist_seq[row + 11] - wind_body[1] / 15.0) < 1e-6);
        }
        assert(std::abs(window->hist_seq[119 * 13 + 4] - 0.2) < 1e-6);
        // A weighted fit to these observations has slope 0.4 for any positive
        // support, including when a partial row first enters the fit.
        const double expected_u = live.u + 0.2 * 0.4 * std::exp(-0.1 / 30.0);
        assert(std::abs(window->nu_kin[0] - expected_u) < 1e-10);
    }
}

void test_prediction_continuity_and_cached_shift() {
    VesselParams vp = VesselParams::default_darus_patrol();
    DisturbanceObserverEKF ekf(vp);
    MaritimeScenarioGenerator gen;
    FaultControlState f{};
    std::snprintf(f.scenario_name, sizeof(f.scenario_name), "port_approach");
    gen.configure("port_approach", vp, 24, 9999ULL);

    TrajectoryPredictor pred;
    pred.configure(RuntimeModelConfig::fallback_defaults(), nullptr);
    CausalHistoryRing ring;
    auto tracker = std::make_unique<TargetTrackFilter>();
    std::vector<TrafficVesselTelemetry> smoothed(24);
    VesselPredictionResult prev_own{}, cached_tgt{};
    EstimatedVesselState prev_est{};
    double max_cont_rmse = 0.0;
    double sum_cont_rmse = 0.0;
    int n_cont = 0;

    // Step telemetry + DO-EKF at genuine 50 Hz (0.02s) and prediction at 10 Hz (0.1s)
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    for (int k = 0; k < 150; ++k) {
        TelemetrySnapshot& snap = *snap_ptr;
        EstimatedVesselState est{};
        for (int sub = 0; sub < 5; ++sub) {
            gen.step_and_emit_into(0.02, f, snap);
            est = ekf.process_snapshot(snap);
        }
        CausalSample cs{est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                        est.state9[3], est.state9[4], est.state9[5],
                        est.actuators, est.wind_en, est.wind_valid};
        ring.push(cs);
        tracker->smooth_targets(1, est.sim_time_s, snap.traffic, smoothed.data(), 24);

        NeuralInputWindow win{};
        if (ring.build_window(vp, {est.state9[6], est.state9[7], est.state9[8]}, win, &cs)) {
            auto cur_own = pred.predict_ownship(est, win, PredictionTier::TIER3_CALIBRATED_PHYSICS, false);
            if (prev_own.valid && k > 45) {
                double rmse = TrajectoryPredictor::trajectory_continuity_rmse_m(prev_own, 0.1, cur_own);
                max_cont_rmse = std::max(max_cont_rmse, rmse);
                sum_cont_rmse += rmse;
                ++n_cont;
            }
            prev_own = cur_own;
            prev_est = est;
        }
        if (k == 50) {
            cached_tgt = pred.predict_target(smoothed[10], PredictionTier::TIER2_COARSE_PHYSICS_MMG, RiskTier::MODERATE, est.sim_time_s, k, 2.0);
        } else if (k > 50 && k <= 59) {
            auto shifted = TrajectoryPredictor::advance_cached_prediction(
                cached_tgt, smoothed[10], est.sim_time_s, RiskTier::MODERATE, PredictionTier::TIER2_COARSE_PHYSICS_MMG, 2.0
            );
            double root_gap = std::hypot(shifted.trajectory[0] - smoothed[10].state[0],
                                         shifted.trajectory[1] - smoothed[10].state[1]);
            assert(root_gap < 15.0);
            assert(shifted.is_shifted_cache == 1);
        }
    }
    double mean_cont_rmse = (n_cont > 0) ? (sum_cont_rmse / n_cont) : 0.0;
    std::cout << "  [continuity] mean_rmse=" << mean_cont_rmse << " m, max_rmse=" << max_cont_rmse << " m\n";
    assert(mean_cont_rmse < 8.0);
    assert(max_cont_rmse < 22.0);
}

double lateral_offset_m(const State6& x0, const Trajectory120& tr, int step_1based) {
    const double* r = &tr[(step_1based - 1) * 6];
    return (r[0] - x0[0]) * std::cos(x0[2]) - (r[1] - x0[1]) * std::sin(x0[2]);
}

void test_straight_line_symmetry_and_disturbance_curvature() {
    auto find_asset = [](const char* rel) -> std::string {
        const char* bases[] = {".", "..", "../.."};
        for (const char* b : bases) {
            std::string p = std::string(b) + "/" + rel;
            if (std::filesystem::exists(p)) return p;
        }
        return "";
    };

    RuntimeModelConfig mcfg = RuntimeModelConfig::fallback_defaults();
    std::string cfg_path = find_asset("models/griffith_runtime_config.json");
    std::string nrtw_path = find_asset("models/nereus_griffith.nrtw");
    if (!cfg_path.empty()) {
        mcfg = RuntimeModelConfig::load_from_json_file(cfg_path);
    }
    auto neural = std::make_unique<PhNeuralEngine>();
    bool has_neural = (!nrtw_path.empty()) && neural->initialize(nrtw_path, mcfg);
    assert(has_neural && neural->c4_available());
    auto pred = std::make_unique<TrajectoryPredictor>();
    pred->configure(mcfg, has_neural ? neural.get() : nullptr);

    // 1. Exact neutral straight-line equilibrium (base_imex_step, T3, MMG) & odd port/starboard mirror symmetry
    {
        NeuralInputWindow w_neut{};
        w_neut.x0 = {0.0, 0.0, 0.0, 6.02, 0.0, 0.0};
        w_neut.ctrl0 = {0.0, 18.85, 0.0, 0.0};
        w_neut.wind_en = {0.0, 0.0};
        w_neut.wind_valid = 1.0;
        for (int s = 0; s < kHorizonSteps; ++s) w_neut.nu_kin[s * 3 + 0] = 6.02;
        auto tr_n = pred->run_pure_physics(w_neut, false, nullptr);
        assert(std::abs(lateral_offset_m(w_neut.x0, tr_n, 120)) < 1e-6);
        assert(std::abs(wrap_pi(tr_n[119 * 6 + 2])) < 1e-9);

        State6 xb = w_neut.x0;
        for (int k = 0; k < 120; ++k) xb = base_imex_step(mcfg.vessel, xb, w_neut.ctrl0, 1.0, {0.0, 0.0, 0.0});
        assert(std::abs(xb[0]) < 1e-9 && std::abs(xb[2]) < 1e-12 && std::abs(xb[4]) < 1e-12 && std::abs(xb[5]) < 1e-12);

        MMGVesselParams mp = MMGVesselParams::coastal_cargo_default();
        State6 xm_0{0.0, 0.0, 0.0, 6.5, 0.0, 0.0};
        double eq_rps = target_equilibrium_rps(mp, 6.5);
        for (int k = 0; k < 120; ++k) xm_0 = mmg_rk4_step(mp, xm_0, 0.0, eq_rps, 1.0);
        assert(std::abs(xm_0[0]) < 1e-9 && std::abs(xm_0[2]) < 1e-12);

        // Mirrored starboard (+4 m/s E, +0.05 rad az) vs port (-4 m/s E, -0.05 rad az) under constant control
        NeuralInputWindow w_pos = w_neut, w_neg = w_neut;
        w_pos.ctrl0 = {0.05, 18.85, 0.05, 0.05};
        w_pos.wind_en = {4.0, 0.0};
        w_neg.ctrl0 = {-0.05, 18.85, -0.05, -0.05};
        w_neg.wind_en = {-4.0, 0.0};

        Controls120 c_pos{}, c_neg{};
        for (int s = 0; s < kHorizonSteps; ++s) {
            for (int c = 0; c < 4; ++c) {
                c_pos[s * 4 + c] = w_pos.ctrl0[c];
                c_neg[s * 4 + c] = w_neg.ctrl0[c];
            }
        }
        auto tr_pos = pred->run_pure_physics(w_pos, true, &c_pos);
        auto tr_neg = pred->run_pure_physics(w_neg, true, &c_neg);
        for (int s : {15, 30, 60, 120}) {
            double lp = lateral_offset_m(w_neut.x0, tr_pos, s);
            double ln = lateral_offset_m(w_neut.x0, tr_neg, s);
            assert(std::abs(lp + ln) < 1e-6);
            assert(std::abs(wrap_pi(tr_pos[(s - 1) * 6 + 2] + tr_neg[(s - 1) * 6 + 2])) < 1e-8);
            assert(std::abs(tr_pos[(s - 1) * 6 + 4] + tr_neg[(s - 1) * 6 + 4]) < 1e-8);
        }

        State6 xm_p{0.0, 0.0, 0.0, 6.5, 0.0, 0.0}, xm_n{0.0, 0.0, 0.0, 6.5, 0.0, 0.0};
        for (int k = 0; k < 120; ++k) {
            xm_p = mmg_rk4_step(mp, xm_p, 0.12, eq_rps, 1.0, {0.0, 0.0}, {5.0, 0.0});
            xm_n = mmg_rk4_step(mp, xm_n, -0.12, eq_rps, 1.0, {0.0, 0.0}, {-5.0, 0.0});
        }
        assert(std::abs(xm_p[0] + xm_n[0]) < 1e-6);
        assert(std::abs(wrap_pi(xm_p[2] + xm_n[2])) < 1e-8);
    }

    // 2. Open-loop straight-line route-following consistency (CTRV, T3, V4, E4) across open_sea & mixed_maritime
    for (const char* sc : {"open_sea", "mixed_maritime"}) {
        auto ekf = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
        auto gen = std::make_unique<MaritimeScenarioGenerator>();
        gen->configure(sc, mcfg.vessel, 12, 20261215ULL);
        auto ring = std::make_unique<CausalHistoryRing>();
        auto snap = std::make_unique<TelemetrySnapshot>();
        auto win = std::make_unique<NeuralInputWindow>();
        FaultControlState faults{};
        faults.target_vessel_count = 12;
        faults.world_seed = 20261215ULL;
        std::snprintf(faults.scenario_name, sizeof(faults.scenario_name), "%s", sc);

        EstimatedVesselState est{};
        CausalSample live{};
        for (int step = 0; step < 350; ++step) {
            gen->step_and_emit_into(0.1, faults, *snap);
            assert(std::abs(snap->wind_en[0]) < 1e-12 && std::abs(snap->wind_en[1]) < 1e-12);
            est = ekf->process_snapshot(*snap);
            if (est.initialized) {
                live = CausalSample{
                    est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                    est.state9[3], est.state9[4], est.state9[5],
                    est.actuators, est.wind_en, est.wind_valid
                };
                ring->push(live);
            }
            // Check early warmup (t=15s) does not inject huge zero-pad portward command
            if (step == 149 && has_neural) {
                assert(ring->build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, *win, &live));
                auto v4_early = pred->predict_ownship(est, *win, PredictionTier::TIER4_HYBRID_PH_V3, true);
                double lat15_120 = lateral_offset_m(win->x0, v4_early.trajectory, 120);
                std::cout << "  [" << sc << " @15s] lat15_120=" << lat15_120 << " m\n";
                assert(lat15_120 > -35.0 && lat15_120 < 45.0);
            }
        }
        assert(ring->build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, *win, &live));
        if (snap->operational_plan_valid) {
            win->has_operational_plan = true;
            win->operational_controls = snap->operational_plan;
        }
        auto ctrv = pred->run_ctrv(*win);
        auto phys = pred->run_pure_physics(*win, false, nullptr);
        assert(std::abs(lateral_offset_m(win->x0, ctrv, 120)) < 15.0);
        assert(std::abs(lateral_offset_m(win->x0, phys, 120)) < 10.0);
        assert(std::abs(wrap_pi(phys[119 * 6 + 2] - win->x0[2])) * (180.0 / kPi) < 2.0);
        if (has_neural) {
            auto v4 = pred->predict_ownship(est, *win, PredictionTier::TIER4_HYBRID_PH_V3, true);
            assert(v4.tier_used == PredictionTier::TIER4_HYBRID_PH_V3);
            assert(!v4.ood_abstain && v4.ood_gate > 0.80);
            double lat_v4 = lateral_offset_m(win->x0, v4.trajectory, 120);
            double dh_v4 = std::abs(wrap_pi(v4.trajectory[119 * 6 + 2] - win->x0[2])) * (180.0 / kPi);
            std::cout << "  [" << sc << " @35s] lat_v4=" << lat_v4 << " m, dh_v4=" << dh_v4 << " deg\n";
            assert(std::abs(lat_v4) < 35.0);
            assert(dh_v4 < 5.0);
            if (neural->e4_op_available()) {
                double dk = 0.0, gt = 1.0;
                bool ab = false;
                auto e4 = pred->run_e4_e1_operational(*win, win->operational_controls, dk, gt, ab);
                double lat_e4 = lateral_offset_m(win->x0, e4, 120);
                double dh_e4 = std::abs(wrap_pi(e4[119 * 6 + 2] - win->x0[2])) * (180.0 / kPi);
                assert(std::abs(lat_e4) < 20.0);
                assert(dh_e4 < 4.0);
            }
        }
    }

    // 3. Genuine disturbance-induced curvature (DO-EKF estimates real external yaw moment and T3 curves consistently)
    for (int sign : {1, -1}) {
        auto ekf = std::make_unique<DisturbanceObserverEKF>(mcfg.vessel);
        State6 x{0.0, 0.0, 0.0, 6.02, 0.0, 0.0};
        Control4 c{0.0, 18.85, 0.0, 0.0};
        Vec3 d_real{0.0, 0.0, static_cast<double>(sign) * 6.0e5};
        EstimatedVesselState est{};
        auto snap = std::make_unique<TelemetrySnapshot>();
        for (int step = 1; step <= 300; ++step) {
            double ts = step * 0.1;
            x = base_imex_step(mcfg.vessel, x, c, 0.1, d_real);
            *snap = TelemetrySnapshot{};
            snap->tick_seq = static_cast<uint64_t>(step);
            snap->sim_time_s = ts;
            snap->reset_epoch = 1;
            snap->darus_calibrated = 1;
            snap->own_truth = x;
            snap->actuators = c;
            snap->wind_valid = 1;
            snap->gyro_heading = {1, 1, static_cast<uint32_t>(step), ts, ts, {x[2], 0, 0}, {2.5e-5, 1, 1}};
            snap->gyro_rot = {1, 1, static_cast<uint32_t>(step), ts, ts, {x[5], 0, 0}, {4e-6, 1, 1}};
            snap->speed_log_body = {1, 1, static_cast<uint32_t>(step), ts, ts, {x[3], x[4], 0}, {0.0036, 0.0036, 1}};
            auto ve = body_to_earth_vel({x[3], x[4]}, x[2]);
            snap->gnss_pos = {1, 1, static_cast<uint32_t>(step), ts, ts, {x[0], x[1], 0}, {0.81, 0.81, 1}};
            snap->gnss_vel_earth = {1, 1, static_cast<uint32_t>(step), ts, ts, {ve[0], ve[1], 0}, {0.015, 0.015, 1}};
            est = ekf->process_snapshot(*snap);
        }
        assert(est.initialized);
        NeuralInputWindow wd{};
        wd.x0 = {est.state9[0], est.state9[1], est.state9[2], est.state9[3], est.state9[4], est.state9[5]};
        wd.d0 = {est.state9[6], est.state9[7], est.state9[8]};
        wd.ctrl0 = c;
        wd.wind_valid = 1.0;
        for (int s = 0; s < kHorizonSteps; ++s) {
            wd.nu_kin[s * 3 + 0] = est.state9[3];
            wd.nu_kin[s * 3 + 1] = est.state9[4];
            wd.nu_kin[s * 3 + 2] = est.state9[5];
        }
        auto td = pred->run_pure_physics(wd, false, nullptr);
        double lat_dist = lateral_offset_m(wd.x0, td, 120);
        std::cout << "  [dist_curv sign=" << sign << "] r=" << est.state9[5] * (180.0 / kPi)
                  << " deg/s, d0[2]=" << est.state9[8] << " N*m, lat_120=" << lat_dist << " m\n";
        assert(static_cast<double>(sign) * est.state9[8] > 5.0e4);
        assert(static_cast<double>(sign) * lat_dist > 20.0);
    }
    std::cout << "  [curvature_regression] straight-line equilibrium, port/starboard symmetry & disturbance curvature PASSED (has_neural=" << has_neural << ")\n";
}

}  // namespace

int main() {
    test_publication_and_neural_reply_validation();
    test_angle_wrapping_and_se2();
    test_mmg_and_imex_stability();
    test_ekf_gnss_denial_and_radar_recovery();
    test_cpa_tcpa_and_collision_risk();
    test_risk_adaptive_scheduler_anti_starvation_and_hysteresis();
    test_latency_histogram();
    test_straight_cruise_and_turning_circle_physics();
    test_target_tracker_and_dense_fleet();
    test_route_planning_and_open_loop_independence();
    test_live_history_time_grid();
    test_prediction_continuity_and_cached_shift();
    test_straight_line_symmetry_and_disturbance_curvature();
    std::cout << "ALL UNIT TESTS PASSED (13 suites)\n";
    return 0;
}
