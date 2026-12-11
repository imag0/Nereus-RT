#include "nereus_rt/diagnostics.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"
#include "nereus_rt/vessel_profile.hpp"
#ifdef NEREUS_PLATFORM_WINDOWS
#include "windows_neural_cycle.hpp"
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace nereus_rt;

namespace {
std::atomic<bool> g_stop{false};
void on_sig(int) { g_stop.store(true); }

double cadence_hz_for_risk(RiskTier r, bool adaptive) {
    if (!adaptive) return 10.0;
    switch (r) {
        case RiskTier::CRITICAL: return 10.0;
        case RiskTier::HIGH: return 5.0;
        case RiskTier::MODERATE: return 2.0;
        default: return 1.0;
    }
}
}  // namespace

int main(int argc, char** argv) {
#ifdef NEREUS_PLATFORM_WINDOWS
    platform::Utf8Arguments utf8_args(argc, argv);
#endif
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);
    std::ofstream epoch_trace;
    if (const char* path = std::getenv("NEREUS_RT_EPOCH_TRACE")) {
        epoch_trace.open(path);
        epoch_trace << "epoch,cycle,now_ns,tele_epoch,tele_tick,tele_ns,est_epoch,est_tick,est_ns,sim_s,"
            "ring,tier,flags,rmse,overall_rmse,east,north,heading,surge,sway,yaw,du,dv,dr,fd_e,fd_n,"
            "ood_gate,b3_cv,b3_ctrv,b3_physics,b3_hybrid,e60,n60,raw_e60,raw_n60,c4_rps,c4_az,"
            "built_window,history_span_s,fit_e,fit_n,ax,ay,ar_abs,backtest,ood_dk,wind_valid,"
            "az,rps,left_az,right_az\n"
            << std::setprecision(17);
    }

    std::string cfg_path = "models/griffith_runtime_config.json";
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--config" && i + 1 < argc) cfg_path = argv[++i];
    }

    platform::drop_excess_privileges();
    platform::set_realtime_priority(20, true);

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::fallback_defaults());
    try { *mcfg_ptr = RuntimeModelConfig::load_from_json_file(cfg_path); } catch (...) {}
    const RuntimeModelConfig& mcfg = *mcfg_ptr;

    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    TrajectoryPredictor& predictor = *predictor_ptr;
    predictor.configure(mcfg, nullptr);
    auto scheduler_ptr = std::make_unique<RiskAdaptiveScheduler>();
    RiskAdaptiveScheduler& scheduler = *scheduler_ptr;
    auto ring_ptr = std::make_unique<CausalHistoryRing>();
    CausalHistoryRing& ring = *ring_ptr;
    auto tracker_ptr = std::make_unique<TargetTrackFilter>();

    platform::SharedStateRegion shm;
    for (int retry = 0; retry < 40 && !shm.open_or_create("state", false); ++retry) {
        platform::sleep_ms(25);
    }

    platform::IpcClient est_cli;
#ifdef NEREUS_PLATFORM_WINDOWS
    WindowsNeuralCycle neural_cycle;
#else
    platform::IpcClient neural_cli;
#endif

    auto bundle_ptr = std::make_unique<ipc::PredictionBundle>();
    auto prev_targets = std::make_unique<VesselPredictionResult[]>(kMaxVessels);
    uint32_t prev_target_count = 0;
    std::vector<std::pair<uint32_t, uint32_t>> prev_id_map;
    prev_id_map.reserve(kMaxVessels);
    auto risk_snapshot = std::make_unique<ipc::CollisionRiskBundle>();
    auto req_ptr = std::make_unique<ipc::NeuralInferRequest>();
    auto resp_ptr = std::make_unique<ipc::NeuralInferResponse>();
    auto win_ptr = std::make_unique<NeuralInputWindow>();

    auto hist_ptr = std::make_unique<LatencyHistogram>(100000.0);  // 100 ms deadline (10 Hz)
    LatencyHistogram& hist = *hist_ptr;
    uint64_t cycle = 0;
    uint64_t pred_seq_counter = 0;
    uint32_t active_epoch = 1;
    uint64_t ready_ns = platform::monotonic_now_ns();
    uint64_t next_tick = ready_ns;
    double cpu_burn_sink = 0.0;

    // Hysteresis against TIER4 <-> TIER3 buzz near OOD thresholds or transient neural stalls
    bool own_ood_abstain_latched = false;
    uint32_t tier4_reenter_streak = 0;
    uint32_t own_tier_switches = 0;
    PredictionTier prev_own_tier = PredictionTier::TIER1_KINEMATIC_CTRV;
    auto prev_own_pred_ptr = std::make_unique<VesselPredictionResult>();
    VesselPredictionResult& prev_own_pred = *prev_own_pred_ptr;
    double prev_own_sim_s = -1.0;

    auto est_ptr = std::make_unique<EstimatedVesselState>();
    EstimatedVesselState last_estimate{};
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    auto own_pred_ptr = std::make_unique<VesselPredictionResult>();
    auto cv_ptr = std::make_unique<Trajectory120>();
    auto ctrv_ptr = std::make_unique<Trajectory120>();
    auto cacc_ptr = std::make_unique<Trajectory120>();
    auto phys_ptr = std::make_unique<Trajectory120>();

    while (!g_stop.load()) {
        next_tick += 100000000ULL;  // 10 Hz
        uint64_t t_cycle0 = platform::monotonic_now_ns();

        FaultControlState faults{};
        if (shm.ptr()) faults = shm.ptr()->fault_ctrl;
#ifdef NEREUS_PLATFORM_WINDOWS
        neural_cycle.begin_cycle();
#endif

        if (faults.reset_epoch != active_epoch) {
            active_epoch = faults.reset_epoch;
            ring.clear();
            tracker_ptr->reset();
            for (auto& tp : bundle_ptr->target_preds) tp = VesselPredictionResult{};
            prev_target_count = 0;
            last_estimate = EstimatedVesselState{};
            scheduler = RiskAdaptiveScheduler{};
            own_ood_abstain_latched = false;
            tier4_reenter_streak = 0;
            own_tier_switches = 0;
            prev_own_pred = VesselPredictionResult{};
            prev_own_sim_s = -1.0;
        }

        SchedulerPolicy pol = scheduler.policy();
        pol.adaptive_enabled = (faults.adaptive_scheduling_enabled != 0);
        scheduler.set_policy(pol);

        if (!est_cli.is_connected()) est_cli.connect("est_svc", 4);
        EstimatedVesselState& est = *est_ptr;
        est = EstimatedVesselState{};
        ipc::WireHeader est_hdr{};
        bool got_est = est_cli.send_receive(
            ipc::MsgType::ESTIMATED_STATE,
            static_cast<uint16_t>(ipc::ServiceId::PREDICTOR),
            cycle, nullptr, 0, est_hdr, &est, sizeof(est), 18
        );
        if (got_est && est_hdr.msg_type == static_cast<uint16_t>(ipc::MsgType::ESTIMATED_STATE) &&
            est_hdr.seq == cycle && est_hdr.payload_bytes == sizeof(est)) {
            last_estimate = est;
        } else {
            est = last_estimate;
            got_est = (est.initialized != 0);
        }

        TelemetrySnapshot& snap = *snap_ptr;
        snap = TelemetrySnapshot{};
        const bool got_telemetry = shm.ptr() &&
            ipc::read_snapshot(shm.ptr()->seq, shm.ptr()->latest_telemetry, snap);
        if (!got_telemetry) snap = TelemetrySnapshot{};

        CausalSample live_sample{};
        const uint64_t sample_now = platform::monotonic_now_ns();
        const bool same_epoch = got_telemetry && est.reset_epoch == active_epoch && snap.reset_epoch == active_epoch;
        const bool inputs_stale = got_est && est.initialized && same_epoch &&
            (!live_timestamp_is_fresh(est.monotonic_ns, sample_now) ||
             !live_timestamp_is_fresh(snap.monotonic_ns, sample_now));
        const bool have_live = got_est && est.initialized && same_epoch && !inputs_stale;
        if (have_live) {
            live_sample = CausalSample{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            };
            ring.push(live_sample);
        }

        if (faults.cpu_stress_active) {
            double acc = 0.0;
            for (int k = 0; k < 2500000; ++k) {
                acc += std::sin(static_cast<double>(k) * 0.0001) * std::cos(static_cast<double>(k) * 0.0002);
            }
            cpu_burn_sink += acc * 1e-12;
        }

        VesselPredictionResult& own_pred = *own_pred_ptr;
        own_pred = VesselPredictionResult{};
        if (inputs_stale) own_pred.validity_bits |= ValidityBit::STALE_OUTPUT;
        bundle_ptr->has_layer_trajs = 0;
        bundle_ptr->has_plan_cond_traj = 0;
        const bool built_window = have_live &&
            ring.build_window(mcfg.vessel, {est.state9[6], est.state9[7], est.state9[8]}, *win_ptr, &live_sample);
        if (built_window) {
            if (snap.operational_plan_valid && faults.enable_plan_conditioned_preview) {
                win_ptr->has_operational_plan = true;
                win_ptr->operational_controls = snap.operational_plan;
            }
            Trajectory120& cv = *cv_ptr;
            Trajectory120& ctrv = *ctrv_ptr;
            Trajectory120& cacc = *cacc_ptr;
            Trajectory120& phys = *phys_ptr;
            cv = predictor.run_const_vel(*win_ptr);
            ctrv = predictor.run_ctrv(*win_ptr);
            cacc = predictor.run_const_accel(*win_ptr);
            phys = predictor.run_pure_physics(*win_ptr, false, nullptr);
            bundle_ptr->own_cv_traj = cv;
            bundle_ptr->own_ctrv_traj = ctrv;
            bundle_ptr->own_physics_traj = phys;
            bundle_ptr->own_hybrid_raw_traj = phys;
            bundle_ptr->has_layer_trajs = 1;

#ifdef NEREUS_PLATFORM_WINDOWS
            const bool neural_ok = shm.ptr() && neural_cycle.infer(*shm.ptr(), *win_ptr, active_epoch,
                est.monotonic_ns, snap.monotonic_ns, cycle, next_tick, faults.neural_fault != 0,
                faults.cpu_stress_active != 0, *req_ptr, *resp_ptr);
#else
            bool neural_ok = false;
            if (!faults.neural_fault) {
                if (!neural_cli.is_connected()) neural_cli.connect("neural_svc", 15);
                if (neural_cli.is_connected()) {
                    req_ptr->seq = cycle;
                    // Run full 3-seed ensemble normally; fast single-seed only under sustained stress load
                    req_ptr->fast_single_seed = faults.cpu_stress_active ? 1 : 0;
                    req_ptr->window = *win_ptr;
                    ipc::WireHeader nh{};
                    bool rpc_ok = neural_cli.send_receive(
                        ipc::MsgType::NEURAL_INFER_REQ,
                        static_cast<uint16_t>(ipc::ServiceId::PREDICTOR),
                        cycle, req_ptr.get(), sizeof(*req_ptr), nh, resp_ptr.get(), sizeof(*resp_ptr), 28
                    );
                    if (rpc_ok && ipc::valid_neural_reply(nh, *resp_ptr, cycle)) {
                        neural_ok = true;
                    }
                }
            }
#endif

            if (neural_ok) {
                // Hysteresis on OOD abstention so borderline values never chatter TIER4 <-> TIER3
                bool raw_abstain = (resp_ptr->ood_abstain != 0) || (resp_ptr->ood_gate < 0.05);
                if (raw_abstain) {
                    own_ood_abstain_latched = true;
                    tier4_reenter_streak = 0;
                } else if (own_ood_abstain_latched) {
                    if (resp_ptr->ood_gate >= 0.15) ++tier4_reenter_streak;
                    else tier4_reenter_streak = 0;
                    if (tier4_reenter_streak >= 5) own_ood_abstain_latched = false;
                }

                bundle_ptr->own_hybrid_raw_traj = resp_ptr->a5_traj;
                if (resp_ptr->e4_op_used) {
                    bundle_ptr->own_plan_cond_traj = resp_ptr->e4_op_traj;
                    bundle_ptr->has_plan_cond_traj = 1;
                }
                const char* exec_name = "Open_Baseline_PH_B3";
                if (resp_ptr->c4_used) {
                    exec_name = resp_ptr->ens3_used ? "GRIFFITH_B3_Causal_Ens3" : "GRIFFITH_B3_Causal_C4_TCN";
                }
                own_pred = predictor.assemble_from_components(
                    est, *win_ptr, *cv_ptr, *ctrv_ptr, *cacc_ptr, *phys_ptr,
                    resp_ptr->a5_relax_traj, resp_ptr->a5_traj,
                    resp_ptr->b3_weights, &resp_ptr->het_cov,
                    resp_ptr->ood_dk, resp_ptr->ood_gate, own_ood_abstain_latched, 0u,
                    resp_ptr->c4_used ? &resp_ptr->c4_fc4 : nullptr,
                    resp_ptr->c4_used ? &resp_ptr->steering_intent : nullptr,
                    exec_name
                );
#ifndef NEREUS_PLATFORM_WINDOWS
                if (shm.ptr() && own_pred.valid &&
                    own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3) {
                    shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].valid_output_ns =
                        platform::monotonic_now_ns();
                }
#endif
            } else {
                tier4_reenter_streak = 0;
                own_pred = predictor.predict_ownship(
                    est, *win_ptr, PredictionTier::TIER3_CALIBRATED_PHYSICS, false,
                    ValidityBit::NEURAL_SERVICE_DOWN
                );
#ifdef NEREUS_PLATFORM_WINDOWS
                std::snprintf(own_pred.degradation_reason, sizeof(own_pred.degradation_reason),
                              "%s", ipc::neural_reason_name(neural_cycle.metrics.reason));
                if (!mcfg.loaded_from_file) {
                    constexpr char default_physics[] = "Default_Physics_IMEX";
                    own_pred.validity_bits |= ValidityBit::UNCALIBRATED_VESSEL;
                    std::strcpy(own_pred.executed_model, default_physics);
                    std::strcpy(own_pred.actual_contributing_model, default_physics);
                    std::strcpy(own_pred.fallback_model, default_physics);
                }
#endif
            }
        } else if (have_live) {
            NeuralInputWindow& w_tmp = *win_ptr;
            w_tmp = NeuralInputWindow{};
            w_tmp.x0 = {est.state9[0], est.state9[1], est.state9[2], est.state9[3], est.state9[4], est.state9[5]};
            auto v_en = body_to_earth_vel({est.state9[3], est.state9[4]}, est.state9[2]);
            w_tmp.ve0_fd = v_en[0]; w_tmp.vn0_fd = v_en[1];
            own_pred = predictor.predict_ownship(est, w_tmp, PredictionTier::TIER1_KINEMATIC_CTRV, false);
        }

        ++pred_seq_counter;
        own_pred.prediction_seq = pred_seq_counter;
        own_pred.issued_sim_time_s = est.sim_time_s;
        own_pred.freshness_age_s = 0.0;
        own_pred.eval_cadence_hz = 10.0;

        if (cycle > 0 && own_pred.tier_used != prev_own_tier) ++own_tier_switches;
        prev_own_tier = own_pred.tier_used;

        double cont_rmse = 0.0;
        double overall_cont_rmse = 0.0;
        if (prev_own_pred.valid && own_pred.valid &&
            prev_own_sim_s >= 0.0 && est.sim_time_s > prev_own_sim_s) {
            overall_cont_rmse = TrajectoryPredictor::trajectory_continuity_rmse_m(
                prev_own_pred, est.sim_time_s - prev_own_sim_s, own_pred
            );
            if (prev_own_pred.tier_used == own_pred.tier_used) {
                cont_rmse = overall_cont_rmse;
            }
        }
        if (epoch_trace && active_epoch > 1 && (!have_live || est.sim_time_s <= 6.0)) {
            epoch_trace << active_epoch << ',' << cycle << ',' << platform::monotonic_now_ns()
                << ',' << snap.reset_epoch << ',' << snap.tick_seq << ',' << snap.monotonic_ns
                << ',' << est.reset_epoch << ',' << est.tick_seq << ',' << est.monotonic_ns
                << ',' << est.sim_time_s << ',' << ring.size() << ',' << int(own_pred.tier_used)
                << ',' << own_pred.validity_bits << ',' << cont_rmse << ',' << overall_cont_rmse;
            for (double value : est.state9) epoch_trace << ',' << value;
            epoch_trace << ',' << win_ptr->ve0_fd << ',' << win_ptr->vn0_fd << ',' << own_pred.ood_gate
                << ',' << own_pred.b3_model_shares[0] << ',' << own_pred.b3_model_shares[1]
                << ',' << own_pred.b3_model_shares[3] << ',' << own_pred.b3_model_shares[4]
                << ',' << own_pred.trajectory[59 * 6] << ',' << own_pred.trajectory[59 * 6 + 1]
                << ',' << bundle_ptr->own_hybrid_raw_traj[59 * 6] << ',' << bundle_ptr->own_hybrid_raw_traj[59 * 6 + 1]
                << ',' << resp_ptr->c4_fc4[59 * 4 + 1] << ',' << resp_ptr->c4_fc4[59 * 4 + 2]
                << ',' << built_window << ',' << (built_window ? est.sim_time_s - ring.oldest_time_s() : 0.0)
                << ',' << win_ptr->ve0_acc << ',' << win_ptr->vn0_acc << ',' << win_ptr->ax0 << ',' << win_ptr->ay0
                << ',' << win_ptr->ar0_abs << ',' << win_ptr->backtest_err << ',' << own_pred.ood_dk
                << ',' << win_ptr->wind_valid;
            for (double value : win_ptr->ctrl0) epoch_trace << ',' << value;
            epoch_trace << '\n';
            epoch_trace.flush();
        }
        prev_own_pred = own_pred;
        prev_own_sim_s = est.sim_time_s;

        // Read coherent collision risks for risk-adaptive scheduling
        if (shm.ptr() && ipc::read_snapshot(shm.ptr()->risk_seq, shm.ptr()->latest_risks, *risk_snapshot) &&
            risk_snapshot->reset_epoch == active_epoch &&
            live_timestamp_is_fresh(risk_snapshot->monotonic_ns, platform::monotonic_now_ns())) {
            scheduler.update_risks(risk_snapshot->risks,
                std::min<uint32_t>(risk_snapshot->target_count, kMaxVessels));
        }

        // Skip publishing cross-epoch transitional bundles while telemetry/estimator catch up to active_epoch
        if (have_live || inputs_stale || !got_est || !est.initialized) {
            bundle_ptr->tick_seq = have_live ? est.tick_seq : 0;
            bundle_ptr->prediction_seq = pred_seq_counter;
            bundle_ptr->reset_epoch = have_live ? est.reset_epoch : active_epoch;
            bundle_ptr->sim_time_s = have_live ? est.sim_time_s : 0.0;
            bundle_ptr->nav_mode = snap.nav_mode;
            bundle_ptr->visibility = snap.visibility;
            bundle_ptr->waterway = snap.waterway;
            bundle_ptr->route_progress = snap.route_progress;
            bundle_ptr->current_en = snap.current_en;
            bundle_ptr->own_truth = snap.own_truth;
            bundle_ptr->control_leg = snap.control_leg;
            bundle_ptr->continuity_rmse_m = cont_rmse;
            bundle_ptr->overall_continuity_rmse_m = overall_cont_rmse;
            bundle_ptr->raw_gnss_valid = snap.gnss_pos.valid;
            if (snap.gnss_pos.valid) {
                bundle_ptr->raw_gnss_pos = {snap.gnss_pos.value[0], snap.gnss_pos.value[1]};
            }
            bundle_ptr->own_est = est;
            bundle_ptr->own_pred = own_pred;
            bundle_ptr->env_preset = snap.env_preset;
            bundle_ptr->world_seed = snap.world_seed;
            bundle_ptr->simulated_vessel_count = snap.simulated_vessel_count;
            bundle_ptr->tracked_vessel_count = snap.tracked_vessel_count;
            bundle_ptr->mmg_active_count = snap.mmg_active_count;
            bundle_ptr->swarm_active_count = snap.swarm_active_count;
            bundle_ptr->spawn_events_total = snap.spawn_events_total;
            bundle_ptr->despawn_events_total = snap.despawn_events_total;
            bundle_ptr->director_encounters_total = snap.director_encounters_total;
            bundle_ptr->bg_marker_count = std::min<uint32_t>(snap.bg_marker_count, static_cast<uint32_t>(kMaxBgMarkers));
            for (uint32_t bm = 0; bm < bundle_ptr->bg_marker_count; ++bm) {
                bundle_ptr->bg_markers[bm] = snap.bg_markers[bm];
            }
            bundle_ptr->target_count = have_live ? std::min<uint32_t>(snap.traffic_count, kMaxVessels) : 0U;

            if (have_live) {
                tracker_ptr->smooth_targets(
                    active_epoch, est.sim_time_s, snap.traffic, bundle_ptr->targets, bundle_ptr->target_count
                );
            }

            prev_id_map.clear();
            for (uint32_t pj = 0; pj < prev_target_count; ++pj) {
                if (prev_targets[pj].valid) {
                    prev_id_map.emplace_back(prev_targets[pj].vessel_id, pj);
                }
            }
            std::sort(prev_id_map.begin(), prev_id_map.end(), [](const auto& a, const auto& b) {
                return a.first < b.first;
            });

            bool any_shed = false;
            uint32_t neural_eval_cnt = (own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3) ? 1U : 0U;
            for (uint32_t i = 0; i < bundle_ptr->target_count; ++i) {
                const auto& tv = bundle_ptr->targets[i];
                double elapsed_us = static_cast<double>(platform::monotonic_now_ns() - t_cycle0) / 1000.0;
                auto dec = scheduler.plan_target(tv.vessel_id, cycle, elapsed_us);
                if (dec.deadline_shed) any_shed = true;
                double cadence = cadence_hz_for_risk(dec.effective_risk, faults.adaptive_scheduling_enabled != 0);

                const VesselPredictionResult* prev_tp_ptr = nullptr;
                auto it = std::lower_bound(prev_id_map.begin(), prev_id_map.end(), tv.vessel_id,
                                           [](const auto& kv, uint32_t vid) { return kv.first < vid; });
                if (it != prev_id_map.end() && it->first == tv.vessel_id) {
                    prev_tp_ptr = &prev_targets[it->second];
                }
                bool cache_valid = (prev_tp_ptr != nullptr);
                if (dec.run_this_cycle || !cache_valid) {
                    bundle_ptr->target_preds[i] = predictor.predict_target(
                        tv, dec.fidelity, dec.effective_risk, est.sim_time_s, pred_seq_counter, cadence
                    );
                    scheduler.mark_updated(tv.vessel_id, cycle);
                } else {
                    // Smoothly time-shift & re-anchor cached prediction so low-rate targets NEVER stall/jump!
                    bundle_ptr->target_preds[i] = TrajectoryPredictor::advance_cached_prediction(
                        *prev_tp_ptr, tv, est.sim_time_s, dec.effective_risk, dec.fidelity, cadence
                    );
                }
                if (bundle_ptr->target_preds[i].tier_used == PredictionTier::TIER4_HYBRID_PH_V3) ++neural_eval_cnt;
            }
            bundle_ptr->neural_active_count = neural_eval_cnt;
            prev_target_count = bundle_ptr->target_count;
            std::copy_n(bundle_ptr->target_preds, prev_target_count, prev_targets.get());
            if (any_shed) bundle_ptr->own_pred.validity_bits |= ValidityBit::DEADLINE_SHEDDING;
            bundle_ptr->tier_switch_count = own_tier_switches + scheduler.tier_switch_count();

            double cycle_us = static_cast<double>(platform::monotonic_now_ns() - t_cycle0) / 1000.0;
            hist.record_us(cycle_us);
            bundle_ptr->cycle_timing = hist.compute_stats(100000.0, 10);
            bundle_ptr->monotonic_ns = platform::monotonic_now_ns();

            if (shm.ptr()
#ifdef NEREUS_PLATFORM_WINDOWS
                && shm.ptr()->fault_ctrl.reset_epoch == active_epoch
#endif
            ) {
                ipc::publish_snapshot(shm.ptr()->pred_seq, shm.ptr()->latest_predictions, *bundle_ptr);
#ifdef NEREUS_PLATFORM_WINDOWS
                neural_cycle.report_prediction(own_pred, *resp_ptr, bundle_ptr->monotonic_ns);
                if (own_pred.valid && own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3) {
                    shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].valid_output_ns =
                        bundle_ptr->monotonic_ns;
                }
#endif
                if (have_live) {
                    shm.ptr()->resource_status.publish({bundle_ptr->tick_seq, est.monotonic_ns, bundle_ptr->sim_time_s,
                        bundle_ptr->target_count, faults.gnss_denied, faults.neural_fault, bundle_ptr->cycle_timing.p99_us});
                }
            }
        } else {
            double cycle_us = static_cast<double>(platform::monotonic_now_ns() - t_cycle0) / 1000.0;
            hist.record_us(cycle_us);
            bundle_ptr->cycle_timing = hist.compute_stats(100000.0, 10);
            bundle_ptr->monotonic_ns = platform::monotonic_now_ns();
        }

        if (shm.ptr()) {
#ifdef NEREUS_PLATFORM_WINDOWS
            shm.ptr()->neural_metrics.publish(neural_cycle.metrics);
#endif
            if (!have_live) shm.ptr()->resource_status.publish({});
            auto& hb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::PREDICTOR)];
            hb.service_id = static_cast<uint8_t>(ipc::ServiceId::PREDICTOR);
            hb.healthy = 1;
            hb.service_ready = 1;
            hb.service_ready_ns = ready_ns;
            if (own_pred.valid) hb.valid_output_ns = bundle_ptr->monotonic_ns;
            hb.degraded = (bundle_ptr->own_pred.validity_bits != 0) ? 1 : 0;
            hb.pid = platform::current_pid();
            hb.cycles_completed = cycle + 1;
            hb.timing = bundle_ptr->cycle_timing;
        }

        ++cycle;
        platform::sleep_until_ns(next_tick);
    }

    (void)cpu_burn_sink;
    return 0;
}
