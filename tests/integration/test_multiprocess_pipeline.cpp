#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"
#include "nereus_rt/route.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#ifndef _WIN32
#include <signal.h>
#endif
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

#define NRT_CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "CHECK FAILED at line " << __LINE__ << ": " #cond "\n"; \
        return 1; \
    } \
} while (0)

using namespace nereus_rt;
namespace fs = std::filesystem;

int main(int argc, char** argv) {
    std::string bin_dir = (argc >= 2) ? argv[1] : fs::path(argv[0]).parent_path().string();
    std::string root_dir = fs::path(bin_dir).parent_path().parent_path().string();
    if (!fs::exists(fs::path(root_dir) / "models/nereus_griffith.nrtw")) {
        root_dir = ".";
    }

#ifdef _WIN32
    std::string sup_exe = (fs::path(bin_dir) / "nereus_supervisor.exe").string();
#else
    std::string sup_exe = (fs::path(bin_dir) / "nereus_supervisor").string();
#endif

    std::string ns_val = "it_" + std::to_string(platform::current_pid());
#ifdef _WIN32
    _putenv_s("NEREUS_RT_NS", ns_val.c_str());
#else
    setenv("NEREUS_RT_NS", ns_val.c_str(), 1);
#endif

    platform::ChildProcessHandle sup;
    std::string args = "--no-http --duration 14 --asset-root \"" + root_dir + "\" --targets 6";
    std::cout << "Spawning: " << sup_exe << " " << args << std::endl;
    NRT_CHECK(platform::spawn_service_process(sup_exe, args, sup));

    platform::SharedStateRegion shm;
    bool opened = false;
    for (int i = 0; i < 60; ++i) {
        platform::sleep_ms(50);
        if (shm.open_or_create("state", false)) {
            opened = true;
            break;
        }
    }
    NRT_CHECK(opened && shm.ptr() != nullptr);

    bool pipeline_ready = false;
    int tier4_steady = 0;
    uint64_t last_pred_seq = 0;
    auto pred_snap = std::make_unique<ipc::PredictionBundle>();
    auto risk_snap = std::make_unique<ipc::CollisionRiskBundle>();
    for (int i = 0; i < 140; ++i) {
        platform::sleep_ms(50);
        const auto* s = shm.ptr();
        if (!ipc::read_snapshot(s->pred_seq, s->latest_predictions, *pred_snap) ||
            !ipc::read_snapshot(s->risk_seq, s->latest_risks, *risk_snap)) continue;
        bool healthy_tier4 = (
            pred_snap->tick_seq > 20 &&
            pred_snap->own_pred.valid &&
            risk_snap->target_count == 6 &&
            pred_snap->own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3 &&
            pred_snap->own_pred.ood_gate > 0.70 &&
            pred_snap->own_pred.validity_bits == 0
        );
        if (healthy_tier4) {
            if (pred_snap->prediction_seq != last_pred_seq) {
                last_pred_seq = pred_snap->prediction_seq;
                ++tier4_steady;
            }
            if (tier4_steady >= 8) {
                pipeline_ready = true;
                break;
            }
        } else {
            tier4_steady = 0;
        }
    }
    if (!pipeline_ready) {
        const auto* s = shm.ptr();
        std::cerr << "Pipeline not ready: tick=" << pred_snap->tick_seq
                  << " own_valid=" << static_cast<int>(pred_snap->own_pred.valid)
                  << " tier=" << static_cast<int>(pred_snap->own_pred.tier_used)
                  << " ood_gate=" << pred_snap->own_pred.ood_gate
                  << " val_bits=" << pred_snap->own_pred.validity_bits
                  << " rej=" << pred_snap->own_est.health.gnss_rejected_count
                  << " d=[" << pred_snap->own_est.state9[6] << "," << pred_snap->own_est.state9[7] << "," << pred_snap->own_est.state9[8] << "]"
                  << " risks=" << risk_snap->target_count
                  << " tele_cyc=" << s->heartbeats[1].cycles_completed
                  << " est_cyc=" << s->heartbeats[2].cycles_completed
                  << " neu_cyc=" << s->heartbeats[3].cycles_completed
                  << " pred_cyc=" << s->heartbeats[4].cycles_completed
                  << " col_cyc=" << s->heartbeats[5].cycles_completed
                  << "\n";
    }
    NRT_CHECK(pipeline_ready);
    NRT_CHECK(pred_snap->own_est.health.gnss_rejected_count == 0);
    NRT_CHECK(std::abs(pred_snap->own_est.state9[6]) < 5.0e4);
    NRT_CHECK(std::abs(pred_snap->own_est.state9[8]) < 5.0e5);
    NRT_CHECK(std::abs(pred_snap->own_est.state9[5]) < 0.025);
    NRT_CHECK(pred_snap->nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE);
    NRT_CHECK(shm.ptr()->fault_ctrl.helmfish_eco_enabled == 1);
    NRT_CHECK(shm.ptr()->fault_ctrl.helmfish_profile == SearchProfile::AUTO);
    HelmfishWorkStatus startup_work;
    NRT_CHECK(shm.ptr()->helmfish_work.read(startup_work));
    NRT_CHECK(startup_work.enabled == 1 && startup_work.searches_executed > 0 && startup_work.active == 0);
    NRT_CHECK(pred_snap->route_progress.route_progress_frac > 0.0);
    NRT_CHECK(pred_snap->continuity_rmse_m < 8.0);
    NRT_CHECK(risk_snap->risk_oscillation_count <= 2);
    NRT_CHECK(shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].service_ready == 1);

    std::cout << "Integration 6-process Epoch 1 PASSED on " << platform::runtime_platform_name()
              << " tick=" << pred_snap->tick_seq
              << " ood_gate=" << pred_snap->own_pred.ood_gate
              << " rej=" << pred_snap->own_est.health.gnss_rejected_count
              << " cont_rmse=" << pred_snap->continuity_rmse_m << " m"
              << " route_pct=" << (pred_snap->route_progress.route_progress_frac * 100.0) << "%"
              << " targets=" << risk_snap->target_count
              << " top_cpa=" << risk_snap->risks[0].nonlinear_cpa_m << " m"
              << " p99_us=" << pred_snap->cycle_timing.p99_us << " us\n";

    // Epoch 2 live scenario reset + Experimental Avoidance restoration check
    {
        auto* ms = shm.ptr();
        ms->route_plan = RoutePlanner::build_preset_route("crossing_lanes");
        std::snprintf(ms->fault_ctrl.scenario_name, sizeof(ms->fault_ctrl.scenario_name), "crossing_lanes");
        ms->fault_ctrl.nav_mode = NavOperatingMode::EXPERIMENTAL_AVOIDANCE;
        ms->fault_ctrl.enable_plan_conditioned_preview = 1;
        ms->fault_ctrl.route_edit_seq += 1;
        ms->fault_ctrl.reset_epoch = 2;
    }

    bool ep2_ready = false;
    int ep2_steady = 0;
    uint64_t ep2_last_seq = 0;
    for (int i = 0; i < 140; ++i) {
        platform::sleep_ms(50);
        const auto* s = shm.ptr();
        if (!ipc::read_snapshot(s->pred_seq, s->latest_predictions, *pred_snap)) continue;
        bool ok2 = (
            pred_snap->reset_epoch == 2 &&
            pred_snap->tick_seq > 12 &&
            pred_snap->own_pred.valid &&
            pred_snap->own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3 &&
            pred_snap->own_pred.ood_gate > 0.70 &&
            pred_snap->nav_mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE &&
            pred_snap->has_plan_cond_traj == 1
        );
        if (ok2) {
            if (pred_snap->prediction_seq != ep2_last_seq) {
                ep2_last_seq = pred_snap->prediction_seq;
                ++ep2_steady;
            }
            if (ep2_steady >= 5) {
                ep2_ready = true;
                break;
            }
        } else {
            ep2_steady = 0;
        }
    }
    if (!ep2_ready) {
        const auto* s = shm.ptr();
        std::cerr << "Epoch 2 not ready: epoch=" << pred_snap->reset_epoch
                  << " tick=" << pred_snap->tick_seq
                  << " own_valid=" << static_cast<int>(pred_snap->own_pred.valid)
                  << " tier=" << static_cast<int>(pred_snap->own_pred.tier_used)
                  << " ood_gate=" << pred_snap->own_pred.ood_gate
                  << " ood_dk=" << pred_snap->own_pred.ood_dk
                  << " ood_abs=" << static_cast<int>(pred_snap->own_pred.ood_abstain)
                  << " val_bits=" << pred_snap->own_pred.validity_bits
                  << " reason=" << pred_snap->own_pred.degradation_reason
                  << " state9=[" << pred_snap->own_est.state9[2] << "," << pred_snap->own_est.state9[3]
                  << "," << pred_snap->own_est.state9[4] << "," << pred_snap->own_est.state9[5] << "]"
                  << " ctrl=[" << pred_snap->own_est.actuators[0] << "," << pred_snap->own_est.actuators[1]
                  << "," << pred_snap->own_est.actuators[2] << "," << pred_snap->own_est.actuators[3] << "]"
                  << " nav_mode=" << static_cast<int>(pred_snap->nav_mode)
                  << " has_plan_cond=" << static_cast<int>(pred_snap->has_plan_cond_traj)
                  << " est_rej=" << pred_snap->own_est.health.gnss_rejected_count
                  << " op_valid=" << static_cast<int>(s->latest_telemetry.operational_plan_valid)
                  << " avoid_exp=" << static_cast<int>(s->latest_avoidance_plan.experimental_enabled)
                  << " avoid_state=" << static_cast<int>(s->latest_avoidance_plan.avoidance_state)
                  << " avoid_hdg=" << s->latest_avoidance_plan.cmd_heading_rad
                  << " avoid_spd=" << s->latest_avoidance_plan.cmd_speed_mps
                  << " avoid_epoch=" << s->latest_avoidance_plan.reset_epoch
                  << " ep2_steady=" << ep2_steady << "\n";
    }
    NRT_CHECK(ep2_ready);
    if (!(pred_snap->continuity_rmse_m < 10.0)) {
        std::cerr << "Epoch 2 continuity: rmse_m=" << pred_snap->continuity_rmse_m
                  << " overall_rmse_m=" << pred_snap->overall_continuity_rmse_m
                  << " tick=" << pred_snap->tick_seq
                  << " prediction_seq=" << pred_snap->prediction_seq
                  << " estimate_time_s=" << pred_snap->own_est.sim_time_s
                  << " executed_model=" << pred_snap->own_pred.executed_model << '\n';
    }
    NRT_CHECK(pred_snap->continuity_rmse_m < 10.0);
    NRT_CHECK(pred_snap->own_est.health.gnss_rejected_count == 0);
    NRT_CHECK(shm.ptr()->latest_avoidance_plan.experimental_enabled == 1);
    NRT_CHECK(shm.ptr()->latest_avoidance_plan.snapshot_valid == 1);
    NRT_CHECK(shm.ptr()->latest_avoidance_plan.reset_epoch == 2);
    NRT_CHECK(shm.ptr()->latest_avoidance_plan.state_snapshot_id > 0);
    NRT_CHECK((shm.ptr()->avoid_seq & 1ULL) == 0ULL);

    std::cout << "Integration Epoch 2 scenario-reset + experimental PASSED: epoch=" << pred_snap->reset_epoch
              << " tick=" << pred_snap->tick_seq
              << " tier=" << static_cast<int>(pred_snap->own_pred.tier_used)
              << " ood_gate=" << pred_snap->own_pred.ood_gate
              << " cont_rmse=" << pred_snap->continuity_rmse_m << " m\n";

#ifndef _WIN32
    if (sup.pid > 0 && platform::is_process_alive(sup)) {
        kill(static_cast<pid_t>(sup.pid), SIGTERM);
    }
#endif
    for (int i = 0; i < 90 && platform::is_process_alive(sup); ++i) platform::sleep_ms(100);
    if (platform::is_process_alive(sup)) platform::terminate_process_hard(sup);
    platform::close_process_handle(sup);
    shm.close();
    return 0;
}
