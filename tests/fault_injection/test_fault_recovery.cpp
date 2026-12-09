#include "nereus_rt/ipc.hpp"
#include "nereus_rt/platform.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <signal.h>
#endif

#include <cstdlib>
#include <filesystem>
#include <iostream>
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

    std::string ns_val = "ft_" + std::to_string(platform::current_pid());
#ifdef _WIN32
    _putenv_s("NEREUS_RT_NS", ns_val.c_str());
#else
    setenv("NEREUS_RT_NS", ns_val.c_str(), 1);
#endif

    platform::ChildProcessHandle sup;
    std::string args = "--no-http --duration 12 --asset-root \"" + root_dir + "\" --targets 6";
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

    // 1. Wait for nominal TIER4 Hybrid V3 execution
    bool hybrid_ok = false;
    for (int i = 0; i < 100; ++i) {
        platform::sleep_ms(50);
        if (shm.ptr()->latest_predictions.own_pred.tier_used == PredictionTier::TIER4_HYBRID_PH_V3 &&
            shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].pid > 0) {
            hybrid_ok = true;
            break;
        }
    }
    NRT_CHECK(hybrid_ok);

    // 2. Hard-kill neural worker PID (real OS process termination!) & verify watchdog respawn + fallback
    uint32_t old_neural_pid = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].pid;
    uint64_t t_kill = platform::monotonic_now_ns();
#ifdef _WIN32
    HANDLE h_victim = OpenProcess(PROCESS_TERMINATE, FALSE, static_cast<DWORD>(old_neural_pid));
    NRT_CHECK(h_victim != nullptr);
    NRT_CHECK(TerminateProcess(h_victim, 9) != 0);
    CloseHandle(h_victim);
#else
    NRT_CHECK(kill(static_cast<pid_t>(old_neural_pid), SIGKILL) == 0);
#endif

    // Verify new PID spawned by supervisor watchdog
    bool respawned = false;
    uint32_t new_neural_pid = old_neural_pid;
    double respawn_ms = 0.0;
    for (int i = 0; i < 80; ++i) {
        platform::sleep_ms(25);
        uint32_t cur_pid = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)].pid;
        if (cur_pid != 0 && cur_pid != old_neural_pid) {
            respawned = true;
            new_neural_pid = cur_pid;
            respawn_ms = static_cast<double>(platform::monotonic_now_ns() - t_kill) / 1e6;
            break;
        }
    }
    NRT_CHECK(respawned);

    // 3. Also verify explicit neural fault flag -> TIER3 fallback -> seamless restoration to TIER4
    shm.ptr()->fault_ctrl.neural_fault = 1;
    bool saw_fallback = false;
    for (int i = 0; i < 40; ++i) {
        platform::sleep_ms(50);
        const auto& op = shm.ptr()->latest_predictions.own_pred;
        if (op.tier_used == PredictionTier::TIER3_CALIBRATED_PHYSICS &&
            (op.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) != 0) {
            saw_fallback = true;
            break;
        }
    }
    NRT_CHECK(saw_fallback);
    shm.ptr()->fault_ctrl.neural_fault = 0;

    bool restored = false;
    for (int i = 0; i < 60; ++i) {
        platform::sleep_ms(50);
        const auto& op = shm.ptr()->latest_predictions.own_pred;
        if (op.tier_used == PredictionTier::TIER4_HYBRID_PH_V3 &&
            (op.validity_bits & ValidityBit::NEURAL_SERVICE_DOWN) == 0) {
            restored = true;
            break;
        }
    }
    NRT_CHECK(restored);

    // Verify distinct readiness & valid hybrid output restoration timestamps after respawn
    bool valid_restored = false;
    for (int i = 0; i < 60; ++i) {
        platform::sleep_ms(25);
        const auto& nhb = shm.ptr()->heartbeats[static_cast<int>(ipc::ServiceId::NEURAL)];
        if (nhb.pid == new_neural_pid && nhb.service_ready == 1 && nhb.valid_output_ns > t_kill) {
            valid_restored = true;
            break;
        }
    }
    NRT_CHECK(valid_restored);

    // 4. Inject GNSS denial & verify GNSS_UNAVAILABLE validity bit + uncertainty inflation
    double unc_before = shm.ptr()->latest_predictions.own_est.uncertainty_scale;
    shm.ptr()->fault_ctrl.gnss_denied = 1;
    bool gnss_lost_flagged = false;
    for (int i = 0; i < 80; ++i) {
        platform::sleep_ms(50);
        const auto& est = shm.ptr()->latest_predictions.own_est;
        if (est.health.gnss_denied_mode && est.uncertainty_scale > unc_before) {
            gnss_lost_flagged = true;
            break;
        }
    }
    NRT_CHECK(gnss_lost_flagged);
    shm.ptr()->fault_ctrl.gnss_denied = 0;

    // 5. Inject GNSS spoofing -> verify quarantine -> clear -> verify recovery
    shm.ptr()->fault_ctrl.gnss_corrupted = 1;
    bool spoof_quarantined = false;
    for (int i = 0; i < 60; ++i) {
        platform::sleep_ms(50);
        if (shm.ptr()->latest_predictions.own_est.health.gnss_corrupted_active) {
            spoof_quarantined = true;
            break;
        }
    }
    NRT_CHECK(spoof_quarantined);
    shm.ptr()->fault_ctrl.gnss_corrupted = 0;
    bool spoof_cleared = false;
    for (int i = 0; i < 80; ++i) {
        platform::sleep_ms(50);
        const auto& est = shm.ptr()->latest_predictions.own_est;
        if (!est.health.gnss_corrupted_active && est.health.gnss_available) {
            spoof_cleared = true;
            break;
        }
    }
    NRT_CHECK(spoof_cleared);

    std::cout << "Fault-injection & OS-process-kill recovery PASSED (old_pid=" << old_neural_pid
              << " -> new_pid=" << new_neural_pid << ", respawn=" << respawn_ms
              << " ms, service_ready + TIER3 fallback + TIER4 restore + GNSS denial + spoof recovery verified)\n";

#ifndef _WIN32
    if (sup.pid > 0 && platform::is_process_alive(sup)) {
        kill(static_cast<pid_t>(sup.pid), SIGTERM);
    }
#endif
    for (int i = 0; i < 100 && platform::is_process_alive(sup); ++i) platform::sleep_ms(100);
    if (platform::is_process_alive(sup)) platform::terminate_process_hard(sup);
    platform::close_process_handle(sup);
    shm.close();
    return 0;
}
