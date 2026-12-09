#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace nereus_rt;

namespace {

#pragma pack(push, 1)
struct ParityRefRecord {
    float x0[6];
    float d0[3];
    float ctrl0[4];
    float wind_en[2];
    float wind_valid;
    float backtest_err;
    float ar0_abs;
    float ood_feats[12];
    float ms_fast[10 * 8];
    float ms_maneuver[30 * 8];
    float ms_momentum[30 * 8];
    float ms_persistent[60 * 8];
    float ms_avail[4];
    float nu_kin[300 * 3];
    float hist_seq[120 * 13];
    float vel_acc[6];  // ve0_fd, vn0_fd, ve0_acc, vn0_acc, ax0, ay0
    float py_a5_c4_rel[120 * 6];
    float py_a5_relax_rel[120 * 6];
    float py_b3_rel[120 * 6];
    float py_fc4[120 * 4];
    float py_cov[120 * 4];
};
#pragma pack(pop)

}  // namespace

int main(int argc, char** argv) {
    std::string nrtw_path, cfg_path, ref_path;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--nrtw" && i + 1 < argc) nrtw_path = argv[++i];
        else if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
        else if (a == "--ref" && i + 1 < argc) ref_path = argv[++i];
    }
    if (nrtw_path.empty() || cfg_path.empty() || ref_path.empty()) {
        std::cerr << "Usage: verify_n3_export --nrtw <path> --config <path> --ref <bin>\n";
        return 1;
    }

    RuntimeModelConfig cfg = RuntimeModelConfig::load_from_json_file(cfg_path);
    auto neural = std::make_unique<PhNeuralEngine>();
    if (!neural->initialize(nrtw_path, cfg)) {
        std::cerr << "Failed to initialize PhNeuralEngine from " << nrtw_path << "\n";
        return 1;
    }
    auto pred = std::make_unique<TrajectoryPredictor>();
    pred->configure(cfg, neural.get());

    std::ifstream ifs(ref_path, std::ios::binary);
    if (!ifs) {
        std::cerr << "Failed to open ref binary " << ref_path << "\n";
        return 1;
    }
    uint32_t count = 0;
    uint32_t rec_sz = 0;
    ifs.read(reinterpret_cast<char*>(&count), sizeof(count));
    ifs.read(reinterpret_cast<char*>(&rec_sz), sizeof(rec_sz));
    if (rec_sz != sizeof(ParityRefRecord)) {
        std::cerr << "Record size mismatch: file=" << rec_sz << " cpp=" << sizeof(ParityRefRecord) << "\n";
        return 1;
    }
    std::vector<ParityRefRecord> recs(count);
    ifs.read(reinterpret_cast<char*>(recs.data()), static_cast<std::streamsize>(count * sizeof(ParityRefRecord)));

    double max_pos_c4 = 0.0, max_pos_rel = 0.0, max_pos_b3 = 0.0, max_ctrl = 0.0, max_cov_rel = 0.0;
    double max_hdg_b3 = 0.0;
    auto t0 = std::chrono::steady_clock::now();

    for (uint32_t i = 0; i < count; ++i) {
        const auto& r = recs[i];
        auto win = std::make_unique<NeuralInputWindow>();
        for (int k = 0; k < 6; ++k) win->x0[k] = r.x0[k];
        for (int k = 0; k < 3; ++k) win->d0[k] = r.d0[k];
        for (int k = 0; k < 4; ++k) win->ctrl0[k] = r.ctrl0[k];
        for (int k = 0; k < 2; ++k) win->wind_en[k] = r.wind_en[k];
        win->wind_valid = r.wind_valid;
        win->backtest_err = r.backtest_err;
        win->ar0_abs = r.ar0_abs;
        for (int k = 0; k < 12; ++k) win->ood_feats[k] = r.ood_feats[k];
        std::copy(r.ms_fast, r.ms_fast + 80, win->ms_fast.begin());
        std::copy(r.ms_maneuver, r.ms_maneuver + 240, win->ms_maneuver.begin());
        std::copy(r.ms_momentum, r.ms_momentum + 240, win->ms_momentum.begin());
        std::copy(r.ms_persistent, r.ms_persistent + 480, win->ms_persistent.begin());
        for (int k = 0; k < 4; ++k) win->ms_avail[k] = r.ms_avail[k];
        win->nu_kin_steps = 300;
        for (int k = 0; k < 900; ++k) win->nu_kin[k] = r.nu_kin[k];
        std::copy(r.hist_seq, r.hist_seq + 120 * 13, win->hist_seq.begin());
        for (int k = 0; k < 13; ++k) win->hist_seq_last64[k] = r.hist_seq[119 * 13 + k];
        win->ve0_fd = r.vel_acc[0];
        win->vn0_fd = r.vel_acc[1];
        win->ve0_acc = r.vel_acc[2];
        win->vn0_acc = r.vel_acc[3];
        win->ax0 = r.vel_acc[4];
        win->ay0 = r.vel_acc[5];

        EstimatedVesselState est{};
        est.initialized = 1;
        est.darus_calibrated = 1;
        est.uncertainty_scale = 1.0;
        for (int k = 0; k < 6; ++k) est.state9[k] = win->x0[k];
        for (int k = 0; k < 3; ++k) est.state9[6 + k] = win->d0[k];
        est.actuators = win->ctrl0;
        est.wind_en = win->wind_en;
        est.wind_valid = (win->wind_valid > 0.5) ? 1 : 0;

        Controls120 fc4{};
        C4EventIntent ev{};
        if (!neural->run_c4_steering(*win, fc4, ev)) {
            std::cerr << "C4 missing in bundle!\n";
            return 2;
        }
        for (int s = 0; s < 120; ++s) {
            max_ctrl = std::max(max_ctrl, std::abs(fc4[s * 4 + 1] - r.py_fc4[s * 4 + 1]));
            max_ctrl = std::max(max_ctrl, std::abs(wrap_pi(fc4[s * 4 + 2] - r.py_fc4[s * 4 + 2])) * 10.0);
        }

        double dk = 0.0, gt = 1.0;
        bool abs_f = false, ens3 = false;
        Trajectory120 rel_t = pred->run_a5_hybrid_seed(0, *win, false, nullptr, dk, gt, abs_f, nullptr);
        Trajectory120 c4_t = pred->run_c4_ens3_hybrid(*win, fc4, false, dk, gt, abs_f, ens3);
        VesselPredictionResult vres = pred->predict_ownship(est, *win, PredictionTier::TIER4_HYBRID_PH_V3, true);

        for (int s = 0; s < 120; ++s) {
            double er_rel = std::hypot((rel_t[s * 6 + 0] - win->x0[0]) - r.py_a5_relax_rel[s * 6 + 0],
                                       (rel_t[s * 6 + 1] - win->x0[1]) - r.py_a5_relax_rel[s * 6 + 1]);
            double er_c4 = std::hypot((c4_t[s * 6 + 0] - win->x0[0]) - r.py_a5_c4_rel[s * 6 + 0],
                                      (c4_t[s * 6 + 1] - win->x0[1]) - r.py_a5_c4_rel[s * 6 + 1]);
            max_pos_rel = std::max(max_pos_rel, er_rel);
            max_pos_c4 = std::max(max_pos_c4, er_c4);
            if (!vres.ood_abstain && vres.ood_gate >= 0.05) {
                double er_b3 = std::hypot((vres.trajectory[s * 6 + 0] - win->x0[0]) - r.py_b3_rel[s * 6 + 0],
                                          (vres.trajectory[s * 6 + 1] - win->x0[1]) - r.py_b3_rel[s * 6 + 1]);
                double hd_b3 = std::abs(wrap_pi(vres.trajectory[s * 6 + 2] - r.py_b3_rel[s * 6 + 2])) * (180.0 / kPi);
                max_pos_b3 = std::max(max_pos_b3, er_b3);
                max_hdg_b3 = std::max(max_hdg_b3, hd_b3);
            }
        }
        // Check HetCov parity directly (matrix trace-normalized covariance element error)
        std::array<double, kHorizonSteps> psi_hat{};
        for (int s = 0; s < 120; ++s) psi_hat[s] = c4_t[s * 6 + 2];
        auto hf = build_hetero_features(win->hist_seq_last64, win->ood_feats, win->ctrl0, &fc4);
        auto cov = neural->run_het_cov(hf, psi_hat);
        for (int s = 0; s < 120; ++s) {
            double tr = std::max(1.0, static_cast<double>(r.py_cov[s * 4 + 0]) + static_cast<double>(r.py_cov[s * 4 + 3]));
            for (int k = 0; k < 4; ++k) {
                double diff = std::abs(cov[s * 4 + k] - r.py_cov[s * 4 + k]);
                max_cov_rel = std::max(max_cov_rel, diff / tr);
            }
        }
    }
    double total_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    auto t1 = std::chrono::steady_clock::now();
    for (uint32_t i = 0; i < count; ++i) {
        const auto& r = recs[i];
        auto win = std::make_unique<NeuralInputWindow>();
        for (int k = 0; k < 6; ++k) win->x0[k] = r.x0[k];
        for (int k = 0; k < 3; ++k) win->d0[k] = r.d0[k];
        for (int k = 0; k < 4; ++k) win->ctrl0[k] = r.ctrl0[k];
        for (int k = 0; k < 2; ++k) win->wind_en[k] = r.wind_en[k];
        win->wind_valid = r.wind_valid;
        win->backtest_err = r.backtest_err;
        win->ar0_abs = r.ar0_abs;
        for (int k = 0; k < 12; ++k) win->ood_feats[k] = r.ood_feats[k];
        std::copy(r.ms_fast, r.ms_fast + 80, win->ms_fast.begin());
        std::copy(r.ms_maneuver, r.ms_maneuver + 240, win->ms_maneuver.begin());
        std::copy(r.ms_momentum, r.ms_momentum + 240, win->ms_momentum.begin());
        std::copy(r.ms_persistent, r.ms_persistent + 480, win->ms_persistent.begin());
        for (int k = 0; k < 4; ++k) win->ms_avail[k] = r.ms_avail[k];
        win->nu_kin_steps = 300;
        for (int k = 0; k < 900; ++k) win->nu_kin[k] = r.nu_kin[k];
        std::copy(r.hist_seq, r.hist_seq + 120 * 13, win->hist_seq.begin());
        for (int k = 0; k < 13; ++k) win->hist_seq_last64[k] = r.hist_seq[119 * 13 + k];
        win->ve0_fd = r.vel_acc[0];
        win->vn0_fd = r.vel_acc[1];
        win->ve0_acc = r.vel_acc[2];
        win->vn0_acc = r.vel_acc[3];
        win->ax0 = r.vel_acc[4];
        win->ay0 = r.vel_acc[5];
        EstimatedVesselState est{};
        est.initialized = 1; est.darus_calibrated = 1; est.uncertainty_scale = 1.0;
        for (int k = 0; k < 6; ++k) est.state9[k] = win->x0[k];
        for (int k = 0; k < 3; ++k) est.state9[6 + k] = win->d0[k];
        est.actuators = win->ctrl0; est.wind_en = win->wind_en;
        volatile auto vr = pred->predict_ownship(est, *win, PredictionTier::TIER4_HYBRID_PH_V3, true).trajectory[0];
        (void)vr;
    }
    double pred_only_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t1).count();
    std::cout << "=== Native C++ vs PyTorch Export Parity (n=" << count << ") ===\n"
              << "  c4_available=" << neural->c4_available() << " ens3=" << neural->ens3_available()
              << " e4_op=" << neural->e4_op_available() << "\n"
              << "  max_fc4_diff=" << max_ctrl << "\n"
              << "  max_pos_a5_relax=" << max_pos_rel << " m\n"
              << "  max_pos_a5_c4=" << max_pos_c4 << " m\n"
              << "  max_pos_b3=" << max_pos_b3 << " m, max_hdg_b3=" << max_hdg_b3 << " deg\n"
              << "  max_het_cov_rel=" << max_cov_rel << "\n"
              << "  mean_predict_ownship_us=" << (pred_only_us / std::max(1u, count)) << " us\n";

    // Assert tight PyTorch vs C++20 NRTW agreement (< 0.1 m over 120s trajectories with float32 NRTW!)
    if (max_pos_c4 > 0.1 || max_pos_rel > 0.1 || max_pos_b3 > 0.1 || max_cov_rel > 5e-3) {
        std::cerr << "PARITY THRESHOLD EXCEEDED!\n";
        return 2;
    }
    return 0;
}
