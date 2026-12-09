#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/json.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>

using namespace nereus_rt;

namespace {

std::string read_text(const std::string& p) {
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs) throw std::runtime_error("Cannot open: " + p);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

NeuralInputWindow parse_input(const json::Value& v) {
    const auto& inp = v.get("inputs");
    const auto& ptr = v.get("pt_reference");
    NeuralInputWindow w;
    auto x0v = json::to_double_vec(inp.get("x0"));
    auto d0v = json::to_double_vec(inp.get("d0"));
    auto c0v = json::to_double_vec(inp.get("ctrl0"));
    auto wev = json::to_double_vec(inp.get("wind_en"));
    auto ofv = json::to_double_vec(inp.get("ood_feats"));
    auto mav = json::to_float_vec(inp.get("ms_avail"));
    for (int k = 0; k < 6; ++k) w.x0[k] = x0v[k];
    for (int k = 0; k < 3; ++k) w.d0[k] = d0v[k];
    for (int k = 0; k < 4; ++k) w.ctrl0[k] = c0v[k];
    for (int k = 0; k < 2; ++k) w.wind_en[k] = wev[k];
    w.wind_valid = inp.get("wind_valid").as_double();
    w.backtest_err = inp.get("backtest_err").as_double();
    w.ar0_abs = inp.get("ar0_abs").as_double();
    for (int k = 0; k < 12; ++k) w.ood_feats[k] = ofv[k];
    for (int k = 0; k < 4; ++k) w.ms_avail[k] = mav[k];

    const auto& nk_arr = inp.get("nu_kin").as_array();
    w.nu_kin_steps = static_cast<int>(std::min<size_t>(300, nk_arr.size()));
    for (int i = 0; i < w.nu_kin_steps; ++i) {
        const auto& row = nk_arr[i].as_array();
        for (int c = 0; c < 3; ++c) w.nu_kin[i * 3 + c] = row[c].as_double();
    }

    auto flatten_f = [](const json::Value& arr2d, float* dst, size_t max_elems) {
        size_t idx = 0;
        for (const auto& row : arr2d.as_array()) {
            for (const auto& x : row.as_array()) {
                if (idx < max_elems) dst[idx++] = static_cast<float>(x.as_double());
            }
        }
    };
    flatten_f(inp.get("ms_fast"), w.ms_fast.data(), w.ms_fast.size());
    flatten_f(inp.get("ms_maneuver"), w.ms_maneuver.data(), w.ms_maneuver.size());
    flatten_f(inp.get("ms_momentum"), w.ms_momentum.data(), w.ms_momentum.size());
    flatten_f(inp.get("ms_persistent"), w.ms_persistent.data(), w.ms_persistent.size());

    const auto& h_rows = inp.get("hist_seq").as_array();
    int h_len = static_cast<int>(std::min<size_t>(120, h_rows.size()));
    int pad = 120 - h_len;
    std::fill(w.hist_seq.begin(), w.hist_seq.end(), 0.0f);
    for (int i = 0; i < h_len; ++i) {
        const auto& hr = h_rows[static_cast<size_t>(i)].as_array();
        for (int c = 0; c < 13; ++c) {
            w.hist_seq[(pad + i) * 13 + c] = static_cast<float>(hr[c].as_double());
        }
    }
    const auto& h_last = h_rows.back().as_array();
    for (int k = 0; k < 13; ++k) w.hist_seq_last64[k] = h_last[k].as_double();

    const auto& fc_arr = inp.get("future_controls").as_array();
    for (int s = 0; s < 120; ++s) {
        const auto& fr = fc_arr[s].as_array();
        for (int c = 0; c < 4; ++c) w.future_controls[s * 4 + c] = fr[c].as_double();
    }
    w.has_future_controls = true;

    if (inp.contains("operational_controls")) {
        const auto& oc_arr = inp.get("operational_controls").as_array();
        for (int s = 0; s < 120; ++s) {
            const auto& ocr = oc_arr[s].as_array();
            for (int c = 0; c < 4; ++c) w.operational_controls[s * 4 + c] = ocr[c].as_double();
        }
        w.has_operational_plan = true;
    }

    if (inp.contains("vel_acc")) {
        auto va = json::to_double_vec(inp.get("vel_acc"));
        if (va.size() >= 6) {
            w.ve0_fd = va[0];
            w.vn0_fd = va[1];
            w.ve0_acc = va[2];
            w.vn0_acc = va[3];
            w.ax0 = va[4];
            w.ay0 = va[5];
        }
    } else {
        const auto& cev_pt = ptr.get("const_vel").as_array()[0].as_array();
        w.ve0_fd = cev_pt[0].as_double() - w.x0[0];
        w.vn0_fd = cev_pt[1].as_double() - w.x0[1];
    }
    return w;
}

void measure_traj(const Trajectory120& cpp_t, const json::Array& pt_arr, double& max_pos, double& max_hdg_deg) {
    for (int s = 0; s < kHorizonSteps; ++s) {
        const auto& row = pt_arr[s].as_array();
        double dist = std::hypot(cpp_t[s * 6 + 0] - row[0].as_double(), cpp_t[s * 6 + 1] - row[1].as_double());
        double dh = std::abs(wrap_pi(cpp_t[s * 6 + 2] - row[2].as_double())) * (180.0 / kPi);
        max_pos = std::max(max_pos, dist);
        max_hdg_deg = std::max(max_hdg_deg, dh);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string root_dir = ".";
    bool griffith_mode = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--griffith") griffith_mode = true;
        else if (a == "--open") griffith_mode = false;
        else root_dir = a;
    }

    std::string cfg_path = (std::filesystem::path(root_dir) / (griffith_mode ? "models/griffith_runtime_config.json" : "models/open_runtime_config.json")).string();
    std::string nrtw_path = (std::filesystem::path(root_dir) / (griffith_mode ? "models/nereus_griffith.nrtw" : "models/nereus_open_baseline.nrtw")).string();
    std::string ref_path = (std::filesystem::path(root_dir) / (griffith_mode ? "tests/parity/fixtures/griffith_vectors.json" : "tests/parity/fixtures/open_baseline_vectors.json")).string();

    auto mcfg_ptr = std::make_unique<RuntimeModelConfig>(RuntimeModelConfig::load_from_json_file(cfg_path));
    const RuntimeModelConfig& mcfg = *mcfg_ptr;
    auto neural_ptr = std::make_unique<PhNeuralEngine>();
    PhNeuralEngine& neural = *neural_ptr;
    if (!neural.initialize(nrtw_path, mcfg)) {
        std::cerr << "Failed to initialize NRTW engine from " << nrtw_path << "\n";
        return 1;
    }

    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    TrajectoryPredictor& predictor = *predictor_ptr;
    predictor.configure(mcfg, &neural);

    auto ref_doc = json::parse(read_text(ref_path));
    const auto& vecs = ref_doc.get("vectors").as_array();

    double max_pos_ctrv = 0.0, max_hdg_ctrv = 0.0;
    double max_pos_phys = 0.0, max_hdg_phys = 0.0;
    double max_pos_a5_rel = 0.0, max_hdg_a5_rel = 0.0;
    double max_pos_a5_cnd = 0.0, max_hdg_a5_cnd = 0.0;
    double max_pos_b3 = 0.0, max_hdg_b3 = 0.0;
    double max_pos_e4 = 0.0, max_hdg_e4 = 0.0;
    double max_fc4_diff = 0.0;
    double max_dk_diff = 0.0, max_gate_diff = 0.0;
    double max_cov_rel_diff = 0.0;
    double max_wind0_env_force = 0.0;

    auto w_ptr = std::make_unique<NeuralInputWindow>();
    auto res_b3_ptr = std::make_unique<VesselPredictionResult>();
    std::vector<double> infer_us;

    for (size_t i = 0; i < vecs.size(); ++i) {
        const auto& v = vecs[i];
        const auto& ptr = v.get("pt_reference");
        *w_ptr = parse_input(v);
        const NeuralInputWindow& w = *w_ptr;

        auto t0 = std::chrono::steady_clock::now();
        double dk = 0.0, gate = 0.0;
        bool abs_flag = false;
        Controls120 fc4{};
        C4EventIntent ev{};
        bool has_c4 = neural.c4_available() && neural.run_c4_steering(w, fc4, ev);
        auto a5_rel = predictor.run_a5_hybrid_seed(0, w, false, nullptr, dk, gate, abs_flag);
        auto a5_cnd = predictor.run_a5_hybrid_seed(0, w, true, griffith_mode ? &fc4 : &w.future_controls, dk, gate, abs_flag);
        auto cv_t = predictor.run_const_vel(w);
        auto ctrv_t = predictor.run_ctrv(w);
        auto cacc_t = predictor.run_const_accel(w);
        auto pure_p = predictor.run_pure_physics(w, false, nullptr);

        auto gf = extract_causal_gating_features(
            w.x0, w.ctrl0, w.backtest_err, w.ar0_abs, dk, mcfg.a5_params.ood_gate.d0, w.wind_valid, 180.0, true, false
        );
        auto b3w = neural.run_b3_gating(gf, false);
        EstimatedVesselState est_tmp;
        est_tmp.initialized = 1;
        est_tmp.darus_calibrated = 1;
        *res_b3_ptr = predictor.assemble_from_components(
            est_tmp, w, cv_t, ctrv_t, cacc_t, pure_p, a5_rel, griffith_mode ? a5_cnd : a5_rel, b3w, nullptr,
            dk, gate, abs_flag, 0u, has_c4 ? &fc4 : nullptr, has_c4 ? &ev : nullptr,
            griffith_mode ? "GRIFFITH_B3_Causal_C4_TCN" : "Open_Baseline_PH_B3"
        );
        auto t1 = std::chrono::steady_clock::now();
        infer_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());

        max_dk_diff = std::max(max_dk_diff, std::abs(dk - ptr.get("ood_dk").as_double()));
        max_gate_diff = std::max(max_gate_diff, std::abs(gate - ptr.get("ood_gate").as_double()));

        measure_traj(ctrv_t, ptr.get("ctrv").as_array(), max_pos_ctrv, max_hdg_ctrv);
        measure_traj(pure_p, ptr.get("pure_physics_causal").as_array(), max_pos_phys, max_hdg_phys);

        if (griffith_mode) {
            if (!has_c4) {
                std::cerr << "GRIFFITH weights missing C4 TCN tensors!\n";
                return 2;
            }
            const auto& fc4_pt = ptr.get("c4_fc4").as_array();
            for (int s = 0; s < kHorizonSteps; ++s) {
                const auto& row = fc4_pt[s].as_array();
                for (int c = 0; c < 4; ++c) {
                    max_fc4_diff = std::max(max_fc4_diff, std::abs(fc4[s * 4 + c] - row[c].as_double()));
                }
            }
            measure_traj(a5_rel, ptr.get("a5_relax").as_array(), max_pos_a5_rel, max_hdg_a5_rel);
            measure_traj(a5_cnd, ptr.get("a5_c4").as_array(), max_pos_a5_cnd, max_hdg_a5_cnd);
            if (!res_b3_ptr->ood_abstain && res_b3_ptr->ood_gate >= 0.05) {
                measure_traj(res_b3_ptr->trajectory, ptr.get("griffith_causal_b3").as_array(), max_pos_b3, max_hdg_b3);
            } else {
                // Verify OOD abstention cleanly falls back to Public_T3 pure physics
                measure_traj(res_b3_ptr->trajectory, ptr.get("pure_physics_causal").as_array(), max_pos_b3, max_hdg_b3);
            }

            std::array<double, kHorizonSteps> psi_sel{};
            for (int s = 0; s < kHorizonSteps; ++s) psi_sel[s] = a5_cnd[s * 6 + 2];
            auto hf = build_hetero_features(w.hist_seq_last64, w.ood_feats, w.ctrl0, &fc4);
            auto cov_cpp = neural.run_het_cov(hf, psi_sel);
            const auto& cov_pt = ptr.get("het_cov").as_array();
            for (int s = 0; s < kHorizonSteps; ++s) {
                const auto& rc = cov_pt[s].as_array();
                double tr = std::max(1.0, rc[0].as_double() + rc[3].as_double());
                for (int k = 0; k < 4; ++k) {
                    max_cov_rel_diff = std::max(max_cov_rel_diff, std::abs(cov_cpp[s * 4 + k] - rc[k].as_double()) / tr);
                }
            }
            double dke = 0.0, ge = 1.0;
            bool abse = false;
            auto e4_t = predictor.run_e4_e1_operational(w, w.operational_controls, dke, ge, abse);
            measure_traj(e4_t, ptr.get("a5_op_cond").as_array(), max_pos_e4, max_hdg_e4);
        } else {
            measure_traj(a5_rel, ptr.get("a5_open_relax").as_array(), max_pos_a5_rel, max_hdg_a5_rel);
            measure_traj(a5_cnd, ptr.get("a5_open_cond").as_array(), max_pos_a5_cnd, max_hdg_a5_cnd);
            measure_traj(res_b3_ptr->trajectory, ptr.get("b3_open_blend").as_array(), max_pos_b3, max_hdg_b3);

            std::array<double, kHorizonSteps> psi_sel{};
            const auto& b3_arr = ptr.get("b3_open_blend").as_array();
            for (int s = 0; s < kHorizonSteps; ++s) psi_sel[s] = b3_arr[s].as_array()[2].as_double();
            auto hf = build_hetero_features(w.hist_seq_last64, w.ood_feats, w.ctrl0, nullptr);
            auto cov_cpp = neural.run_het_cov(hf, psi_sel);
            const auto& cov_pt = ptr.get("het_cov_open").as_array();
            for (int s = 0; s < kHorizonSteps; ++s) {
                const auto& rc = cov_pt[s].as_array();
                for (int k = 0; k < 4; ++k) {
                    double ref_v = rc[k].as_double();
                    double rel = std::abs(cov_cpp[s * 4 + k] - ref_v) / std::max(1.0, std::abs(ref_v));
                    max_cov_rel_diff = std::max(max_cov_rel_diff, rel);
                }
            }
            double dke = 0.0, ge = 1.0;
            bool abse = false;
            auto e4_t = predictor.run_e4_e1_operational(w, w.operational_controls, dke, ge, abse);
            measure_traj(e4_t, ptr.get("a5_open_cond").as_array(), max_pos_e4, max_hdg_e4);
        }

        // Zero-wind mask verification
        auto enc0 = neural.run_encoder_seed(0, w);
        auto ro_w0 = neural.run_residual_seed(
            0, {w.x0[3], w.x0[4], w.x0[5]}, w.x0[2], w.ctrl0, {0.0, 0.0, 0.0}, {14.0, -9.0}, 0.0, 0.5, enc0.latent, gate
        );
        for (int k = 0; k < 3; ++k) {
            max_wind0_env_force = std::max(max_wind0_env_force, std::abs(ro_w0.tau_env_corr[k]));
        }
    }

    double sum_us = 0.0;
    for (double u : infer_us) sum_us += u;
    double mean_us = infer_us.empty() ? 0.0 : sum_us / static_cast<double>(infer_us.size());

    std::cout << "=== Pure-C++20 " << (griffith_mode ? "GRIFFITH" : "Open Baseline")
              << " Parity vs Reference (n=" << vecs.size() << " vectors) ===\n"
              << "  ctrv:               max_pos=" << max_pos_ctrv << " m, max_hdg=" << max_hdg_ctrv << " deg\n"
              << "  pure_physics:       max_pos=" << max_pos_phys << " m, max_hdg=" << max_hdg_phys << " deg\n";
    if (griffith_mode) {
        std::cout << "  c4_fc4:             max_diff=" << max_fc4_diff << "\n";
    }
    std::cout << "  a5_relax:           max_pos=" << max_pos_a5_rel << " m, max_hdg=" << max_hdg_a5_rel << " deg\n"
              << "  a5_c4_or_cond:      max_pos=" << max_pos_a5_cnd << " m, max_hdg=" << max_hdg_a5_cnd << " deg\n"
              << "  b3_blend:           max_pos=" << max_pos_b3 << " m, max_hdg=" << max_hdg_b3 << " deg\n"
              << "  e4_op_cond:         max_pos=" << max_pos_e4 << " m, max_hdg=" << max_hdg_e4 << " deg\n"
              << "  het_cov:            max_rel_diff=" << max_cov_rel_diff << "\n"
              << "  ood_dk_diff=" << max_dk_diff << " ood_gate_diff=" << max_gate_diff << "\n"
              << "  wind_valid=0 force: max=" << max_wind0_env_force << " N\n"
              << "  mean_eval_us=" << mean_us << " us\n";

    double traj_tol = griffith_mode ? 0.10 : 1e-3;
    bool ok = (max_pos_ctrv < 1e-2) && (max_pos_phys < 1e-2) &&
              (!griffith_mode || max_fc4_diff < 1e-4) &&
              (max_pos_a5_rel < traj_tol) && (max_pos_a5_cnd < traj_tol) &&
              (max_pos_b3 < traj_tol) && (max_pos_e4 < traj_tol) &&
              (max_dk_diff < 1e-4) && (max_gate_diff < 1e-4) &&
              (max_cov_rel_diff < 5e-3) && (max_wind0_env_force == 0.0);
    if (!ok) {
        std::cerr << (griffith_mode ? "GRIFFITH" : "OPEN") << " PARITY CHECK FAILED!\n";
        return 2;
    }
    std::cout << "ALL " << (griffith_mode ? "GRIFFITH" : "OPEN BASELINE") << " PARITY CHECKS PASSED\n";
    return 0;
}
