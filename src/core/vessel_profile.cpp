#include "nereus_rt/vessel_profile.hpp"
#include "nereus_rt/paths.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace nereus_rt {

VesselParams VesselParams::default_open_patrol() {
    VesselParams vp;
    vp.lbp = 52.0;
    vp.beam = 8.8;
    vp.rho = 1025.0;
    vp.propeller_diameter = 0.75;
    vp.wake_fraction = 0.25;
    vp.propeller_separation = 8.0;
    vp.propeller_x = -25.0;
    vp.ahead_thrust_polynomial = {};
    vp.thrust_coefficient = 3.2;
    vp.reverse_thrust_coefficient = 1.6;
    vp.propulsion = "twin_azimuth";
    vp.mass[0][0] = 400000.0;
    vp.mass[1][1] = 1500000.0;
    vp.mass[1][2] = -700000.0;
    vp.mass[2][1] = -700000.0;
    vp.mass[2][2] = 75000000.0;
    vp.linear[0][0] = 26000.0;
    vp.linear[1][1] = 240000.0;
    vp.linear[1][2] = -300000.0;
    vp.linear[2][1] = -300000.0;
    vp.linear[2][2] = 72000000.0;
    vp.quadratic = {15000.0, 80.0, 1000000000.0};
    vp.strip_x = {-24.0, -18.0, -12.0, -6.0, 6.0, 12.0, 18.0, 24.0};
    vp.strip_weight = {40000.0, 80000.0, 110000.0, 130000.0, 130000.0, 110000.0, 80000.0, 40000.0};
    return vp;
}

VesselParams VesselParams::default_darus_patrol() {
    return default_open_patrol();
}

VesselParams VesselParams::from_json(const json::Value& db) {
    VesselParams vp;
    const auto& m_arr = db.get("mass").as_array();
    const auto& l_arr = db.get("linear").as_array();
    for (int i = 0; i < 3; ++i) {
        const auto& mr = m_arr.at(i).as_array();
        const auto& lr = l_arr.at(i).as_array();
        for (int j = 0; j < 3; ++j) {
            vp.mass[i][j] = mr.at(j).as_double();
            vp.linear[i][j] = lr.at(j).as_double();
        }
    }
    auto qv = json::to_double_vec(db.get("quadratic"));
    auto sx = json::to_double_vec(db.get("strip_x"));
    auto sw = json::to_double_vec(db.get("strip_weight"));
    for (int i = 0; i < 3; ++i) vp.quadratic[i] = qv.at(i);
    for (int i = 0; i < 8; ++i) {
        vp.strip_x[i] = sx.at(i);
        vp.strip_weight[i] = sw.at(i);
    }
    vp.lbp = db.get("lbp").as_double(51.5);
    vp.beam = db.get("beam").as_double(8.6);
    vp.rho = db.get("rho").as_double(1025.0);
    vp.propeller_diameter = db.get("propeller_diameter").as_double(0.75);
    vp.wake_fraction = db.get("wake_fraction").as_double(0.25);
    vp.propeller_separation = db.get("propeller_separation").as_double(8.0);
    vp.propeller_x = db.get("propeller_x").as_double(-25.0);
    vp.ahead_thrust_polynomial = json::to_double_vec(db.get("ahead_thrust_polynomial"));
    vp.thrust_coefficient = db.get("thrust_coefficient").as_double(0.4);
    vp.reverse_thrust_coefficient = db.get("reverse_thrust_coefficient").as_double(0.0);
    if (!db.get("propulsion").as_string().empty()) {
        vp.propulsion = db.get("propulsion").as_string();
    }
    vp.wind_is_apparent = db.get("wind_is_apparent").as_bool(false);
    return vp;
}

MMGVesselParams MMGVesselParams::coastal_cargo_default() {
    return MMGVesselParams{};
}

MMGVesselParams MMGVesselParams::kvlcc2_scaled(double scale_len_m) {
    MMGVesselParams p;
    double ratio = std::max(0.1, scale_len_m / 320.0);
    p.vessel_id = "mmg_kvlcc2_scaled";
    p.lpp_m = 320.0 * ratio;
    p.loa_m = 325.5 * ratio;
    p.beam_m = 58.0 * ratio;
    p.draught_m = 20.8 * ratio;
    double m_base = 3.126e8 * ratio * ratio * ratio;
    p.mass_kg = m_base;
    p.mx_kg = 0.022 * m_base;
    p.my_kg = 0.223 * m_base;
    p.izz_kgm2 = m_base * (0.25 * p.lpp_m) * (0.25 * p.lpp_m);
    p.jzz_kgm2 = 0.011 * (0.5 * p.rho * std::pow(p.lpp_m, 4) * p.draught_m);
    p.xg_m = 11.2 * ratio;
    p.dp_m = 9.86 * ratio;
    p.rudder_area_m2 = 112.5 * ratio * ratio;
    p.rudder_xr_m = -0.5 * p.lpp_m;
    return p;
}

OODGateConfig OODGateConfig::from_json(const json::Value& j) {
    OODGateConfig g;
    g.k_nn = j.get("k_nn").as_int(5);
    g.min_gate = j.get("min_gate").as_double(0.0);
    g.d0 = j.get("d0").as_double(5.0);
    g.temp = j.get("temp").as_double(1.0);
    g.abstain_d = j.get("abstain_d").as_double(7.5);
    auto m = json::to_double_vec(j.get("mean"));
    auto s = json::to_double_vec(j.get("std"));
    for (size_t i = 0; i < 12; ++i) {
        g.mean[i] = m.at(i);
        g.std[i] = s.at(i);
    }
    const auto& rb = j.get("ref_bank").as_array();
    g.n_ref = rb.size();
    g.ref_bank_flat.resize(g.n_ref * 12);
    for (size_t r = 0; r < g.n_ref; ++r) {
        const auto& row = rb[r].as_array();
        for (size_t c = 0; c < 12; ++c) {
            g.ref_bank_flat[r * 12 + c] = static_cast<float>(row[c].as_double());
        }
    }
    return g;
}

DynamicsCheckpointParams DynamicsCheckpointParams::from_json(const json::Value& j) {
    DynamicsCheckpointParams p;
    auto th = json::to_double_vec(j.get("hydro_theta_25"));
    auto dg = json::to_double_vec(j.get("d0_gate_logits"));
    auto ls = json::to_double_vec(j.get("log_dtau_scale"));
    auto dt = json::to_double_vec(j.get("d_tau"));
    auto dm = json::to_double_vec(j.get("d_max"));
    for (size_t i = 0; i < 25; ++i) p.hydro_theta[i] = th.at(i);
    for (size_t i = 0; i < 3; ++i) {
        p.d0_gate_logits[i] = dg.at(i);
        p.log_dtau_scale[i] = ls.at(i);
        p.d_tau[i] = dt.at(i);
        p.d_max[i] = dm.at(i);
    }
    p.alpha_0 = j.get("alpha_0").as_double(0.85);
    p.tau_blend_s = j.get("tau_blend_s").as_double(6.0);
    p.conditional_alpha_0 = j.get("conditional_alpha_0").as_double(0.25);
    p.conditional_tau_blend_s = j.get("conditional_tau_blend_s").as_double(2.0);
    p.short_step_s = j.get("short_step_s").as_double(0.5);
    p.long_step_s = j.get("long_step_s").as_double(1.0);
    p.short_cutoff_s = j.get("short_cutoff_s").as_int(60);
    p.nu_kin_step_s = j.get("nu_kin_step_s").as_double(0.2);
    p.picard_iters = j.get("picard_iters").as_int(1);
    p.ood_gate = OODGateConfig::from_json(j.get("ood_gate"));
    return p;
}

PhaseGConfig PhaseGConfig::defaults() {
    PhaseGConfig pg;
    for (int i = 0; i < 120; ++i) pg.cleaveland_w_h[i] = 1.0 + 0.015 * i;
    return pg;
}

PhaseGConfig PhaseGConfig::from_json(const json::Value& pg) {
    PhaseGConfig out = defaults();
    if (pg.contains("cleaveland_w_h_120")) {
        auto cw = json::to_double_vec(pg.get("cleaveland_w_h_120"));
        for (size_t i = 0; i < 120 && i < cw.size(); ++i) out.cleaveland_w_h[i] = cw[i];
    }
    if (pg.contains("p3_target90_robust")) {
        const auto& p3 = pg.get("p3_target90_robust");
        out.p3_q_base = p3.get("q_base").as_double(out.p3_q_base);
        out.p3_ood_slope = p3.get("ood_slope").as_double(out.p3_ood_slope);
        out.p3_bt_slope = p3.get("bt_slope").as_double(out.p3_bt_slope);
        out.p3_max_mult = p3.get("max_mult").as_double(out.p3_max_mult);
        out.p3_ref_bt = p3.get("ref_backtest_err").as_double(out.p3_ref_bt);
        out.p3_abstain_ratio = p3.get("abstain_dk_ratio").as_double(out.p3_abstain_ratio);
    }
    if (pg.contains("reachable_bounds")) {
        const auto& rb = pg.get("reachable_bounds");
        out.u_max = rb.get("u_max").as_double(out.u_max);
        out.a_max = rb.get("a_max").as_double(out.a_max);
        out.drift_max = rb.get("drift_max").as_double(out.drift_max);
        out.init_margin = rb.get("init_margin").as_double(out.init_margin);
        out.stern_slack = rb.get("stern_slack").as_double(out.stern_slack);
    }
    return out;
}

RuntimeModelConfig RuntimeModelConfig::fallback_defaults() {
    RuntimeModelConfig cfg;
    cfg.vessel = VesselParams::default_open_patrol();
    cfg.phase_g = PhaseGConfig::defaults();
    for (int i = 0; i < 3; ++i) cfg.a5_seeds[i] = cfg.a5_params;
    cfg.loaded_from_file = false;
    return cfg;
}

RuntimeModelConfig RuntimeModelConfig::load_from_json_file(const std::string& path) {
    std::ifstream ifs(utf8_path(path), std::ios::binary);
    if (!ifs) {
        throw std::runtime_error("Cannot open runtime model config: " + path);
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    auto root = json::parse(ss.str());
    RuntimeModelConfig cfg;
    if (root.contains("dynamics_open")) {
        cfg.vessel = VesselParams::from_json(root.get("dynamics_open"));
    } else {
        cfg.vessel = VesselParams::from_json(root.get("dynamics_base"));
    }
    const char* th_key = root.contains("best_theta") ? "best_theta" : "best_theta_train41";
    if (root.contains(th_key)) {
        auto th41 = json::to_double_vec(root.get(th_key));
        for (size_t i = 0; i < 25 && i < th41.size(); ++i) cfg.best_theta_train41[i] = th41[i];
    }
    const char* a5_key = root.contains("a5_open") ? "a5_open" : "a5_seed202";
    cfg.a5_params = DynamicsCheckpointParams::from_json(root.get(a5_key));
    cfg.a5_seeds[0] = cfg.a5_params;
    cfg.a5_seeds[1] = root.contains("a5_seed42") ? DynamicsCheckpointParams::from_json(root.get("a5_seed42")) : cfg.a5_params;
    cfg.a5_seeds[2] = root.contains("a5_seed101") ? DynamicsCheckpointParams::from_json(root.get("a5_seed101")) : cfg.a5_params;
    cfg.phase_g = root.contains("phase_g") ? PhaseGConfig::from_json(root.get("phase_g")) : PhaseGConfig::defaults();
    cfg.loaded_from_file = true;
    return cfg;
}

}  // namespace nereus_rt
