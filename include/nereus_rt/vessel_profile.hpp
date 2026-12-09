#pragma once
/**
 * Vessel physical profiles, OOD kNN reference gate bank, Phase-G calibration,
 * and open MMG-inspired vessel parameter structures.
 */

#include "nereus_rt/json.hpp"
#include "nereus_rt/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace nereus_rt {

struct VesselParams {
    double mass[3][3]{};
    double linear[3][3]{};
    std::array<double, 3> quadratic{};
    std::array<double, 8> strip_x{};
    std::array<double, 8> strip_weight{};
    double lbp = 51.5;
    double beam = 8.6;
    double rho = 1025.0;
    double propeller_diameter = 0.75;
    double wake_fraction = 0.25;
    double propeller_separation = 8.0;
    double propeller_x = -25.0;
    double rudder_area = 3.0;
    double rudder_x = -20.0;
    double rudder_lift_slope = 2.8;
    double sensor_forward = 0.0;
    double sensor_starboard = 0.0;
    std::vector<double> ahead_thrust_polynomial;
    double thrust_coefficient = 0.4;
    double reverse_thrust_coefficient = 0.0;
    std::string propulsion = "twin_azimuth";
    bool wind_is_apparent = false;

    static VesselParams default_open_patrol();
    static VesselParams default_darus_patrol();
    static VesselParams from_json(const json::Value& db);
};

struct MMGVesselParams {
    std::string vessel_id = "coastal_cargo_90m";
    double loa_m = 90.0;
    double lpp_m = 86.0;
    double beam_m = 15.2;
    double draught_m = 5.4;
    double rho = 1025.0;
    double mass_kg = 4.2e6;
    double mx_kg = 2.1e5;
    double my_kg = 3.4e6;
    double izz_kgm2 = 2.2e9;
    double jzz_kgm2 = 1.6e9;
    double xg_m = -1.2;
    // Nondimensional hull hydrodynamic derivatives (MMG style)
    double X_0 = 0.022;
    double X_vv = -0.04;
    double X_vr = 0.002;
    double X_rr = 0.011;
    double Y_v = -0.315;
    double Y_r = 0.083;
    double Y_vvv = -1.607;
    double Y_vvr = 0.379;
    double Y_vrr = -0.391;
    double Y_rrr = 0.008;
    double N_v = -0.137;
    double N_r = -0.049;
    double N_vvv = -0.030;
    double N_vvr = -0.294;
    double N_vrr = 0.055;
    double N_rrr = -0.013;
    // Propeller & rudder parameters
    double dp_m = 3.2;
    double w_p0 = 0.28;
    double t_p = 0.19;
    double kt_0 = 0.41;
    double kt_1 = -0.32;
    double kt_2 = -0.14;
    double rudder_area_m2 = 12.5;
    double rudder_xr_m = -41.0;
    double t_R = 0.26;
    double a_H = 0.31;
    double x_H_norm = -0.44;
    double gamma_R = 0.48;
    double f_alpha = 2.65;

    static MMGVesselParams coastal_cargo_default();
    static MMGVesselParams kvlcc2_scaled(double scale_len_m);
};

struct OODGateConfig {
    int k_nn = 5;
    double min_gate = 0.0;
    double d0 = 5.0;
    double temp = 1.0;
    double abstain_d = 7.5;
    std::array<double, 12> mean{};
    std::array<double, 12> std{};
    std::vector<float> ref_bank_flat;  // [n_ref * 12]
    size_t n_ref = 0;

    static OODGateConfig from_json(const json::Value& j);
};

struct DynamicsCheckpointParams {
    std::array<double, 25> hydro_theta{};
    std::array<double, 3> d0_gate_logits{-0.5, -0.5, -1.8};
    std::array<double, 3> log_dtau_scale{-0.2, -0.2, -0.7};
    std::array<double, 3> d_tau{35.0, 35.0, 12.0};
    std::array<double, 3> d_max{2.5e5, 8.0e5, 1.2e7};
    double alpha_0 = 0.85;
    double tau_blend_s = 6.0;
    double conditional_alpha_0 = 0.25;
    double conditional_tau_blend_s = 2.0;
    double short_step_s = 0.5;
    double long_step_s = 1.0;
    int short_cutoff_s = 60;
    double nu_kin_step_s = 0.2;
    int picard_iters = 1;
    OODGateConfig ood_gate;

    static DynamicsCheckpointParams from_json(const json::Value& j);
};

struct PhaseGConfig {
    std::array<double, 120> cleaveland_w_h{};
    double p3_q_base = 1.15;
    double p3_ood_slope = 0.45;
    double p3_bt_slope = 0.45;
    double p3_max_mult = 2.0;
    double p3_ref_bt = 2.00;
    double p3_abstain_ratio = 1.5;
    double u_max = 12.0;
    double a_max = 0.25;
    double drift_max = 1.5;
    double init_margin = 4.0;
    double stern_slack = 2.0;

    static PhaseGConfig defaults();
    static PhaseGConfig from_json(const json::Value& pg);
};

struct RuntimeModelConfig {
    VesselParams vessel;
    std::array<double, 25> best_theta_train41{};
    DynamicsCheckpointParams a5_params;
    std::array<DynamicsCheckpointParams, 3> a5_seeds{};  // [0]=seed202, [1]=seed42, [2]=seed101
    PhaseGConfig phase_g;
    std::string weights_path;
    bool loaded_from_file = false;

    static RuntimeModelConfig load_from_json_file(const std::string& path);
    static RuntimeModelConfig fallback_defaults();
};

}  // namespace nereus_rt
