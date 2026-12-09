#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/inference.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/route.hpp"
#include "nereus_rt/vessel_controller.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using namespace nereus_rt;

namespace {

// Deterministic SplitMix64 + Box-Muller PRNG (self-contained, zero external deps)
class FastRng {
public:
    explicit FastRng(uint64_t seed) : state_(seed ? seed : 0x9e3779b97f4a7c15ULL) {}

    uint64_t next_u64() {
        uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }

    double uniform01() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    double uniform(double lo, double hi) {
        return lo + (hi - lo) * uniform01();
    }

    double normal(double sigma = 1.0) {
        if (has_spare_) {
            has_spare_ = false;
            return spare_ * sigma;
        }
        double u1 = std::max(1e-12, uniform01());
        double u2 = uniform01();
        double mag = std::sqrt(-2.0 * std::log(u1));
        spare_ = mag * std::sin(2.0 * kPi * u2);
        has_spare_ = true;
        return mag * std::cos(2.0 * kPi * u2) * sigma;
    }

private:
    uint64_t state_;
    bool has_spare_ = false;
    double spare_ = 0.0;
};

#pragma pack(push, 1)
struct N3DatasetHeader {
    char magic[8];          // "N3DS0001"
    uint32_t version;       // 1
    uint32_t record_bytes;  // sizeof(N3SampleRecord)
    uint64_t num_records;   // total records in file
    uint64_t base_seed;
};

struct N3SampleRecord {
    // Partition & Leakage Tracking Metadata (64 B)
    int32_t partition_id;      // 0=train, 1=val, 2=cal, 3=test, 4=ood_test
    int32_t episode_id;
    int32_t vessel_id;
    uint64_t scenario_seed;
    int32_t maneuver_id;       // 0..10
    int32_t polarity;          // -1, 0, +1
    int32_t gnss_outage_flag;  // 0/1
    int32_t wind_valid;        // 0/1
    float t0_s;
    float hist_len_s;
    float mass_scale;
    float damp_scale;
    float prop_scale;
    float wind_speed_mps;
    float cur_speed_mps;
    float is_nominal_vessel;   // 1.0 if exact default_open_patrol, else 0.0
    float m_scale_u;
    float m_scale_v;
    float m_scale_r;
    float is_calm_nominal;

    // Causal Inputs matching NeuralInputWindow bit-for-bit
    float x0[6];               // EKF estimate at t0
    float x0_truth[6];         // True vessel state at t0
    float d0[3];               // DO-EKF disturbance [d_u, d_v, d_r]
    float ctrl0[4];            // Executed controls [delta, rps, az_l, az_r]
    float wind_en[2];          // Reported wind (0 if wind_valid==0)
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
    float vel_acc[6];          // ve0_fd, vn0_fd, ve0_acc, vn0_acc, ax0, ay0

    // Future Labels (Relative position to x0[0..1] for sub-mm float32 precision)
    float gt_rel_traj[120 * 6];  // [gt_E - x0[0], gt_N - x0[1], gt_psi, gt_u, gt_v, gt_r]
    float gt_ctrl[120 * 4];      // [delta, rps, az_l, az_r] at t0+1..t0+120
    float gt_event[5];           // [onset_flag, t_onset_s, mag_rad, dur_frac, dir_cls(0/1/2)]

    // Precomputed C++20 Baselines (Relative position to x0[0..1])
    float base_cv[120 * 6];
    float base_ctrv[120 * 6];
    float base_cacc[120 * 6];
    float base_t3_causal[120 * 6];
    float base_t3_cond[120 * 6];
    float base_open_b3[120 * 6];
};
#pragma pack(pop)

struct TrueVesselPlant {
    VesselParams vp;
    double mass_scale = 1.0;
    double damp_scale = 1.0;
    double prop_scale = 1.0;
    double m_scale_u = 1.0;
    double m_scale_v = 1.0;
    double m_scale_r = 1.0;
    bool is_nominal = true;

    // Slender-body hydrodynamic cross-coupling missing from nominal best_theta=0
    double c_yuv = 0.0;
    double c_ur = 0.0;
    double c_nuv = 0.0;
    double c_nur = 0.0;
    double c_vr = 0.0;

    // Consistent aerodynamic wind parameters (active when wind_speed > 0)
    double aero_cx = 35.0;
    double aero_cy = 140.0;
    double aero_lever = 0.0;
    double servo_tau_s = 0.0;
};

TrueVesselPlant sample_vessel_plant(int partition_id, FastRng& rng, bool force_nominal) {
    TrueVesselPlant p;
    p.vp = VesselParams::default_open_patrol();
    if (force_nominal) {
        p.is_nominal = true;
        return p;
    }
    p.is_nominal = false;
    bool is_ood = (partition_id == 4);

    double ms_lo = is_ood ? 0.62 : 0.84;
    double ms_hi = is_ood ? 1.42 : 1.20;
    if (is_ood && rng.uniform01() < 0.5) {
        p.m_scale_u = rng.uniform(0.62, 0.78);
        p.m_scale_v = rng.uniform(0.60, 0.78);
        p.m_scale_r = rng.uniform(0.60, 0.78);
    } else if (is_ood) {
        p.m_scale_u = rng.uniform(1.24, 1.42);
        p.m_scale_v = rng.uniform(1.26, 1.45);
        p.m_scale_r = rng.uniform(1.26, 1.45);
    } else {
        p.m_scale_u = rng.uniform(ms_lo, ms_hi);
        p.m_scale_v = rng.uniform(0.82, 1.24);
        p.m_scale_r = rng.uniform(0.82, 1.24);
    }
    p.mass_scale = (p.m_scale_u + p.m_scale_v + p.m_scale_r) / 3.0;
    p.vp.mass[0][0] *= p.m_scale_u;
    p.vp.mass[1][1] *= p.m_scale_v;
    p.vp.mass[2][2] *= p.m_scale_r;
    double coup = std::sqrt(p.m_scale_v * p.m_scale_r) * rng.uniform(0.75, 1.25);
    p.vp.mass[1][2] *= coup;
    p.vp.mass[2][1] = p.vp.mass[1][2];

    double dl = is_ood ? (rng.uniform01() < 0.5 ? rng.uniform(0.55, 0.72) : rng.uniform(1.38, 1.65))
                       : rng.uniform(0.78, 1.32);
    double dq = is_ood ? (rng.uniform01() < 0.5 ? rng.uniform(0.50, 0.68) : rng.uniform(1.42, 1.75))
                       : rng.uniform(0.75, 1.40);
    double cf = rng.uniform(is_ood ? 0.65 : 0.78, is_ood ? 1.55 : 1.32);
    p.damp_scale = 0.5 * (dl + dq);

    p.vp.linear[0][0] *= dl * rng.uniform(0.90, 1.10);
    p.vp.linear[1][1] *= dl * rng.uniform(0.90, 1.10);
    p.vp.linear[2][2] *= dl * rng.uniform(0.90, 1.10);
    p.vp.linear[1][2] *= dl;
    p.vp.linear[2][1] = p.vp.linear[1][2];
    for (int i = 0; i < 3; ++i) p.vp.quadratic[i] *= dq;
    for (int i = 0; i < 8; ++i) p.vp.strip_weight[i] *= cf;

    p.prop_scale = is_ood ? rng.uniform(0.70, 1.32) : rng.uniform(0.84, 1.18);
    p.vp.thrust_coefficient *= p.prop_scale;
    p.vp.reverse_thrust_coefficient *= p.prop_scale;
    p.vp.wake_fraction = rng.uniform(0.16, 0.34);

    // Physical cross-coupling terms (symmetric under port/starboard reflection)
    double hydro_mag = is_ood ? 1.5 : 1.0;
    p.c_yuv = -hydro_mag * rng.uniform(0.4e4, 1.6e4);
    p.c_ur = hydro_mag * rng.uniform(-3.0e4, 3.0e4);
    p.c_nuv = hydro_mag * rng.uniform(0.3e6, 1.5e6);
    p.c_nur = -hydro_mag * rng.uniform(1.2e6, 4.5e6);
    p.c_vr = hydro_mag * rng.uniform(-4.0e4, 4.0e4);

    p.aero_cx = rng.uniform(24.0, 48.0);
    p.aero_cy = rng.uniform(100.0, 190.0);
    p.aero_lever = rng.uniform(-3.2, 3.2);
    p.servo_tau_s = rng.uniform(0.15, 0.65);
    return p;
}

Vec3 compute_ground_truth_forcing(
    const TrueVesselPlant& plant,
    const State6& x,
    const Vec2& wind_en,
    const Vec2& cur_en,
    const Vec3& d_env
) {
    Vec3 f = d_env;
    double u = x[3], v = x[4], r = x[5], psi = x[2];
    if (!plant.is_nominal) {
        double au = std::abs(u);
        f[0] += plant.c_vr * v * r;
        f[1] += plant.c_yuv * au * v + plant.c_ur * u * r;
        f[2] += plant.c_nuv * u * v + plant.c_nur * au * r;
    }
    if (std::abs(wind_en[0]) > 1e-6 || std::abs(wind_en[1]) > 1e-6) {
        double sp = std::sin(psi), cp = std::cos(psi);
        double wbu = wind_en[0] * sp + wind_en[1] * cp;
        double wbv = wind_en[0] * cp - wind_en[1] * sp;
        double rwu = wbu - u;
        double rwv = wbv - v;
        double fwu = plant.aero_cx * rwu * std::abs(rwu);
        double fwv = plant.aero_cy * rwv * std::abs(rwv);
        f[0] += fwu;
        f[1] += fwv;
        f[2] += plant.aero_lever * fwv;
    }
    if (std::abs(cur_en[0]) > 1e-6 || std::abs(cur_en[1]) > 1e-6) {
        // Consistent Earth-frame ocean current drag entering body dynamics smoothly without violating SpeedLog/GNSS consistency
        auto cu_bv = earth_to_body_vel(cur_en, psi);
        f[0] += 1.4e4 * cu_bv[0];
        f[1] += 8.5e4 * cu_bv[1];
        f[2] += 1.2e5 * cu_bv[1];
    }
    return f;
}

double open_rps_for_speed(double target_speed_mps) {
    double v = std::max(0.0, target_speed_mps);
    double drag = 26000.0 * v + 15000.0 * v * v;
    double coeff = 2.0 * 1025.0 * (0.75 * 0.75 * 0.75 * 0.75) * 3.2;
    return clamp_val(std::sqrt(drag / coeff), 4.0, 26.0);
}

VoyagePlan build_random_route(
    const State6& x0,
    double leg_min,
    double leg_max,
    double speed_min,
    double speed_max,
    int n_legs,
    int polarity,
    FastRng& rng
) {
    VoyagePlan vp{};
    vp.active = 1;
    vp.waypoint_count = static_cast<uint32_t>(std::min<int>(n_legs + 1, kMaxWaypoints));
    double e = x0[0], n = x0[1], crs = x0[2];
    double spd0 = rng.uniform(speed_min, speed_max);
    {
        Waypoint& wp0 = vp.waypoints[0];
        wp0.id = 1;
        std::snprintf(wp0.label, sizeof(wp0.label), "WP0");
        wp0.east_m = e;
        wp0.north_m = n;
        wp0.planned_speed_mps = spd0;
    }
    for (uint32_t i = 1; i < vp.waypoint_count; ++i) {
        double len = rng.uniform(leg_min, leg_max);
        e += len * std::sin(crs);
        n += len * std::cos(crs);
        double spd = (rng.uniform01() < 0.35) ? rng.uniform(speed_min, speed_max) : spd0;
        Waypoint& wpi = vp.waypoints[i];
        wpi.id = i + 1;
        std::snprintf(wpi.label, sizeof(wpi.label), "WP%u", i);
        wpi.east_m = e;
        wpi.north_m = n;
        wpi.planned_speed_mps = spd;
        double turn_mag = rng.uniform(0.32, 1.55);
        int dir = (rng.uniform01() < 0.72) ? polarity : -polarity;
        if (dir == 0) dir = (rng.uniform01() < 0.5) ? 1 : -1;
        crs = wrap_pi(crs + dir * turn_mag);
    }
    return vp;
}

std::vector<N3SampleRecord> simulate_episode(
    int partition_id,
    int episode_id,
    int vessel_id,
    uint64_t seed,
    int maneuver_id,
    int polarity,
    const PhNeuralEngine* open_neural,
    const RuntimeModelConfig& open_cfg,
    bool is_pilot_short
) {
    FastRng rng(seed);
    bool is_ood = (partition_id == 4);
    bool is_calm_nominal = (!is_ood && maneuver_id == 0 && (rng.uniform01() < 0.40));
    bool force_nominal = is_calm_nominal || (!is_ood && (rng.uniform01() < 0.22));
    TrueVesselPlant plant = sample_vessel_plant(partition_id, rng, force_nominal);

    // Scenario environmental parameters
    bool use_wind = is_calm_nominal ? false : (!force_nominal ? (rng.uniform01() < 0.85) : (rng.uniform01() < 0.30));
    double wind_spd = 0.0;
    if (use_wind) {
        wind_spd = is_ood ? rng.uniform(13.5, 22.0) : rng.uniform(2.0, 12.5);
    }
    double wind_dir = rng.uniform(-kPi, kPi);
    Vec2 base_wind{wind_spd * std::sin(wind_dir), wind_spd * std::cos(wind_dir)};
    Vec2 wind_gust{0.0, 0.0};
    Vec2 wind_en = base_wind;
    bool emit_wind_valid = is_calm_nominal ? true : (is_ood ? (rng.uniform01() < 0.80) : (rng.uniform01() < 0.90));

    double cur_spd = is_calm_nominal ? 0.0 : (is_ood ? rng.uniform(0.4, 1.4) : rng.uniform(0.05, 0.55));
    double cur_dir = rng.uniform(-kPi, kPi);
    Vec2 base_cur{cur_spd * std::sin(cur_dir), cur_spd * std::cos(cur_dir)};

    // Time-varying background hydrodynamic wave/current moment
    Vec3 d_wave_cur = is_calm_nominal ? Vec3{0.0, 0.0, 0.0} : Vec3{
        rng.uniform(-4.5e3, 4.5e3),
        rng.uniform(-7.0e3, 7.0e3),
        rng.uniform(-5.5e4, 5.5e4)
    };
    Vec3 d_wave_mean = d_wave_cur;
    double wave_tau = rng.uniform(25.0, 85.0);
    double wave_sig_u = is_calm_nominal ? 0.0 : ((force_nominal ? 2.5e3 : 4.5e3) * (is_ood ? 2.2 : 1.0));
    double wave_sig_v = is_calm_nominal ? 0.0 : ((force_nominal ? 4.0e3 : 7.5e3) * (is_ood ? 2.2 : 1.0));
    double wave_sig_r = is_calm_nominal ? 0.0 : ((force_nominal ? 2.2e4 : 4.2e4) * (is_ood ? 2.2 : 1.0));

    double psi0 = rng.uniform(-kPi, kPi);
    double u0 = (maneuver_id == 0 || maneuver_id == 5 || maneuver_id == 6)
        ? rng.uniform(is_ood ? 1.8 : 2.6, is_ood ? 9.2 : 7.6)
        : rng.uniform(4.2, 7.4);
    double init_rps = open_rps_for_speed(u0);
    State6 truth{0.0, 0.0, psi0, u0, 0.0, 0.0};

    RoutePlanner rp;
    SimulatedVesselController ctrl;
    ctrl.reset(init_rps, 0.0);
    Control4 act_cur{0.0, init_rps, 0.0, 0.0};

    // Manoeuvre schedule
    double t_ev1 = rng.uniform(28.0, 110.0);
    double t_ev2 = t_ev1 + rng.uniform(75.0, 130.0);
    double turn_delta1 = static_cast<double>(polarity) * rng.uniform(0.28, 2.35);
    double turn_delta2 = static_cast<double>(-polarity) * rng.uniform(0.25, 1.40);
    double spd1 = u0;
    double spd2 = rng.uniform(2.2, 7.6);
    double spd3 = rng.uniform(2.8, 7.6);
    double zz_period = rng.uniform(26.0, 52.0);
    double zz_amp_az = rng.uniform(0.14, 0.30);
    double tc_az = static_cast<double>(-polarity) * rng.uniform(0.16, is_ood ? 0.40 : 0.33);
    double tc_rps = rng.uniform(13.0, 23.0);

    if (maneuver_id == 7) {
        rp.set_plan(build_random_route(truth, 950.0, 2000.0, 3.8, 7.4, 7, polarity, rng));
    } else if (maneuver_id == 8) {
        rp.set_plan(build_random_route(truth, 380.0, 780.0, 4.0, 7.2, 10, polarity, rng));
    } else if (maneuver_id == 10) {
        // Off-track recovery: place initial ship offset laterally and skewed onto leg
        VoyagePlan vp_rec = build_random_route(truth, 2400.0, 3200.0, u0, u0, 4, polarity, rng);
        double lat_off = static_cast<double>(polarity) * rng.uniform(160.0, 480.0);
        double perp_e = std::cos(psi0), perp_n = -std::sin(psi0);
        truth[0] = lat_off * perp_e;
        truth[1] = lat_off * perp_n;
        truth[2] = wrap_pi(psi0 + static_cast<double>(polarity) * rng.uniform(0.15, 0.55));
        rp.set_plan(vp_rec);
    } else {
        rp.set_plan(build_random_route(truth, 4000.0, 6000.0, u0, u0, 4, polarity, rng));
    }

    // Coastal radar landmarks surrounding the trajectory
    std::array<StationaryLandmark, kMaxLandmarks> landmarks{};
    uint32_t lm_cnt = 12;
    for (uint32_t i = 0; i < lm_cnt; ++i) {
        double ang = (2.0 * kPi * i) / lm_cnt + rng.uniform(-0.15, 0.15);
        double rad = rng.uniform(1200.0, 4500.0);
        auto& lm = landmarks[i];
        lm.id = 9000u + i;
        std::snprintf(lm.label, sizeof(lm.label), "LM%u", i);
        lm.east_m = rad * std::sin(ang);
        lm.north_m = rad * std::cos(ang);
        lm.height_m = 18.0;
        lm.rcs = 0.85;
        lm.racon_code = (i < 4) ? static_cast<char>('A' + i) : '\0';
    }

    auto ekf_ptr = std::make_unique<DisturbanceObserverEKF>(VesselParams::default_open_patrol());
    auto ring_ptr = std::make_unique<CausalHistoryRing>();
    auto predictor_ptr = std::make_unique<TrajectoryPredictor>();
    auto snap_ptr = std::make_unique<TelemetrySnapshot>();
    auto& ekf = *ekf_ptr;
    auto& ring = *ring_ptr;
    auto& predictor = *predictor_ptr;
    auto& snap = *snap_ptr;
    predictor.configure(open_cfg, open_neural);

    double gnss_outage_start = (!is_calm_nominal && rng.uniform01() < (is_ood ? 0.35 : 0.16)) ? rng.uniform(55.0, 200.0) : 1e9;
    double gnss_outage_dur = is_ood ? rng.uniform(25.0, 42.0) : rng.uniform(10.0, 22.0);
    bool had_gnss_outage = (gnss_outage_start < 1e8);

    const double ep_dur_s = is_pilot_short ? 320.0 : 400.0;
    const double dt_s = 0.2;  // 5 Hz sensor/control/truth integration; push ring every 1.0 s
    const int n_steps = static_cast<int>(std::llround(ep_dur_s / dt_s));

    struct StepSnap {
        double time_s = 0.0;
        State6 truth{};
        Control4 ctrl{};
        EstimatedVesselState est{};
        CausalSample sample{};
        bool win_valid = false;
        std::unique_ptr<NeuralInputWindow> win;
    };
    std::vector<StepSnap> hist;
    hist.reserve(static_cast<size_t>(n_steps) + 1);

    uint32_t seq_gnss = 0, seq_gyro = 0, seq_log = 0;
    double last_gnss = -1e9, last_radar = -1e9;
    double az_slew_state = 0.0, rps_slew_state = init_rps;
    bool c_init = false;
    double crs_smooth = psi0, spd_smooth = u0;

    for (int st = 1; st <= n_steps; ++st) {
        double ts = st * dt_s;

        // 1. Evolve weather/wave forces consistently
        double aw = std::exp(-dt_s / 18.0);
        double sw = is_calm_nominal ? 0.0 : ((is_ood ? 1.5 : 0.7) * std::sqrt(std::max(0.0, 1.0 - aw * aw)));
        wind_gust[0] = aw * wind_gust[0] + rng.normal(sw);
        wind_gust[1] = aw * wind_gust[1] + rng.normal(sw);
        wind_en = {base_wind[0] + wind_gust[0], base_wind[1] + wind_gust[1]};

        double dw = std::exp(-dt_s / wave_tau);
        double d_sd = std::sqrt(std::max(0.0, 1.0 - dw * dw));
        d_wave_cur[0] = d_wave_mean[0] + dw * (d_wave_cur[0] - d_wave_mean[0]) + rng.normal(wave_sig_u * d_sd);
        d_wave_cur[1] = d_wave_mean[1] + dw * (d_wave_cur[1] - d_wave_mean[1]) + rng.normal(wave_sig_v * d_sd);
        d_wave_cur[2] = d_wave_mean[2] + dw * (d_wave_cur[2] - d_wave_mean[2]) + rng.normal(wave_sig_r * d_sd);
        Vec3 d_swell = {
            d_wave_cur[0] + (use_wind ? 1.5e3 * std::sin(0.09 * ts) : 0.0),
            d_wave_cur[1] + (use_wind ? 2.5e3 * std::cos(0.07 * ts) : 0.0),
            d_wave_cur[2] + (use_wind ? 1.8e4 * std::sin(0.08 * ts) : 0.0),
        };

        // 2. Compute control policy for manoeuvre family
        RouteProgress rprog = rp.evaluate_and_advance(truth);
        Control4 cmd_ctrl{};
        if (maneuver_id == 3 && ts >= 18.0 && ts < 220.0) {
            // Turning circle direct helm
            double max_d = 0.05 * dt_s;
            az_slew_state += clamp_val(tc_az - az_slew_state, -max_d, max_d);
            rps_slew_state += clamp_val(tc_rps - rps_slew_state, -1.2 * dt_s, 1.2 * dt_s);
            cmd_ctrl = {az_slew_state, rps_slew_state, az_slew_state, az_slew_state};
        } else if (maneuver_id == 4 && ts >= 16.0) {
            int half_cyc = static_cast<int>((ts - 16.0) / zz_period);
            int sgn = ((half_cyc % 2 == 0) ? 1 : -1) * ((polarity == 0) ? 1 : -polarity);
            double tgt_az = sgn * zz_amp_az;
            double max_d = 0.052 * dt_s;
            az_slew_state += clamp_val(tgt_az - az_slew_state, -max_d, max_d);
            rps_slew_state += clamp_val(init_rps - rps_slew_state, -1.2 * dt_s, 1.2 * dt_s);
            cmd_ctrl = {az_slew_state, rps_slew_state, az_slew_state, az_slew_state};
        } else {
            double des_crs = psi0;
            double des_spd = u0;
            if (maneuver_id == 0) {
                des_crs = psi0;
                des_spd = u0;
            } else if (maneuver_id == 1 || maneuver_id == 2) {
                if (ts >= t_ev2) des_crs = wrap_pi(psi0 + turn_delta1 + turn_delta2);
                else if (ts >= t_ev1) des_crs = wrap_pi(psi0 + turn_delta1);
            } else if (maneuver_id == 5) {
                if (ts >= t_ev2) des_spd = spd3;
                else if (ts >= t_ev1) des_spd = spd2;
                else des_spd = spd1;
            } else if (maneuver_id == 6) {
                if (ts >= t_ev2) { des_crs = wrap_pi(psi0 + turn_delta1 + turn_delta2); des_spd = spd3; }
                else if (ts >= t_ev1) { des_crs = wrap_pi(psi0 + turn_delta1); des_spd = spd2; }
            } else if (maneuver_id == 7 || maneuver_id == 8 || maneuver_id == 10) {
                des_crs = rprog.heading_setpoint_rad;
                des_spd = rprog.planned_speed_mps;
            } else if (maneuver_id == 9) {
                // Synthetic COLREG avoidance excursion & recovery
                if (ts >= t_ev1 && ts < t_ev1 + 65.0) {
                    des_crs = wrap_pi(psi0 + static_cast<double>(polarity) * rng.uniform(0.38, 0.78));
                    des_spd = std::max(2.5, u0 * 0.75);
                } else if (ts >= t_ev1 + 65.0) {
                    des_crs = psi0;
                    des_spd = u0;
                }
            }
            if (!c_init) {
                crs_smooth = des_crs; spd_smooth = des_spd; c_init = true;
            } else {
                double max_dc = 0.045 * dt_s;
                crs_smooth = wrap_pi(crs_smooth + clamp_val(wrap_pi(des_crs - crs_smooth), -max_dc, max_dc));
                double max_ds = 0.22 * dt_s;
                spd_smooth += clamp_val(des_spd - spd_smooth, -max_ds, max_ds);
            }
            auto v_en = body_to_earth_vel({truth[3], truth[4]}, truth[2]);
            double cog = (std::hypot(v_en[0], v_en[1]) > 0.5) ? std::atan2(v_en[0], v_en[1]) : truth[2];
            double crab = clamp_val(wrap_pi(cog - truth[2]), -0.35, 0.35);
            double tgt_psi = wrap_pi(crs_smooth - crab);
            double herr = wrap_pi(tgt_psi - truth[2]);
            double des_r = clamp_val(0.08 * herr, -0.032, 0.032);
            double cmd_az = clamp_val(-0.42 * herr - 6.8 * (des_r - truth[5]), is_ood ? -0.38 : -0.28, is_ood ? 0.38 : 0.28);
            double tgt_rps = open_rps_for_speed(spd_smooth) + clamp_val(2.2 * (spd_smooth - truth[3]), -4.5, 4.0);
            tgt_rps = clamp_val(tgt_rps, 3.5, 26.5);
            az_slew_state += clamp_val(cmd_az - az_slew_state, -0.048 * dt_s, 0.048 * dt_s);
            rps_slew_state += clamp_val(tgt_rps - rps_slew_state, -1.6 * dt_s, 1.6 * dt_s);
            cmd_ctrl = {az_slew_state, rps_slew_state, az_slew_state, az_slew_state};
        }

        // First-order actuator servo lag on physical plant
        if (plant.servo_tau_s > 1e-3) {
            double alpha_a = 1.0 - std::exp(-dt_s / plant.servo_tau_s);
            for (int k = 0; k < 4; ++k) act_cur[k] += alpha_a * (cmd_ctrl[k] - act_cur[k]);
        } else {
            act_cur = cmd_ctrl;
        }

        // 3. Advance true vessel dynamics (consistent wind + wave + current forcing)
        Vec3 total_f = compute_ground_truth_forcing(plant, truth, wind_en, base_cur, d_swell);
        truth = base_imex_step(plant.vp, truth, act_cur, dt_s, total_f);
        truth[2] = wrap_pi(truth[2]);

        // 4. Generate noisy causal telemetry snapshot & run real DO-EKF
        snap = TelemetrySnapshot{};
        snap.tick_seq = static_cast<uint64_t>(st);
        snap.sim_time_s = ts;
        snap.reset_epoch = 1;
        snap.darus_calibrated = 1;
        snap.own_truth = truth;
        snap.actuators = act_cur;
        snap.wind_valid = emit_wind_valid ? 1 : 0;
        snap.wind_en = emit_wind_valid
            ? Vec2{wind_en[0] + rng.normal(0.15), wind_en[1] + rng.normal(0.15)}
            : Vec2{0.0, 0.0};
        snap.current_en = base_cur;

        bool gnss_active = !(ts >= gnss_outage_start && ts <= gnss_outage_start + gnss_outage_dur);
        if (gnss_active && (st == 1 || (ts - last_gnss) >= 0.199)) {
            last_gnss = ts;
            ++seq_gnss;
            snap.gnss_pos = {1, 1, seq_gnss, ts, ts, {truth[0] + rng.normal(0.55), truth[1] + rng.normal(0.55), 0.0}, {0.81, 0.81, 1.0}};
            auto ve = body_to_earth_vel({truth[3], truth[4]}, truth[2]);
            snap.gnss_vel_earth = {1, 1, seq_gnss, ts, ts, {ve[0] + rng.normal(0.04), ve[1] + rng.normal(0.04), 0.0}, {0.015, 0.015, 1.0}};
        }
        ++seq_gyro;
        snap.gyro_heading = {1, 1, seq_gyro, ts, ts, {wrap_pi(truth[2] + rng.normal(0.0025)), 0.0, 0.0}, {2.5e-5, 1.0, 1.0}};
        snap.gyro_rot = {1, 1, seq_gyro, ts, ts, {truth[5] + rng.normal(0.0008), 0.0, 0.0}, {4e-6, 1.0, 1.0}};
        ++seq_log;
        snap.speed_log_body = {1, 1, seq_log, ts, ts, {truth[3] + rng.normal(0.035), truth[4] + rng.normal(0.035), 0.0}, {0.0036, 0.0036, 1.0}};

        snap.landmark_count = lm_cnt;
        for (uint32_t i = 0; i < lm_cnt; ++i) snap.landmarks[i] = landmarks[i];
        if (!gnss_active || (ts - last_radar) >= 0.999) {
            last_radar = ts;
            uint32_t rc = 0;
            for (uint32_t i = 0; i < lm_cnt && rc < kMaxRadarDetections; ++i) {
                double dx = landmarks[i].east_m - truth[0], dy = landmarks[i].north_m - truth[1];
                double r_lm = std::hypot(dx, dy);
                if (r_lm > 6500.0) continue;
                double b_lm = wrap_pi(std::atan2(dx, dy) - truth[2]);
                snap.radar_detections[rc++] = {landmarks[i].id, 1, landmarks[i].racon_code, ts,
                                               std::max(5.0, r_lm + rng.normal(4.5)),
                                               wrap_pi(b_lm + rng.normal(0.007)), 6.0, 0.010, 0.95};
            }
            snap.radar_det_count = rc;
        }

        EstimatedVesselState est = ekf.process_snapshot(snap);
        StepSnap item;
        item.time_s = ts;
        item.truth = truth;
        item.ctrl = act_cur;
        item.est = est;
        if (est.initialized) {
            item.sample = CausalSample{
                est.sim_time_s, est.state9[0], est.state9[1], est.state9[2],
                est.state9[3], est.state9[4], est.state9[5],
                est.actuators, est.wind_en, est.wind_valid
            };
            ring.push(item.sample);
            if (ring.size() >= 3) {
                item.win = std::make_unique<NeuralInputWindow>();
                item.win_valid = ring.build_window(
                    VesselParams::default_open_patrol(),
                    {est.state9[6], est.state9[7], est.state9[8]},
                    *item.win,
                    &item.sample
                );
            }
        }
        hist.push_back(std::move(item));
    }

    // Extract clean non-overlapping-target future windows at >= 10s stride (plus cold-start samples t>=6s)
    std::vector<int> sample_indices;
    // Every step st is 0.2s -> 1s is 5 steps, 120s future is 600 steps
    const int kFutSteps = 120 * 5;
    int max_start = static_cast<int>(hist.size()) - kFutSteps - 1;
    // Cold start indices + regular stride indices
    std::vector<int> candidates;
    for (int idx = 30; idx <= max_start; ) {  // start at >= 6.0s
        if (idx < 250) {
            candidates.push_back(idx);
            idx += 75;  // every 15s during cold-start/warmup (6, 21, 36s)
        } else {
            candidates.push_back(idx);
            idx += (is_pilot_short ? 90 : 85);  // every 17s in full 400s mode (~17 windows/ep)
        }
    }

    std::vector<N3SampleRecord> out;
    out.reserve(candidates.size());
    for (int idx : candidates) {
        const StepSnap& s0 = hist[static_cast<size_t>(idx)];
        if (!s0.win_valid || !s0.win || !s0.est.initialized) continue;
        const NeuralInputWindow& win0 = *s0.win;
        // Skip invalid numeric values just in case
        bool ok = true;
        for (double v : win0.x0) if (!std::isfinite(v)) ok = false;
        if (!ok) continue;

        N3SampleRecord rec{};
        rec.partition_id = partition_id;
        rec.episode_id = episode_id;
        rec.vessel_id = vessel_id;
        rec.scenario_seed = seed;
        rec.maneuver_id = maneuver_id;
        rec.polarity = polarity;
        rec.gnss_outage_flag = had_gnss_outage ? 1 : 0;
        rec.wind_valid = static_cast<int32_t>(win0.wind_valid > 0.5 ? 1 : 0);
        rec.t0_s = static_cast<float>(s0.time_s);
        rec.hist_len_s = static_cast<float>(std::min(120.0, s0.time_s));
        rec.mass_scale = static_cast<float>(plant.mass_scale);
        rec.damp_scale = static_cast<float>(plant.damp_scale);
        rec.prop_scale = static_cast<float>(plant.prop_scale);
        rec.wind_speed_mps = static_cast<float>(std::hypot(win0.wind_en[0], win0.wind_en[1]));
        rec.cur_speed_mps = static_cast<float>(cur_spd);
        rec.is_nominal_vessel = plant.is_nominal ? 1.0f : 0.0f;
        rec.m_scale_u = static_cast<float>(plant.m_scale_u);
        rec.m_scale_v = static_cast<float>(plant.m_scale_v);
        rec.m_scale_r = static_cast<float>(plant.m_scale_r);
        rec.is_calm_nominal = is_calm_nominal ? 1.0f : 0.0f;

        for (int i = 0; i < 6; ++i) {
            rec.x0[i] = static_cast<float>(win0.x0[i]);
            rec.x0_truth[i] = static_cast<float>(s0.truth[i]);
        }
        for (int i = 0; i < 3; ++i) rec.d0[i] = static_cast<float>(win0.d0[i]);
        for (int i = 0; i < 4; ++i) rec.ctrl0[i] = static_cast<float>(win0.ctrl0[i]);
        for (int i = 0; i < 2; ++i) rec.wind_en[i] = static_cast<float>(win0.wind_en[i]);
        rec.backtest_err = static_cast<float>(win0.backtest_err);
        rec.ar0_abs = static_cast<float>(win0.ar0_abs);
        for (int i = 0; i < 12; ++i) rec.ood_feats[i] = static_cast<float>(win0.ood_feats[i]);
        std::copy(win0.ms_fast.begin(), win0.ms_fast.end(), rec.ms_fast);
        std::copy(win0.ms_maneuver.begin(), win0.ms_maneuver.end(), rec.ms_maneuver);
        std::copy(win0.ms_momentum.begin(), win0.ms_momentum.end(), rec.ms_momentum);
        std::copy(win0.ms_persistent.begin(), win0.ms_persistent.end(), rec.ms_persistent);
        for (int i = 0; i < 4; ++i) rec.ms_avail[i] = win0.ms_avail[i];
        for (int i = 0; i < 300 * 3; ++i) rec.nu_kin[i] = static_cast<float>(win0.nu_kin[static_cast<size_t>(i)]);
        std::copy(win0.hist_seq.begin(), win0.hist_seq.end(), rec.hist_seq);
        rec.vel_acc[0] = static_cast<float>(win0.ve0_fd);
        rec.vel_acc[1] = static_cast<float>(win0.vn0_fd);
        rec.vel_acc[2] = static_cast<float>(win0.ve0_acc);
        rec.vel_acc[3] = static_cast<float>(win0.vn0_acc);
        rec.vel_acc[4] = static_cast<float>(win0.ax0);
        rec.vel_acc[5] = static_cast<float>(win0.ay0);

        Controls120 future_ctrl{};
        double max_abs_daz = 0.0;
        double onset_t = 120.0;
        bool found_onset = false;
        int active_ticks = 0;
        double az_m0 = 0.5 * (win0.ctrl0[2] + win0.ctrl0[3]);
        for (int k = 0; k < 120; ++k) {
            const StepSnap& sf = hist[static_cast<size_t>(idx + (k + 1) * 5)];
            rec.gt_rel_traj[k * 6 + 0] = static_cast<float>(sf.truth[0] - win0.x0[0]);
            rec.gt_rel_traj[k * 6 + 1] = static_cast<float>(sf.truth[1] - win0.x0[1]);
            rec.gt_rel_traj[k * 6 + 2] = static_cast<float>(sf.truth[2]);
            rec.gt_rel_traj[k * 6 + 3] = static_cast<float>(sf.truth[3]);
            rec.gt_rel_traj[k * 6 + 4] = static_cast<float>(sf.truth[4]);
            rec.gt_rel_traj[k * 6 + 5] = static_cast<float>(sf.truth[5]);
            for (int c = 0; c < 4; ++c) {
                rec.gt_ctrl[k * 4 + c] = static_cast<float>(sf.ctrl[c]);
                future_ctrl[static_cast<size_t>(k * 4 + c)] = sf.ctrl[c];
            }
            double az_m = 0.5 * (sf.ctrl[2] + sf.ctrl[3]);
            double daz = std::abs(wrap_pi(az_m - az_m0));
            if (daz > max_abs_daz) max_abs_daz = daz;
            if (!found_onset && daz > 0.03) { found_onset = true; onset_t = static_cast<double>(k + 1); }
            if (daz > 0.02) ++active_ticks;
        }
        double dpsi_60 = wrap_pi(hist[static_cast<size_t>(idx + 60 * 5)].truth[2] - s0.truth[2]);
        float dir_cls = (dpsi_60 < -0.08) ? 0.0f : ((dpsi_60 > 0.08) ? 2.0f : 1.0f);
        rec.gt_event[0] = (max_abs_daz > 0.04) ? 1.0f : 0.0f;
        rec.gt_event[1] = static_cast<float>(found_onset ? onset_t : 120.0);
        rec.gt_event[2] = static_cast<float>(max_abs_daz);
        rec.gt_event[3] = static_cast<float>(active_ticks) / 120.0f;
        rec.gt_event[4] = dir_cls;

        auto to_rel = [&](const Trajectory120& tr, float* dst) {
            for (int k = 0; k < 120; ++k) {
                dst[k * 6 + 0] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 0)] - win0.x0[0]);
                dst[k * 6 + 1] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 1)] - win0.x0[1]);
                dst[k * 6 + 2] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 2)]);
                dst[k * 6 + 3] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 3)]);
                dst[k * 6 + 4] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 4)]);
                dst[k * 6 + 5] = static_cast<float>(tr[static_cast<size_t>(k * 6 + 5)]);
            }
        };

        to_rel(predictor.run_const_vel(win0), rec.base_cv);
        to_rel(predictor.run_ctrv(win0), rec.base_ctrv);
        to_rel(predictor.run_const_accel(win0), rec.base_cacc);
        to_rel(predictor.run_pure_physics(win0, false, nullptr), rec.base_t3_causal);
        to_rel(predictor.run_pure_physics(win0, true, &future_ctrl), rec.base_t3_cond);
        if (open_neural && open_neural->is_ready()) {
            auto ob = predictor.predict_ownship(s0.est, win0, PredictionTier::TIER4_HYBRID_PH_V3, true);
            to_rel(ob.trajectory, rec.base_open_b3);
        } else {
            std::copy(rec.base_t3_causal, rec.base_t3_causal + 120 * 6, rec.base_open_b3);
        }
        out.push_back(rec);
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    static_assert(sizeof(N3DatasetHeader) == 32);
    std::string out_dir;
    std::string cfg_path = "models/open_runtime_config.json";
    std::string w_path = "models/nereus_open_baseline.nrtw";
    int n_train_ep = 110;
    int n_val_ep = 33;
    int n_cal_ep = 33;
    int n_test_ep = 33;
    int n_ood_ep = 22;
    int threads = 16;
    uint64_t base_seed = 20261208ULL;
    bool pilot_short = true;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--out-dir" && i + 1 < argc) out_dir = argv[++i];
        else if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
        else if (a == "--weights" && i + 1 < argc) w_path = argv[++i];
        else if (a == "--train-ep" && i + 1 < argc) n_train_ep = std::stoi(argv[++i]);
        else if (a == "--val-ep" && i + 1 < argc) n_val_ep = std::stoi(argv[++i]);
        else if (a == "--cal-ep" && i + 1 < argc) n_cal_ep = std::stoi(argv[++i]);
        else if (a == "--test-ep" && i + 1 < argc) n_test_ep = std::stoi(argv[++i]);
        else if (a == "--ood-ep" && i + 1 < argc) n_ood_ep = std::stoi(argv[++i]);
        else if (a == "--threads" && i + 1 < argc) threads = std::max(1, std::stoi(argv[++i]));
        else if (a == "--seed" && i + 1 < argc) base_seed = std::stoull(argv[++i]);
        else if (a == "--full-dur") pilot_short = false;
    }
    if (out_dir.empty()) {
        std::cerr << "Missing --out-dir\n";
        return 1;
    }
    fs::create_directories(out_dir);

    RuntimeModelConfig open_cfg = RuntimeModelConfig::load_from_json_file(cfg_path);
    PhNeuralEngine open_neural;
    if (!open_neural.initialize(w_path, open_cfg)) {
        std::cerr << "Failed to initialize open baseline neural engine\n";
        return 1;
    }

    struct Task {
        int partition_id;
        int episode_id;
        int vessel_id;
        uint64_t seed;
        int maneuver_id;
        int polarity;
    };
    std::vector<Task> tasks;
    int counts[5] = {n_train_ep, n_val_ep, n_cal_ep, n_test_ep, n_ood_ep};
    int ep_global = 0;
    for (int part = 0; part < 5; ++part) {
        for (int k = 0; k < counts[part]; ++k) {
            int man = k % 11;
            int pol = ((k / 11) % 2 == 0) ? 1 : -1;
            int vid = (part + 1) * 100000 + k;
            uint64_t s = base_seed + static_cast<uint64_t>(part + 1) * 1000000ULL + static_cast<uint64_t>(k) * 101ULL;
            tasks.push_back({part, ep_global++, vid, s, man, pol});
        }
    }

    auto t_start = std::chrono::steady_clock::now();
    std::vector<std::vector<N3SampleRecord>> task_results(tasks.size());
    std::atomic<size_t> next_idx{0};
    std::vector<std::thread> workers;
    for (int w = 0; w < threads; ++w) {
        workers.emplace_back([&]() {
            auto tl_neural = std::make_unique<PhNeuralEngine>();
            tl_neural->initialize(w_path, open_cfg);
            while (true) {
                size_t idx = next_idx.fetch_add(1);
                if (idx >= tasks.size()) break;
                const auto& tk = tasks[idx];
                task_results[idx] = simulate_episode(
                    tk.partition_id, tk.episode_id, tk.vessel_id, tk.seed,
                    tk.maneuver_id, tk.polarity, tl_neural.get(), open_cfg, pilot_short
                );
            }
        });
    }
    for (auto& th : workers) th.join();

    // Write per-partition binary shards and manifest JSON
    const char* part_names[5] = {"train", "val", "cal", "test", "ood_test"};
    uint64_t part_records[5]{};
    uint64_t man_counts[5][11]{};
    for (size_t i = 0; i < tasks.size(); ++i) {
        const auto& tk = tasks[i];
        part_records[tk.partition_id] += task_results[i].size();
        for (const auto& rec : task_results[i]) {
            if (rec.maneuver_id >= 0 && rec.maneuver_id < 11) {
                ++man_counts[tk.partition_id][rec.maneuver_id];
            }
        }
    }

    for (int part = 0; part < 5; ++part) {
        std::string fpath = (fs::path(out_dir) / (std::string(part_names[part]) + ".bin")).string();
        std::ofstream ofs(fpath, std::ios::binary);
        N3DatasetHeader hdr{};
        std::memcpy(hdr.magic, "N3DS0001", 8);
        hdr.version = 1;
        hdr.record_bytes = static_cast<uint32_t>(sizeof(N3SampleRecord));
        hdr.num_records = part_records[part];
        hdr.base_seed = base_seed;
        ofs.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        for (size_t i = 0; i < tasks.size(); ++i) {
            if (tasks[i].partition_id != part) continue;
            const auto& v = task_results[i];
            if (!v.empty()) {
                ofs.write(reinterpret_cast<const char*>(v.data()),
                          static_cast<std::streamsize>(v.size() * sizeof(N3SampleRecord)));
            }
        }
    }

    double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    {
        std::ofstream mf(fs::path(out_dir) / "dataset_manifest.json");
        mf << "{\n";
        mf << "  \"record_bytes\": " << sizeof(N3SampleRecord) << ",\n";
        mf << "  \"base_seed\": " << base_seed << ",\n";
        mf << "  \"elapsed_s\": " << elapsed_s << ",\n";
        mf << "  \"threads\": " << threads << ",\n";
        mf << "  \"episode_duration_s\": " << (pilot_short ? 320.0 : 400.0) << ",\n";
        mf << "  \"partitions\": {\n";
        for (int p = 0; p < 5; ++p) {
            mf << "    \"" << part_names[p] << "\": {\"episodes\": " << counts[p]
               << ", \"windows\": " << part_records[p] << ", \"maneuver_counts\": [";
            for (int m = 0; m < 11; ++m) {
                mf << man_counts[p][m] << (m < 10 ? ", " : "");
            }
            mf << "]}" << (p < 4 ? "," : "") << "\n";
        }
        mf << "  }\n}\n";
    }

    uint64_t total_rec = part_records[0] + part_records[1] + part_records[2] + part_records[3] + part_records[4];
    std::cout << "Generated N3 dataset in " << elapsed_s << " s (" << threads << " threads): total_windows=" << total_rec
              << " [train=" << part_records[0] << ", val=" << part_records[1]
              << ", cal=" << part_records[2] << ", test=" << part_records[3]
              << ", ood_test=" << part_records[4] << "]\n";
    return 0;
}
