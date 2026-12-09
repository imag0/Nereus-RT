#include "nereus_rt/telemetry.hpp"
#include "nereus_rt/json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <numeric>
#include <sstream>

namespace nereus_rt {
namespace {

void step_traffic_vessel(
    SimTrafficActor& act,
    const State6& own_truth,
    const Vec2& vo_en,
    double dt_s,
    double sim_time_s,
    const Vec2& current_en,
    const Vec2& wind_en,
    TrafficBehaviorPreset preset,
    bool force_full_mmg,
    uint32_t& out_mmg_cnt
) {
    if (!act.active) return;

    double de_o = own_truth[0] - act.state[0];
    double dn_o = own_truth[1] - act.state[1];
    double rng_own = std::hypot(de_o, dn_o);

    double desired_psi = act.nominal_heading_rad;
    double desired_spd = act.desired_speed_mps * act.avoid_speed_scale;

    if (act.behavior_policy == TargetBehaviorPolicy::ANCHORED_DRIFTING ||
        act.nav_status == VesselNavStatus::AT_ANCHOR ||
        act.nav_status == VesselNavStatus::MOORED) {
        // Gently weathervane around anchor chain without drifting away
        desired_psi = wrap_pi(std::atan2(-wind_en[0], -wind_en[1]) + 0.08 * std::sin(0.03 * sim_time_s + act.wobble_phase_rad));
        desired_spd = 0.0;
        act.state[0] += (act.anchor_e - act.state[0]) * clamp_val(0.08 * dt_s, 0.0, 0.25);
        act.state[1] += (act.anchor_n - act.state[1]) * clamp_val(0.08 * dt_s, 0.0, 0.25);
    } else if (act.is_swarm || act.behavior_policy == TargetBehaviorPolicy::ADVERSARIAL_SWARM) {
        // Adversarial swarm mode: smooth bounded physical pursuit / intercept lead
        double lead_t = clamp_val(rng_own / std::max(3.0, act.desired_speed_mps + 4.0), 4.0, 28.0);
        double aim_e = own_truth[0] + vo_en[0] * lead_t;
        double aim_n = own_truth[1] + vo_en[1] * lead_t;
        desired_psi = std::atan2(aim_e - act.state[0], aim_n - act.state[1]);
        desired_spd = std::min(act.max_speed_mps, act.desired_speed_mps * 1.18);
    } else if (act.behavior_policy == TargetBehaviorPolicy::FISHING_ERRATIC) {
        desired_psi = wrap_pi(act.nominal_heading_rad +
                              act.turn_amplitude_rad * std::sin(act.turn_freq_rad_s * sim_time_s + act.wobble_phase_rad) +
                              act.avoid_offset_rad);
    } else {
        // COLREG / ownship encounter policy
        desired_psi = (preset == TrafficBehaviorPreset::NON_COOPERATIVE)
            ? act.nominal_heading_rad
            : wrap_pi(act.nominal_heading_rad + act.avoid_offset_rad);

        if (rng_own < 1800.0 && act.nav_status != VesselNavStatus::NOT_UNDER_COMMAND) {
            auto vt_en = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
            double rvx = vo_en[0] - vt_en[0];
            double rvy = vo_en[1] - vt_en[1];
            double rv2 = rvx * rvx + rvy * rvy;
            double tcpa = (rv2 > 0.04) ? clamp_val(-(de_o * rvx + dn_o * rvy) / rv2, 0.0, 200.0) : 999.0;
            double cpa = std::hypot(de_o + rvx * tcpa, dn_o + rvy * tcpa);
            double rel_o2t = wrap_pi(std::atan2(-de_o, -dn_o) - own_truth[2]);
            double h_diff = std::abs(wrap_pi(act.state[2] - own_truth[2]));

            bool is_global_override = (preset == TrafficBehaviorPreset::COOPERATIVE_COLREG ||
                                       preset == TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE ||
                                       preset == TrafficBehaviorPreset::NON_COOPERATIVE);
            bool cooperative = (preset == TrafficBehaviorPreset::COOPERATIVE_COLREG) ||
                               (!is_global_override &&
                                (act.behavior_policy == TargetBehaviorPolicy::CAUTIOUS_COLREG ||
                                 act.behavior_policy == TargetBehaviorPolicy::STANDARD_COLREG));
            bool blunder = (preset == TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE) ||
                           (!is_global_override &&
                            (act.behavior_policy == TargetBehaviorPolicy::BLUNDER_WRONG_WAY ||
                             act.behavior_policy == TargetBehaviorPolicy::LATE_MANOEUVRING));

            if (cooperative &&
                (is_global_override || (act.behavior_policy != TargetBehaviorPolicy::STEADY_TRANSIT &&
                                        act.behavior_policy != TargetBehaviorPolicy::NON_COOPERATIVE))) {
                double trigger_r = (act.behavior_policy == TargetBehaviorPolicy::CAUTIOUS_COLREG) ? 1550.0 : 1280.0;
                bool tgt_must_yield = (act.vessel_class == VesselClass::POWER_DRIVEN) &&
                                      ((h_diff > 2.65 && std::abs(rel_o2t) < 0.42) ||
                                       (rel_o2t < -0.16 && rel_o2t > -2.02));
                if (!act.give_way_responsive && tgt_must_yield &&
                    rng_own < trigger_r && cpa < 420.0 && tcpa < 160.0) {
                    act.give_way_responsive = true;
                    act.manoeuvre_at_s = sim_time_s + 2.5;
                    act.manoeuvre_delta_hdg_rad = 0.50;
                }
                if (act.give_way_responsive && sim_time_s >= act.manoeuvre_at_s) {
                    desired_psi = wrap_pi(act.nominal_heading_rad + act.manoeuvre_delta_hdg_rad + act.avoid_offset_rad);
                }
            } else if (blunder) {
                if (!act.give_way_responsive && rng_own < 780.0 && cpa < 350.0 && tcpa < 95.0) {
                    act.give_way_responsive = true;
                    act.manoeuvre_at_s = sim_time_s + 2.8;
                    act.manoeuvre_delta_hdg_rad = (act.behavior_policy == TargetBehaviorPolicy::LATE_MANOEUVRING &&
                                                   preset != TrafficBehaviorPreset::DELAYED_OR_INAPPROPRIATE)
                        ? 0.34
                        : -0.38;
                }
                if (act.give_way_responsive && sim_time_s >= act.manoeuvre_at_s) {
                    desired_psi = wrap_pi(act.nominal_heading_rad + act.manoeuvre_delta_hdg_rad);
                    desired_spd = std::min(act.max_speed_mps, act.desired_speed_mps * 1.15);
                }
            }
        }
    }

    act.target_heading_rad = desired_psi;

    if (desired_spd < 0.1) {
        act.sim_fidelity = 0;
        act.state[2] = wrap_pi(act.state[2] + clamp_val(wrap_pi(desired_psi - act.state[2]), -0.02, 0.02) * dt_s);
        act.state[3] *= std::exp(-0.5 * dt_s);
        act.state[4] *= std::exp(-0.5 * dt_s);
        act.state[5] *= std::exp(-0.8 * dt_s);
        return;
    }

    if (force_full_mmg || (rng_own <= 3800.0 && out_mmg_cnt < 64U) || (act.is_director_vessel && out_mmg_cnt < 96U)) {
        act.sim_fidelity = 2;
        ++out_mmg_cnt;
        double h_err = wrap_pi(desired_psi - act.state[2]);
        double u_eff = std::max(2.5, std::abs(act.state[3]));
        double r_lim = clamp_val(3.2 / std::max(45.0, act.loa_m), 0.018, 0.052);
        double r_des = clamp_val(0.36 * h_err, -r_lim, r_lim);
        double auth_scale = clamp_val(
            (act.loa_m / 90.0) * std::pow(6.0 / std::max(3.0, u_eff), 1.5),
            0.08, 1.8
        );
        double max_rud = act.is_swarm ? 0.34 : 0.25;
        double rud = clamp_val(auth_scale * (4.5 * (r_des - act.state[5]) + 0.65 * h_err), -max_rud, max_rud);
        double eq_rps = target_equilibrium_rps(act.mmg, desired_spd);
        double desired_rps = clamp_val(eq_rps + 0.35 * (desired_spd - act.state[3]), 0.35, 16.0);
        act.rudder_cmd = rud;
        act.rps_cmd = desired_rps;
        act.state = mmg_rk4_step(act.mmg, act.state, act.rudder_cmd, desired_rps, dt_s, current_en, wind_en);
    } else if (rng_own <= 5500.0 || act.is_swarm) {
        act.sim_fidelity = 1;
        double h_err = wrap_pi(desired_psi - act.state[2]);
        double max_rate = act.is_swarm ? 0.042 : 0.032;
        double target_r = clamp_val(0.35 * h_err, -max_rate, max_rate);
        act.state[5] += clamp_val(target_r - act.state[5], -0.04 * dt_s, 0.04 * dt_s);
        act.state[3] += (desired_spd - act.state[3]) * clamp_val(0.25 * dt_s, 0.0, 0.5);
        act.state[4] = -0.18 * act.state[5] * act.state[3];
        Vec3 nu{act.state[3], act.state[4], act.state[5]};
        se2_pose_step(act.state[0], act.state[1], act.state[2], nu, nu, dt_s, false);
        act.state[0] += current_en[0] * dt_s;
        act.state[1] += current_en[1] * dt_s;
    } else {
        act.sim_fidelity = 0;
        auto vg = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
        act.state[0] += (vg[0] + current_en[0]) * dt_s;
        act.state[1] += (vg[1] + current_en[1]) * dt_s;
    }
}

}  // namespace

void MaritimeScenarioGenerator::set_route_plan(const VoyagePlan& vp) {
    route_planner_.set_plan(vp);
}

void MaritimeScenarioGenerator::configure(
    const std::string& scenario_name,
    const VesselParams& own_vp,
    uint32_t target_count,
    uint64_t seed
) {
    scenario_name_ = scenario_name.empty() ? "port_approach" : scenario_name;
    env_preset_ = parse_environment_preset(scenario_name_);
    base_seed_ = (seed != 0ULL) ? seed : 20261215ULL;
    own_vp_ = own_vp;

    // Isolated PRNG streams so target density / director never perturbs weather or sensor streams
    uint64_t world_mix = base_seed_ ^ (static_cast<uint64_t>(env_preset_) * 0x9E3779B97F4A7C15ULL);
    rng_world_.seed(world_mix ^ 0xA0761D6478BD642FULL);
    rng_director_.seed(world_mix ^ 0xE7037ED1A0B428DBULL);
    rng_weather_.seed(base_seed_ ^ 0xBF58476D1CE4E5B9ULL);
    rng_sensor_.seed(base_seed_ ^ 0x517CC1B727220A95ULL);

    sim_time_s_ = 0.0;
    last_gnss_emit_s_ = -1e9;
    last_radar_emit_s_ = -1e9;
    last_op_plan_sim_s_ = -1e9;
    last_interact_s_ = -1e9;
    last_director_s_ = -1e9;
    cached_op_plan_valid_ = 0;
    tick_seq_ = 0;
    seq_gnss_ = seq_gyro_ = seq_log_ = 0;
    darus_replay_active_ = false;
    next_director_pattern_ = 0;
    director_encounters_total_ = 0;

    route_planner_.set_plan(RoutePlanner::build_preset_route(scenario_name_));
    controller_.reset(18.312, 0.0);

    own_truth_ = {0.0, 0.0, 0.0, 6.0, 0.0, 0.0};
    if (scenario_name_ == "narrow_channel" || env_preset_ == EnvironmentPreset::RESTRICTED_WATERS) {
        own_truth_[0] = 40.0;
    }
    own_ctrl_ = {0.0, 18.312, 0.0, 0.0};
    latest_progress_ = route_planner_.evaluate_and_advance(own_truth_);

    base_visibility_ = (scenario_name_ == "restricted_vis")
        ? VisibilityRegime::RESTRICTED_VISIBILITY
        : VisibilityRegime::IN_SIGHT;

    if (env_preset_ == EnvironmentPreset::SHIPPING_CORRIDORS) waterway_type_ = WaterwayType::TSS;
    else if (env_preset_ == EnvironmentPreset::RESTRICTED_WATERS) waterway_type_ = WaterwayType::NARROW_CHANNEL;
    else waterway_type_ = WaterwayType::OPEN_SEA;

    scenario_default_mode_ = (scenario_name_ == "turning_circle")
        ? NavOperatingMode::SCRIPTED_ENCOUNTER
        : NavOperatingMode::ROUTE_FOLLOWING;

    if (scenario_name_ == "heavy_weather") {
        base_current_en_ = {0.48, -0.22};
        base_wind_en_ = {11.8, -5.8};
    } else if (env_preset_ == EnvironmentPreset::OPEN_SEA) {
        base_current_en_ = {0.16, -0.05};
        base_wind_en_ = {5.2, -2.4};
    } else {
        base_current_en_ = {0.10, -0.04};
        base_wind_en_ = {3.8, -2.1};
    }
    wind_gust_en_ = {0.0, 0.0};
    wind_en_ = base_wind_en_;
    current_en_ = base_current_en_;

    build_world_features();
    spawn_landmarks();
    spawn_traffic(target_count, true);
}

bool MaritimeScenarioGenerator::load_darus_replay(const std::string& json_path) {
    std::ifstream ifs(json_path, std::ios::binary);
    if (!ifs) return false;
    std::ostringstream ss;
    ss << ifs.rdbuf();
    auto v = json::parse(ss.str());
    r_time_ = json::to_double_vec(v.get("time"));
    r_east_ = json::to_double_vec(v.get("east"));
    r_north_ = json::to_double_vec(v.get("north"));
    r_psi_ = json::to_double_vec(v.get("psi"));
    r_u_ = json::to_double_vec(v.get("u"));
    r_v_ = json::to_double_vec(v.get("v"));
    r_r_ = json::to_double_vec(v.get("r"));
    r_rud_ = json::to_double_vec(v.get("rudder"));
    r_rps_ = json::to_double_vec(v.get("rps"));
    r_azl_ = json::to_double_vec(v.get("az_l"));
    r_azr_ = json::to_double_vec(v.get("az_r"));
    if (v.contains("wind_e")) r_we_ = json::to_double_vec_nan(v.get("wind_e"));
    if (v.contains("wind_n")) r_wn_ = json::to_double_vec_nan(v.get("wind_n"));
    if (r_time_.size() < 20) return false;
    darus_replay_active_ = true;
    replay_idx_ = 0;
    return true;
}

TelemetrySnapshot MaritimeScenarioGenerator::step_and_emit(
    double dt_s,
    const FaultControlState& faults,
    const CandidateManoeuvrePlan* opt_exp_plan
) {
    auto tmp = std::make_unique<TelemetrySnapshot>();
    step_and_emit_into(dt_s, faults, *tmp, opt_exp_plan);
    return *tmp;
}

void MaritimeScenarioGenerator::step_and_emit_into(
    double dt_s,
    const FaultControlState& faults,
    TelemetrySnapshot& snap,
    const CandidateManoeuvrePlan* opt_exp_plan
) {
    std::string req_scen(faults.scenario_name);
    uint64_t req_seed = (faults.world_seed != 0ULL) ? faults.world_seed : base_seed_;
    if ((!req_scen.empty() && req_scen != scenario_name_) ||
        faults.reset_epoch != active_reset_epoch_ ||
        req_seed != base_seed_) {
        std::string use_sc = req_scen.empty() ? scenario_name_ : req_scen;
        uint32_t req_tgt = (faults.target_vessel_count > 0) ? faults.target_vessel_count : desired_target_count_;
        swarm_enabled_ = faults.swarm_enabled;
        swarm_ratio_pct_ = faults.swarm_ratio_pct;
        configure(use_sc, own_vp_, req_tgt, req_seed);
        active_reset_epoch_ = faults.reset_epoch;
    }

    ++tick_seq_;
    sim_time_s_ += dt_s;

    if (faults.target_vessel_count > 0 && faults.target_vessel_count != desired_target_count_) {
        spawn_traffic(faults.target_vessel_count, false);
    }
    if (faults.swarm_enabled != swarm_enabled_ || faults.swarm_ratio_pct != swarm_ratio_pct_) {
        apply_swarm_assignments(faults.swarm_enabled, faults.swarm_ratio_pct);
    }

    // Ornstein-Uhlenbeck wind gust + semi-diurnal tidal current evolution (strictly weather RNG stream)
    double alpha_w = std::exp(-dt_s / 18.0);
    double sig_w = (scenario_name_ == "heavy_weather") ? 1.4 : 0.45;
    double step_sd = sig_w * std::sqrt(std::max(0.0, 1.0 - alpha_w * alpha_w));
    wind_gust_en_[0] = alpha_w * wind_gust_en_[0] + rng_weather_.normal(step_sd);
    wind_gust_en_[1] = alpha_w * wind_gust_en_[1] + rng_weather_.normal(step_sd);
    wind_en_[0] = base_wind_en_[0] + wind_gust_en_[0];
    wind_en_[1] = base_wind_en_[1] + wind_gust_en_[1];
    current_en_[0] = base_current_en_[0] + 0.05 * std::sin(0.0022 * sim_time_s_);
    current_en_[1] = base_current_en_[1] + 0.04 * std::cos(0.0018 * sim_time_s_);

    NavOperatingMode active_mode = faults.nav_mode;
    if (scenario_name_ == "turning_circle" && faults.nav_mode == NavOperatingMode::ROUTE_FOLLOWING) {
        active_mode = NavOperatingMode::SCRIPTED_ENCOUNTER;
    }

    VisibilityRegime vis = faults.restricted_visibility_active
        ? VisibilityRegime::RESTRICTED_VISIBILITY
        : base_visibility_;

    latest_progress_ = route_planner_.evaluate_and_advance(own_truth_);
    extend_route_if_needed();

    uint8_t cur_leg = static_cast<uint8_t>(latest_progress_.active_leg_idx);
    double hdg_sp = latest_progress_.heading_setpoint_rad;
    bool exp_avoiding = false, exp_returning = false;

    if (darus_replay_active_ && !r_time_.empty()) {
        size_t idx = std::min(r_time_.size() - 1, static_cast<size_t>(sim_time_s_));
        own_truth_ = {r_east_[idx], r_north_[idx], r_psi_[idx], r_u_[idx], r_v_[idx], r_r_[idx]};
        own_ctrl_ = {r_rud_[idx], r_rps_[idx], r_azl_[idx], r_azr_[idx]};
        if (idx < r_we_.size() && std::isfinite(r_we_[idx]) && std::isfinite(r_wn_[idx])) {
            wind_en_ = {r_we_[idx], r_wn_[idx]};
        }
        replay_idx_ = idx;
    } else {
        own_ctrl_ = controller_.compute_control(
            dt_s, sim_time_s_, scenario_name_, active_mode,
            own_truth_, latest_progress_, opt_exp_plan,
            cur_leg, hdg_sp, exp_avoiding, exp_returning
        );
        latest_progress_.exp_avoidance_active = exp_avoiding ? 1 : 0;
        latest_progress_.returning_to_route = exp_returning ? 1 : 0;

        Vec3 dist_env{};
        if (scenario_name_ == "heavy_weather") {
            dist_env = {
                1.3e4 * std::sin(0.06 * sim_time_s_) + 5.5e3,
                1.9e4 * std::cos(0.045 * sim_time_s_) - 4.0e3,
                1.1e5 * std::sin(0.05 * sim_time_s_)
            };
        } else if (env_preset_ == EnvironmentPreset::OPEN_SEA || scenario_name_ == "turning_circle") {
            dist_env = {
                1.5e3 * std::sin(0.03 * sim_time_s_),
                2.0e3 * std::cos(0.025 * sim_time_s_),
                1.2e4 * std::sin(0.04 * sim_time_s_)
            };
        } else {
            dist_env = {
                3.2e3 * std::sin(0.04 * sim_time_s_),
                4.8e3 * std::cos(0.03 * sim_time_s_),
                3.4e4 * std::sin(0.05 * sim_time_s_)
            };
        }
        own_truth_ = base_imex_step(own_vp_, own_truth_, own_ctrl_, dt_s, dist_env);
        own_truth_[2] = wrap_pi(own_truth_[2]);
    }

    // World behavior updates: target-to-target spatial interactions, optional Encounter Director, rolling horizon
    step_target_interactions();
    step_encounter_director(faults.encounter_director_enabled != 0);
    maintain_rolling_horizon(faults);

    auto vo_en_t = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);
    bool full_mmg_all = (traffic_.size() <= 128U);
    mmg_active_count_ = 0;
    const size_t n_actors = traffic_.size();
    const bool slice_far = (n_actors > static_cast<size_t>(kMaxVessels)) && (dt_s > 0.0) && (dt_s <= 0.03);
    const size_t slice_idx = static_cast<size_t>(tick_seq_ % 5ULL);
    constexpr double kNearFieldSq = 4500.0 * 4500.0;
    for (size_t i = 0; i < n_actors; ++i) {
        auto& act = traffic_[i];
        if (!act.active) continue;
        double de = act.state[0] - own_truth_[0];
        double dn = act.state[1] - own_truth_[1];
        double r2 = de * de + dn * dn;
        if (slice_far && r2 > kNearFieldSq && !act.is_director_vessel && !act.is_swarm) {
            if ((i % 5U) != slice_idx) continue;
            act.sim_fidelity = 0;
            if (act.behavior_policy == TargetBehaviorPolicy::ANCHORED_DRIFTING ||
                act.nav_status == VesselNavStatus::AT_ANCHOR ||
                act.nav_status == VesselNavStatus::MOORED) {
                continue;
            }
            double bdt = 5.0 * dt_s;
            auto vg = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
            act.state[0] += (vg[0] + current_en_[0]) * bdt;
            act.state[1] += (vg[1] + current_en_[1]) * bdt;
            continue;
        }
        step_traffic_vessel(
            act, own_truth_, vo_en_t, dt_s, sim_time_s_,
            current_en_, wind_en_, faults.traffic_behavior, full_mmg_all, mmg_active_count_
        );
    }

    // Refresh ownship operational autopilot forward control schedule every 0.25s for separate E4_E1 plan-conditioned preview
    if (!darus_replay_active_ && (sim_time_s_ - last_op_plan_sim_s_) >= 0.24) {
        last_op_plan_sim_s_ = sim_time_s_;
        RoutePlanner sim_rp = route_planner_;
        SimulatedVesselController sim_ctrl = controller_;
        State6 sim_x = own_truth_;
        double t_plan = sim_time_s_;
        for (int s = 0; s < kHorizonSteps; ++s) {
            RouteProgress rp_s = sim_rp.evaluate_and_advance(sim_x);
            uint8_t dummy_leg = 0;
            double dummy_hsp = 0.0;
            bool dummy_av = false, dummy_ret = false;
            Control4 c_s = sim_ctrl.compute_control(
                1.0, t_plan, scenario_name_, active_mode,
                sim_x, rp_s, opt_exp_plan,
                dummy_leg, dummy_hsp, dummy_av, dummy_ret
            );
            for (int k = 0; k < 4; ++k) cached_op_plan_[s * 4 + k] = c_s[k];
            sim_x = base_imex_step(own_vp_, sim_x, c_s, 1.0, {0.0, 0.0, 0.0});
            sim_x[2] = wrap_pi(sim_x[2]);
            t_plan += 1.0;
        }
        cached_op_plan_valid_ = 1;
    }

    // Emit realistic multi-rate causal sensor observations directly into caller snapshot
    snap = TelemetrySnapshot{};
    snap.tick_seq = tick_seq_;
    snap.sim_time_s = sim_time_s_;
    snap.reset_epoch = faults.reset_epoch;
    snap.darus_calibrated = 1;
    snap.control_leg = cur_leg;
    snap.nav_mode = active_mode;
    snap.visibility = vis;
    snap.waterway = waterway_type_;
    snap.env_preset = env_preset_;
    snap.world_seed = base_seed_;
    snap.traffic_behavior = faults.traffic_behavior;
    snap.operational_plan_valid = cached_op_plan_valid_;
    if (cached_op_plan_valid_) snap.operational_plan = cached_op_plan_;
    snap.route_progress = latest_progress_;
    snap.own_truth = own_truth_;
    snap.actuators = own_ctrl_;
    // Synthetic ownship truth steps via base_imex_step(..., dist_env) without DaRUS aerodynamic w_f;
    // only emit non-zero ownship wind telemetry during real DaRUS replay so predictors do not apply phantom wind torque.
    snap.wind_en = darus_replay_active_ ? wind_en_ : Vec2{0.0, 0.0};
    snap.current_en = current_en_;
    snap.wind_valid = 1;
    snap.simulated_vessel_count = static_cast<uint32_t>(traffic_.size());
    snap.mmg_active_count = mmg_active_count_;
    snap.swarm_active_count = swarm_active_count_;
    snap.spawn_events_total = spawn_events_total_;
    snap.despawn_events_total = despawn_events_total_;
    snap.director_encounters_total = director_encounters_total_;

    double meas_acq = faults.telemetry_delay_active ? (sim_time_s_ - 1.6) : sim_time_s_;
    bool emit_gnss_now = (!faults.gnss_denied) &&
                         ((tick_seq_ == 1) || (dt_s >= 0.15) || ((sim_time_s_ - last_gnss_emit_s_) >= 0.199));

    if (emit_gnss_now) {
        last_gnss_emit_s_ = sim_time_s_;
        ++seq_gnss_;
        double spoofing_e = faults.gnss_corrupted ? (38.0 + 4.0 * std::sin(sim_time_s_)) : 0.0;
        double spoofing_n = faults.gnss_corrupted ? (-29.0 + 3.0 * std::cos(sim_time_s_)) : 0.0;
        snap.gnss_pos.present = 1;
        snap.gnss_pos.valid = 1;
        snap.gnss_pos.sequence = seq_gnss_;
        snap.gnss_pos.acquisition_s = meas_acq;
        snap.gnss_pos.receipt_s = sim_time_s_;
        snap.gnss_pos.value[0] = own_truth_[0] + rng_sensor_.normal(0.55) + spoofing_e;
        snap.gnss_pos.value[1] = own_truth_[1] + rng_sensor_.normal(0.55) + spoofing_n;
        snap.gnss_pos.variance[0] = 0.81;
        snap.gnss_pos.variance[1] = 0.81;

        auto v_en = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);
        snap.gnss_vel_earth.present = 1;
        snap.gnss_vel_earth.valid = 1;
        snap.gnss_vel_earth.sequence = seq_gnss_;
        snap.gnss_vel_earth.acquisition_s = meas_acq;
        snap.gnss_vel_earth.receipt_s = sim_time_s_;
        snap.gnss_vel_earth.value[0] = v_en[0] + rng_sensor_.normal(0.04) + (faults.gnss_corrupted ? 3.5 : 0.0);
        snap.gnss_vel_earth.value[1] = v_en[1] + rng_sensor_.normal(0.04) - (faults.gnss_corrupted ? 2.5 : 0.0);
        snap.gnss_vel_earth.variance[0] = 0.015;
        snap.gnss_vel_earth.variance[1] = 0.015;
    }

    ++seq_gyro_;
    snap.gyro_heading.present = 1;
    snap.gyro_heading.valid = 1;
    snap.gyro_heading.sequence = seq_gyro_;
    snap.gyro_heading.acquisition_s = sim_time_s_;
    snap.gyro_heading.receipt_s = sim_time_s_;
    snap.gyro_heading.value[0] = wrap_pi(own_truth_[2] + rng_sensor_.normal(0.0025));
    snap.gyro_heading.variance[0] = 0.005 * 0.005;

    snap.gyro_rot.present = 1;
    snap.gyro_rot.valid = 1;
    snap.gyro_rot.sequence = seq_gyro_;
    snap.gyro_rot.acquisition_s = sim_time_s_;
    snap.gyro_rot.receipt_s = sim_time_s_;
    snap.gyro_rot.value[0] = own_truth_[5] + rng_sensor_.normal(0.0008);
    snap.gyro_rot.variance[0] = 0.002 * 0.002;

    ++seq_log_;
    snap.speed_log_body.present = 1;
    snap.speed_log_body.valid = 1;
    snap.speed_log_body.sequence = seq_log_;
    snap.speed_log_body.acquisition_s = sim_time_s_;
    snap.speed_log_body.receipt_s = sim_time_s_;
    snap.speed_log_body.value[0] = own_truth_[3] + rng_sensor_.normal(0.035);
    snap.speed_log_body.value[1] = own_truth_[4] + rng_sensor_.normal(0.035);
    snap.speed_log_body.variance[0] = 0.06 * 0.06;
    snap.speed_log_body.variance[1] = 0.06 * 0.06;

    snap.landmark_count = landmark_count_;
    for (uint32_t i = 0; i < landmark_count_; ++i) snap.landmarks[i] = landmarks_[i];

    bool emit_radar_now = (!faults.radar_denied) &&
                          ((tick_seq_ == 1) || (dt_s >= 0.45) || ((sim_time_s_ - last_radar_emit_s_) >= 0.499) || faults.gnss_denied);
    if (emit_radar_now) {
        last_radar_emit_s_ = sim_time_s_;
        uint32_t r_cnt = 0;
        for (uint32_t i = 0; i < landmark_count_ && r_cnt < kMaxRadarDetections; ++i) {
            double dx = landmarks_[i].east_m - own_truth_[0];
            double dy = landmarks_[i].north_m - own_truth_[1];
            double rng = std::hypot(dx, dy);
            if (rng > 6500.0) continue;
            double brg = wrap_pi(std::atan2(dx, dy) - own_truth_[2]);
            PolarRadarDetection det;
            det.target_id = landmarks_[i].id;
            det.is_landmark = 1;
            det.racon_code = landmarks_[i].racon_code;
            det.timestamp_s = sim_time_s_;
            det.range_m = std::max(5.0, rng + rng_sensor_.normal(4.5));
            det.rel_bearing_rad = wrap_pi(brg + rng_sensor_.normal(0.007));
            det.range_std_m = 6.0;
            det.bearing_std_rad = 0.010;
            det.confidence = 0.95;
            snap.radar_detections[r_cnt++] = det;
        }
        snap.radar_det_count = r_cnt;
    }

    // Single-pass priority ranking (zero per-tick heap allocations) into tracked active window (<= kMaxVessels) + background markers
    size_t n_world = traffic_.size();
    rank_buf_.resize(n_world);
    for (size_t i = 0; i < n_world; ++i) {
        const auto& a = traffic_[i];
        double de = a.state[0] - own_truth_[0];
        double dn = a.state[1] - own_truth_[1];
        double r2 = de * de + dn * dn;
        double sc = 0.0;
        if (r2 > 2.5e7) {
            sc = std::sqrt(r2);
        } else {
            double rng = std::sqrt(r2);
            auto vt = body_to_earth_vel({a.state[3], a.state[4]}, a.state[2]);
            double rvx = vt[0] - vo_en_t[0], rvy = vt[1] - vo_en_t[1];
            double rv2 = rvx * rvx + rvy * rvy;
            double tcpa = (rv2 > 0.04) ? clamp_val(-(de * rvx + dn * rvy) / rv2, 0.0, 180.0) : 0.0;
            double cpa = std::hypot(de + rvx * tcpa, dn + rvy * tcpa);
            sc = std::min(rng, cpa + 0.25 * rng);
        }
        if (a.is_swarm) sc *= 0.85;
        if (a.is_director_vessel) sc *= 0.80;
        rank_buf_[i] = {sc, static_cast<uint32_t>(i)};
    }

    uint32_t emit_n = static_cast<uint32_t>(std::min(n_world, static_cast<size_t>(kMaxVessels)));
    if (n_world > static_cast<size_t>(kMaxVessels)) {
        std::nth_element(
            rank_buf_.begin(),
            rank_buf_.begin() + static_cast<ptrdiff_t>(kMaxVessels),
            rank_buf_.end(),
            [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; }
        );
    }
    snap.traffic_count = emit_n;
    snap.tracked_vessel_count = emit_n;
    for (uint32_t out_i = 0; out_i < emit_n; ++out_i) {
        const auto& act = traffic_[rank_buf_[out_i].second];
        TrafficVesselTelemetry tv;
        tv.vessel_id = act.vessel_id;
        std::memcpy(tv.name, act.name, sizeof(tv.name));
        tv.active = 1;
        tv.has_ais = act.has_ais;
        tv.has_radar = faults.radar_denied ? 0 : 1;
        tv.ais_status_discrepancy = act.ais_status_discrepancy;
        tv.vessel_class = act.vessel_class;
        tv.nav_status = act.nav_status;
        tv.archetype = act.archetype;
        tv.behavior_policy = act.behavior_policy;
        tv.is_swarm = act.is_swarm;
        tv.sim_fidelity = act.sim_fidelity;
        tv.loa_m = act.loa_m;
        tv.beam_m = act.beam_m;
        tv.state = act.state;
        tv.state[0] += rng_sensor_.normal(1.2);
        tv.state[1] += rng_sensor_.normal(1.2);
        auto vg = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
        tv.sog_mps = std::hypot(vg[0], vg[1]);
        tv.cog_rad = wrap_pi(std::atan2(vg[0], vg[1]));
        tv.pos_std_m = faults.radar_denied ? 6.0 : (vis == VisibilityRegime::RESTRICTED_VISIBILITY ? 4.5 : 2.5);
        tv.timestamp_s = sim_time_s_;
        snap.traffic[out_i] = tv;
    }

    uint32_t bg_cnt = 0;
    if (n_world > emit_n) {
        size_t rem = n_world - emit_n;
        size_t stride = std::max<size_t>(1, rem / static_cast<size_t>(kMaxBgMarkers));
        for (size_t k = emit_n; k < n_world && bg_cnt < static_cast<uint32_t>(kMaxBgMarkers); k += stride) {
            const auto& act = traffic_[rank_buf_[k].second];
            BackgroundVesselMarker m{};
            m.east_m = static_cast<float>(act.state[0]);
            m.north_m = static_cast<float>(act.state[1]);
            m.psi_rad = static_cast<float>(act.state[2]);
            m.archetype = static_cast<uint8_t>(act.archetype);
            m.is_swarm = act.is_swarm;
            snap.bg_markers[bg_cnt++] = m;
        }
    }
    snap.bg_marker_count = bg_cnt;
}

}  // namespace nereus_rt
