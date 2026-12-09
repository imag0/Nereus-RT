#include "nereus_rt/vessel_controller.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {

void SimulatedVesselController::reset(double init_rps, double init_az_rad) {
    az_smoothed_ = init_az_rad;
    rps_smoothed_ = init_rps;
    course_cmd_smoothed_ = 0.0;
    speed_cmd_smoothed_ = 6.0;
    course_init_ = false;
    last_az_sign_ = 0.0;
    cmd_reversal_count_ = 0;
}

double SimulatedVesselController::rps_for_speed_open(double target_speed_mps) {
    // Analytical steady-state equilibrium inverting twin-pod thrust against surge drag (26000*u + 15000*u^2)
    double v = std::max(0.0, target_speed_mps);
    double drag = 26000.0 * v + 15000.0 * v * v;
    double coeff = 2.0 * 1025.0 * (0.75 * 0.75 * 0.75 * 0.75) * 3.2;
    return clamp_val(std::sqrt(drag / coeff), 4.0, 26.0);
}

double SimulatedVesselController::rps_for_speed_darus(double target_speed_mps) {
    return rps_for_speed_open(target_speed_mps);
}

Control4 SimulatedVesselController::compute_control(
    double dt_s,
    double sim_time_s,
    const std::string& scenario_name,
    NavOperatingMode mode,
    const State6& truth,
    const RouteProgress& route,
    const CandidateManoeuvrePlan* exp_plan,
    uint8_t& out_leg,
    double& out_heading_sp_rad,
    bool& out_avoiding,
    bool& out_returning
) {
    out_avoiding = false;
    out_returning = false;
    out_leg = static_cast<uint8_t>(route.active_leg_idx);

    double desired_course = route.heading_setpoint_rad;
    double desired_speed = route.planned_speed_mps > 0.5 ? route.planned_speed_mps : 6.0;
    double max_az_cmd = 0.24;     // ~13.7 deg nominal helm limit for smooth commercial transits
    double max_az_rate = 0.045;   // rad/s physical slew rate

    if (mode == NavOperatingMode::SCRIPTED_ENCOUNTER) {
        // Reproducible scripted naval manoeuvres against ground truth (for prediction benchmarks)
        if (scenario_name == "turning_circle") {
            if (sim_time_s < 12.0) {
                desired_course = 0.0;
                out_leg = 0;
            } else if (sim_time_s < 95.0) {
                // Deliberate constant-rudder starboard turning circle trial (~18 deg)
                double cmd_az = -0.314;
                double max_d = 0.06 * dt_s;
                az_smoothed_ += clamp_val(cmd_az - az_smoothed_, -max_d, max_d);
                rps_smoothed_ += clamp_val(19.5 - rps_smoothed_, -1.0 * dt_s, 1.0 * dt_s);
                out_leg = 1;
                out_heading_sp_rad = truth[2];
                return {az_smoothed_, rps_smoothed_, az_smoothed_, az_smoothed_};
            } else {
                desired_course = wrap_pi(truth[2]);
                out_leg = 2;
            }
        } else {
            // Deterministic scripted coastal S-bend manoeuvre followed by route re-capture
            if (sim_time_s < 30.0) {
                desired_course = route.leg_course_rad;
                out_leg = 0;
            } else if (sim_time_s < 65.0) {
                desired_course = wrap_pi(route.leg_course_rad + 0.35);  // +20 deg starboard bend
                out_leg = 1;
            } else {
                desired_course = route.heading_setpoint_rad;  // return smoothly onto planned route
                out_leg = static_cast<uint8_t>(route.active_leg_idx);
                out_returning = std::abs(route.cross_track_error_m) > 25.0;
            }
        }
    } else if (mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE &&
               exp_plan != nullptr && exp_plan->experimental_enabled &&
               exp_plan->snapshot_valid != 0 &&
               (exp_plan->avoidance_state == AvoidanceState::MONITOR ||
                std::abs(sim_time_s - exp_plan->source_sim_time_s) <= 4.5)) {
        if (exp_plan->manoeuvre_active && !exp_plan->infeasible) {
            desired_course = (exp_plan->active_heading_mode == HeadingRefMode::RELATIVE_FIXED)
                ? wrap_pi(exp_plan->ref_heading_rad + exp_plan->course_offset_rad)
                : exp_plan->cmd_heading_rad;
            desired_speed = clamp_val(exp_plan->cmd_speed_mps, 1.2, 7.8);
            bool urgent_turn = std::abs(wrap_pi(desired_course - truth[2])) > 0.65 ||
                               exp_plan->search_profile == SearchProfile::EMERGENCY ||
                               exp_plan->search_profile == SearchProfile::SWARM_SURVIVAL;
            max_az_cmd = urgent_turn ? 0.34 : 0.26;
            max_az_rate = urgent_turn ? 0.055 : 0.040;
            out_avoiding = true;
        } else if (exp_plan->infeasible && exp_plan->emergency_action_active) {
            // Least-risk emergency braking/evasion while explicitly reporting unresolved risk
            desired_course = exp_plan->cmd_heading_rad;
            desired_speed = clamp_val(exp_plan->cmd_speed_mps, 0.8, 7.6);
            max_az_cmd = 0.36;
            max_az_rate = 0.060;
            out_avoiding = true;
        } else if (exp_plan->returning_to_route != 0 &&
                   exp_plan->avoidance_state == AvoidanceState::RECOVER) {
            desired_course = exp_plan->cmd_heading_rad;
            desired_speed = clamp_val(exp_plan->cmd_speed_mps, 2.0, 7.6);
            max_az_cmd = 0.25;
            max_az_rate = 0.042;
            out_returning = true;
        } else {
            desired_course = route.heading_setpoint_rad;
            desired_speed = (exp_plan->infeasible && exp_plan->speed_reduction_selected)
                ? clamp_val(exp_plan->cmd_speed_mps, 1.2, route.planned_speed_mps)
                : route.planned_speed_mps;
            out_returning = (exp_plan->avoidance_state == AvoidanceState::RECOVER) ||
                            (exp_plan->avoidance_state == AvoidanceState::CLEAR) ||
                            (exp_plan->returning_to_route != 0);
        }
    } else {
        // Default ROUTE_FOLLOWING: persistent commercial voyage plan along LOS corridor
        desired_course = route.heading_setpoint_rad;
        desired_speed = route.planned_speed_mps;
    }

    // Smooth tactical course & speed slew so avoidance/recovery transitions never jerk rudder
    if (!course_init_) {
        course_cmd_smoothed_ = desired_course;
        speed_cmd_smoothed_ = desired_speed;
        course_init_ = true;
    } else if (mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE) {
        bool urgent_crs = (exp_plan != nullptr) &&
                          (exp_plan->emergency_action_active ||
                           exp_plan->search_profile == SearchProfile::EMERGENCY ||
                           exp_plan->search_profile == SearchProfile::SWARM_SURVIVAL ||
                           std::abs(wrap_pi(desired_course - course_cmd_smoothed_)) > 0.70);
        double max_d_crs = (urgent_crs ? 0.056 : 0.038) * dt_s;
        course_cmd_smoothed_ = wrap_pi(course_cmd_smoothed_ + clamp_val(wrap_pi(desired_course - course_cmd_smoothed_), -max_d_crs, max_d_crs));
        double max_d_spd = (desired_speed < speed_cmd_smoothed_ ? 0.28 : 0.16) * dt_s;
        speed_cmd_smoothed_ += clamp_val(desired_speed - speed_cmd_smoothed_, -max_d_spd, max_d_spd);
        desired_course = course_cmd_smoothed_;
        desired_speed = speed_cmd_smoothed_;
    } else {
        course_cmd_smoothed_ = desired_course;
        speed_cmd_smoothed_ = desired_speed;
    }

    // Drift/crab-angle compensation so wind/current pushes track along planned course cleanly
    auto v_en = body_to_earth_vel({truth[3], truth[4]}, truth[2]);
    double cog = (std::hypot(v_en[0], v_en[1]) > 0.5) ? std::atan2(v_en[0], v_en[1]) : truth[2];
    double drift_crab = clamp_val(wrap_pi(cog - truth[2]), -0.35, 0.35);
    double target_psi = wrap_pi(desired_course - drift_crab);
    out_heading_sp_rad = target_psi;

    // PD heading controller (positive azimuth yields negative yaw rate r in se2_physics)
    double hdg_err = wrap_pi(target_psi - truth[2]);
    double r_lim_ctrl = (mode == NavOperatingMode::EXPERIMENTAL_AVOIDANCE && exp_plan != nullptr &&
                         (exp_plan->emergency_action_active || exp_plan->search_profile == SearchProfile::SWARM_SURVIVAL))
                        ? 0.038
                        : 0.028;
    double desired_r = clamp_val(0.08 * hdg_err, -r_lim_ctrl, r_lim_ctrl);
    double r_err = desired_r - truth[5];
    double cmd_az = clamp_val(-0.42 * hdg_err - 6.8 * r_err, -max_az_cmd, max_az_cmd);

    double cur_sign = (std::abs(cmd_az) > 0.045) ? (cmd_az > 0.0 ? 1.0 : -1.0) : 0.0;
    if (cur_sign != 0.0 && last_az_sign_ != 0.0 && cur_sign != last_az_sign_) {
        ++cmd_reversal_count_;
    }
    if (cur_sign != 0.0) last_az_sign_ = cur_sign;

    double target_rps = rps_for_speed_open(desired_speed) + clamp_val(2.2 * (desired_speed - truth[3]), -4.5, 4.0);
    target_rps = clamp_val(target_rps, 3.5, 26.5);

    double max_daz = max_az_rate * dt_s;
    double max_drps = 1.6 * dt_s;
    az_smoothed_ += clamp_val(cmd_az - az_smoothed_, -max_daz, max_daz);
    rps_smoothed_ += clamp_val(target_rps - rps_smoothed_, -max_drps, max_drps);
    return {az_smoothed_, rps_smoothed_, az_smoothed_, az_smoothed_};
}

}  // namespace nereus_rt
