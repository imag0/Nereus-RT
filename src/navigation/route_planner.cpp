#include "nereus_rt/route.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace nereus_rt {
namespace {

Waypoint make_wp(
    uint32_t id,
    const char* label,
    double east_m,
    double north_m,
    double speed_mps,
    double turn_r = 260.0,
    double arr_r = 115.0,
    double xtd_lim = 120.0
) {
    Waypoint wp;
    wp.id = id;
    std::snprintf(wp.label, sizeof(wp.label), "%s", label ? label : "WP");
    wp.east_m = east_m;
    wp.north_m = north_m;
    wp.planned_speed_mps = speed_mps;
    wp.turn_radius_m = turn_r;
    wp.arrival_radius_m = arr_r;
    wp.xtd_limit_m = xtd_lim;
    return wp;
}

}  // namespace

void RoutePlanner::recompute_wp_ids(VoyagePlan& vp) {
    for (uint32_t i = 0; i < vp.waypoint_count && i < kMaxWaypoints; ++i) {
        vp.waypoints[i].id = i + 1;
        if (vp.waypoints[i].label[0] == '\0') {
            std::snprintf(vp.waypoints[i].label, sizeof(vp.waypoints[i].label), "WP_%u", i + 1);
        }
    }
}

VoyagePlan RoutePlanner::build_preset_route(const std::string& preset_or_scenario) {
    VoyagePlan vp;
    vp.version = 1;
    vp.active = 1;
    vp.reversed = 0;
    vp.loop_route = 0;
    vp.active_leg_idx = 0;

    if (preset_or_scenario == "open_sea" || preset_or_scenario == "straight_cruise") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Open-Sea Transit");
        vp.waypoint_count = 4;
        vp.waypoints[0] = make_wp(1, "WP1_DEPART", 0.0, 0.0, 6.05);
        vp.waypoints[1] = make_wp(2, "WP2_OFFSHORE", 0.0, 1800.0, 6.05);
        vp.waypoints[2] = make_wp(3, "WP3_CHANNEL", 0.0, 4200.0, 6.10);
        vp.waypoints[3] = make_wp(4, "WP4_DEST", 0.0, 7200.0, 6.00);
    } else if (preset_or_scenario == "coastal_waters" || preset_or_scenario == "heavy_weather") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Coastal Shelf Passage");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "HEADLAND_S", 0.0, 0.0, 6.00);
        vp.waypoints[1] = make_wp(2, "REEF_CLEAR", -180.0, 1450.0, 6.05);
        vp.waypoints[2] = make_wp(3, "SKERRY_LEG", 140.0, 3150.0, 6.10);
        vp.waypoints[3] = make_wp(4, "SOUND_APP", 380.0, 5100.0, 5.95);
        vp.waypoints[4] = make_wp(5, "COAST_PORT", 260.0, 7400.0, 5.80);
    } else if (preset_or_scenario == "shipping_corridors" || preset_or_scenario == "tss_corridor" ||
               preset_or_scenario == "tss_fairway" || preset_or_scenario == "crossing_lanes" ||
               preset_or_scenario == "crossing_swarm") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Traffic Lane Fairway");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "TSS_ENTRY", 0.0, 0.0, 6.05, 280.0, 120.0, 140.0);
        vp.waypoints[1] = make_wp(2, "TSS_DOGLEG", 0.0, 1400.0, 6.05, 280.0, 120.0, 140.0);
        vp.waypoints[2] = make_wp(3, "TSS_FAIRWAY", 260.0, 3000.0, 6.15, 280.0, 120.0, 140.0);
        vp.waypoints[3] = make_wp(4, "TSS_EXIT", 260.0, 4900.0, 6.05, 280.0, 120.0, 140.0);
        vp.waypoints[4] = make_wp(5, "DEST_HARBOR", 40.0, 7000.0, 5.80, 260.0, 130.0, 140.0);
    } else if (preset_or_scenario == "restricted_waters" || preset_or_scenario == "narrow_channel") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Restricted Fairway Channel");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "CH_GATE_S", 40.0, 0.0, 5.60, 240.0, 100.0, 85.0);
        vp.waypoints[1] = make_wp(2, "CH_BEND_1", 55.0, 1400.0, 5.60, 240.0, 100.0, 85.0);
        vp.waypoints[2] = make_wp(3, "CH_REACH_2", 180.0, 2800.0, 5.70, 240.0, 100.0, 85.0);
        vp.waypoints[3] = make_wp(4, "CH_EXIT_N", 180.0, 4500.0, 5.80, 240.0, 100.0, 95.0);
        vp.waypoints[4] = make_wp(5, "PILOT_STN", 80.0, 6400.0, 5.50, 240.0, 120.0, 110.0);
    } else if (preset_or_scenario == "fishing_grounds") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "North Bank Transit");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "BANK_S", 0.0, 0.0, 5.95, 260.0, 115.0, 150.0);
        vp.waypoints[1] = make_wp(2, "TRAWL_EDGE", -120.0, 1650.0, 5.95, 260.0, 115.0, 150.0);
        vp.waypoints[2] = make_wp(3, "SHOAL_WEST", -320.0, 3450.0, 6.00, 260.0, 115.0, 150.0);
        vp.waypoints[3] = make_wp(4, "BANK_NORTH", 120.0, 5350.0, 6.05, 260.0, 115.0, 150.0);
        vp.waypoints[4] = make_wp(5, "DEEP_OUT", 160.0, 7600.0, 6.00, 260.0, 130.0, 160.0);
    } else if (preset_or_scenario == "anchorage") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Anchorage Corridor");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "ROADS_S", 0.0, 0.0, 5.50, 260.0, 115.0, 130.0);
        vp.waypoints[1] = make_wp(2, "BASIN_W", -90.0, 1350.0, 5.55, 260.0, 115.0, 130.0);
        vp.waypoints[2] = make_wp(3, "ANCHOR_CLR", 160.0, 2900.0, 5.65, 260.0, 115.0, 130.0);
        vp.waypoints[3] = make_wp(4, "PILOT_DROP", 240.0, 4700.0, 5.80, 260.0, 120.0, 140.0);
        vp.waypoints[4] = make_wp(5, "SEA_LANE", 80.0, 6800.0, 5.90, 260.0, 130.0, 150.0);
    } else if (preset_or_scenario == "mixed_maritime" || preset_or_scenario == "stress_density_128") {
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Mixed Sea Fairway");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "SEA_GATE", 0.0, 0.0, 6.05);
        vp.waypoints[1] = make_wp(2, "FEEDER_1", 80.0, 1500.0, 6.05);
        vp.waypoints[2] = make_wp(3, "CONVERGE", 340.0, 3200.0, 6.10);
        vp.waypoints[3] = make_wp(4, "COAST_RUN", 260.0, 5100.0, 6.05);
        vp.waypoints[4] = make_wp(5, "HORIZON_N", 120.0, 7400.0, 6.00);
    } else {
        // Default commercial "port_approach", "restricted_vis", "turning_circle"
        std::snprintf(vp.route_name, sizeof(vp.route_name), "Port Approach Alpha");
        vp.waypoint_count = 5;
        vp.waypoints[0] = make_wp(1, "PILOT_BOARD", 0.0, 0.0, 6.02);
        vp.waypoints[1] = make_wp(2, "OUTER_BUOY", 0.0, 950.0, 6.02);
        vp.waypoints[2] = make_wp(3, "FAIRWAY_BEND", 460.0, 2150.0, 6.10);
        vp.waypoints[3] = make_wp(4, "INNER_REACH", 460.0, 3950.0, 5.95);
        vp.waypoints[4] = make_wp(5, "BERTH_SECTOR", 260.0, 5800.0, 5.50);
    }
    return vp;
}

void RoutePlanner::set_plan(const VoyagePlan& plan) {
    uint32_t ver = plan_.version + 1;
    plan_ = plan;
    plan_.version = std::max(ver, plan.version);
    if (plan_.waypoint_count < 2) {
        plan_ = build_preset_route("port_approach");
        plan_.version = ver;
    }
    if (plan_.active_leg_idx >= plan_.waypoint_count - 1) {
        plan_.active_leg_idx = 0;
    }
    recompute_wp_ids(plan_);
}

void RoutePlanner::reset_voyage() {
    plan_.active_leg_idx = 0;
    plan_.active = 1;
    ++plan_.version;
}

bool RoutePlanner::add_waypoint(double east_m, double north_m, double speed_mps, const std::string& label) {
    if (plan_.waypoint_count >= kMaxWaypoints) return false;
    uint32_t idx = plan_.waypoint_count++;
    std::string lbl = label.empty() ? ("WP_" + std::to_string(idx + 1)) : label;
    plan_.waypoints[idx] = make_wp(idx + 1, lbl.c_str(), east_m, north_m, clamp_val(speed_mps, 2.0, 10.0));
    ++plan_.version;
    return true;
}

bool RoutePlanner::move_waypoint(uint32_t wp_id, double east_m, double north_m) {
    for (uint32_t i = 0; i < plan_.waypoint_count; ++i) {
        if (plan_.waypoints[i].id == wp_id) {
            plan_.waypoints[i].east_m = east_m;
            plan_.waypoints[i].north_m = north_m;
            ++plan_.version;
            return true;
        }
    }
    return false;
}

bool RoutePlanner::delete_waypoint(uint32_t wp_id) {
    if (plan_.waypoint_count <= 2) return false;
    uint32_t rm = plan_.waypoint_count;
    for (uint32_t i = 0; i < plan_.waypoint_count; ++i) {
        if (plan_.waypoints[i].id == wp_id) { rm = i; break; }
    }
    if (rm >= plan_.waypoint_count) return false;
    for (uint32_t i = rm; i + 1 < plan_.waypoint_count; ++i) {
        plan_.waypoints[i] = plan_.waypoints[i + 1];
    }
    --plan_.waypoint_count;
    if (plan_.active_leg_idx >= plan_.waypoint_count - 1) {
        plan_.active_leg_idx = plan_.waypoint_count - 2;
    }
    recompute_wp_ids(plan_);
    ++plan_.version;
    return true;
}

bool RoutePlanner::set_planned_speed(double speed_mps, uint32_t wp_id) {
    double spd = clamp_val(speed_mps, 2.0, 10.0);
    bool updated = false;
    for (uint32_t i = 0; i < plan_.waypoint_count; ++i) {
        if (wp_id == 0 || plan_.waypoints[i].id == wp_id) {
            plan_.waypoints[i].planned_speed_mps = spd;
            updated = true;
        }
    }
    if (updated) ++plan_.version;
    return updated;
}

bool RoutePlanner::reverse_route() {
    if (plan_.waypoint_count < 2) return false;
    for (uint32_t i = 0; i < plan_.waypoint_count / 2; ++i) {
        std::swap(plan_.waypoints[i], plan_.waypoints[plan_.waypoint_count - 1 - i]);
    }
    plan_.reversed = plan_.reversed ? 0 : 1;
    plan_.active_leg_idx = 0;
    recompute_wp_ids(plan_);
    ++plan_.version;
    return true;
}

void RoutePlanner::set_active(bool on) {
    plan_.active = on ? 1 : 0;
    ++plan_.version;
}

RouteProgress RoutePlanner::evaluate_and_advance(const State6& vessel_state) {
    RouteProgress rp;
    rp.route_version = plan_.version;
    if (plan_.waypoint_count < 2) return rp;

    const auto& dest = plan_.waypoints[plan_.waypoint_count - 1];
    std::snprintf(rp.final_dest_label, sizeof(rp.final_dest_label), "%s", dest.label);

    uint32_t leg = std::min(plan_.active_leg_idx, plan_.waypoint_count - 2);

    // Advance waypoints cleanly when vessel enters arrival or wheel-over turn zone
    for (int guard = 0; guard < static_cast<int>(plan_.waypoint_count); ++guard) {
        const auto& a = plan_.waypoints[leg];
        const auto& b = plan_.waypoints[leg + 1];
        double de = b.east_m - a.east_m;
        double dn = b.north_m - a.north_m;
        double leg_len = std::max(1.0, std::hypot(de, dn));
        double chi = std::atan2(de, dn);

        double d_wo = 0.0;
        if (leg + 2 < plan_.waypoint_count) {
            const auto& c = plan_.waypoints[leg + 2];
            double chi_next = std::atan2(c.east_m - b.east_m, c.north_m - b.north_m);
            double dchi = std::abs(wrap_pi(chi_next - chi));
            double turn_tan = std::tan(std::min(0.45 * kPi, 0.5 * dchi));
            d_wo = clamp_val(b.turn_radius_m * turn_tan, 0.0, 0.42 * leg_len);
        }

        double ve = vessel_state[0] - a.east_m;
        double vn = vessel_state[1] - a.north_m;
        double along = ve * std::sin(chi) + vn * std::cos(chi);
        double dist_to_b = std::hypot(b.east_m - vessel_state[0], b.north_m - vessel_state[1]);
        double switch_thresh = std::max(b.arrival_radius_m, d_wo);

        if (leg + 2 < plan_.waypoint_count && (along >= (leg_len - switch_thresh) || dist_to_b <= b.arrival_radius_m)) {
            ++leg;
            rp.waypoint_reached_flag = 1;
        } else {
            break;
        }
    }
    plan_.active_leg_idx = leg;

    const auto& a = plan_.waypoints[leg];
    const auto& b = plan_.waypoints[leg + 1];
    double de = b.east_m - a.east_m;
    double dn = b.north_m - a.north_m;
    double leg_len = std::max(1.0, std::hypot(de, dn));
    double chi = std::atan2(de, dn);

    double ve = vessel_state[0] - a.east_m;
    double vn = vessel_state[1] - a.north_m;
    double along = ve * std::sin(chi) + vn * std::cos(chi);
    double xtd = ve * std::cos(chi) - vn * std::sin(chi);  // + = starboard of planned leg
    double dist_to_b = std::hypot(b.east_m - vessel_state[0], b.north_m - vessel_state[1]);

    double d_wo = 0.0;
    if (leg + 2 < plan_.waypoint_count) {
        const auto& c = plan_.waypoints[leg + 2];
        double chi_next = std::atan2(c.east_m - b.east_m, c.north_m - b.north_m);
        double dchi = std::abs(wrap_pi(chi_next - chi));
        d_wo = clamp_val(b.turn_radius_m * std::tan(std::min(0.45 * kPi, 0.5 * dchi)), 0.0, 0.42 * leg_len);
    }

    double completed_len = 0.0;
    double total_len = 0.0;
    for (uint32_t k = 0; k + 1 < plan_.waypoint_count; ++k) {
        double l_k = std::hypot(plan_.waypoints[k + 1].east_m - plan_.waypoints[k].east_m,
                                plan_.waypoints[k + 1].north_m - plan_.waypoints[k].north_m);
        total_len += l_k;
        if (k < leg) completed_len += l_k;
    }
    double clamped_along = clamp_val(along, 0.0, leg_len);
    completed_len += clamped_along;
    double rem_total = std::max(0.0, total_len - completed_len);

    double sog_est = std::max(0.5, std::hypot(vessel_state[3], vessel_state[4]));
    double plan_spd = std::max(1.0, b.planned_speed_mps);
    double ref_spd = std::max(1.0, 0.5 * (sog_est + plan_spd));

    // Line-of-Sight (LOS) guidance law for XTE convergence (320 m lookahead ~ 3.5 * LOA)
    double lookahead = clamp_val(3.5 * 90.0, 220.0, 420.0);
    double los_chi = wrap_pi(chi + std::atan2(-xtd, lookahead));

    rp.active_leg_idx = leg;
    rp.active_wp_id = b.id;
    std::snprintf(rp.active_wp_label, sizeof(rp.active_wp_label), "%s", b.label);
    rp.leg_course_rad = chi;
    rp.leg_length_m = leg_len;
    rp.along_track_m = along;
    rp.cross_track_error_m = xtd;
    rp.xtd_limit_m = b.xtd_limit_m;
    rp.dist_to_next_wp_m = dist_to_b;
    rp.total_remaining_m = rem_total;
    rp.route_progress_frac = (total_len > 1.0) ? clamp_val(completed_len / total_len, 0.0, 1.0) : 0.0;
    rp.wheel_over_e = b.east_m - d_wo * std::sin(chi);
    rp.wheel_over_n = b.north_m - d_wo * std::cos(chi);
    rp.turn_radius_m = b.turn_radius_m;
    rp.arrival_radius_m = b.arrival_radius_m;
    rp.planned_speed_mps = plan_spd;
    rp.eta_next_s = dist_to_b / ref_spd;
    rp.eta_dest_s = rem_total / ref_spd;
    rp.heading_setpoint_rad = los_chi;
    rp.route_completed = (leg == plan_.waypoint_count - 2 && dist_to_b <= b.arrival_radius_m) ? 1 : 0;
    rp.xtd_exceeded = (std::abs(xtd) > b.xtd_limit_m) ? 1 : 0;
    return rp;
}

}  // namespace nereus_rt
