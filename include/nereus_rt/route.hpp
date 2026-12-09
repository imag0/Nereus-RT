#pragma once
/**
 * ECDIS-Inspired Maritime Route Planning & Voyage Progress Subsystem.
 * Strictly separated from trajectory prediction and collision-risk scoring.
 */

#include "nereus_rt/types.hpp"

#include <string>

namespace nereus_rt {

class RoutePlanner {
public:
    RoutePlanner() = default;

    static VoyagePlan build_preset_route(const std::string& preset_or_scenario);

    void set_plan(const VoyagePlan& plan);
    const VoyagePlan& plan() const { return plan_; }
    VoyagePlan& mutable_plan() { return plan_; }

    void reset_voyage();
    bool add_waypoint(double east_m, double north_m, double speed_mps, const std::string& label = "");
    bool move_waypoint(uint32_t wp_id, double east_m, double north_m);
    bool delete_waypoint(uint32_t wp_id);
    bool set_planned_speed(double speed_mps, uint32_t wp_id = 0);  // 0 = all waypoints
    bool reverse_route();
    void set_active(bool on);

    /**
     * Evaluate current vessel pose against the active voyage leg, updating:
     * - leg course, along-track distance, signed cross-track error (+ starboard)
     * - wheel-over position for smooth turn anticipation (R * tan(|d_chi|/2))
     * - automatic waypoint advancement at arrival / wheel-over zone
     * - LOS guidance heading setpoint + ETA estimates
     */
    RouteProgress evaluate_and_advance(const State6& vessel_state);

private:
    VoyagePlan plan_{};

    static void recompute_wp_ids(VoyagePlan& vp);
};

}  // namespace nereus_rt
