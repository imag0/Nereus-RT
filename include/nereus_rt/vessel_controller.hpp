#pragma once
/**
 * Simulated Own-Ship Vessel Controller (Strictly Simulation-Side).
 *
 * Completely isolated from the NEREUS RT prediction engine:
 * - ROUTE_FOLLOWING: deterministic LOS guidance + crab compensation along VoyagePlan.
 * - SCRIPTED_ENCOUNTER: repeatable manoeuvres against ground truth (turning circle, etc.).
 * - EXPERIMENTAL_AVOIDANCE: disabled by default; when explicitly enabled by user, tracks an
 *   isolated simulation-only CandidateManoeuvrePlan and returns smoothly to the route when clear.
 */

#include "nereus_rt/types.hpp"

#include <string>

namespace nereus_rt {

class SimulatedVesselController {
public:
    SimulatedVesselController() = default;

    void reset(double init_rps = 18.312, double init_az_rad = 0.0);

    Control4 compute_control(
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
    );

    uint32_t reversal_count() const { return cmd_reversal_count_; }

private:
    double az_smoothed_ = 0.0;
    double rps_smoothed_ = 18.312;
    double course_cmd_smoothed_ = 0.0;
    double speed_cmd_smoothed_ = 6.0;
    bool course_init_ = false;
    double last_az_sign_ = 0.0;
    uint32_t cmd_reversal_count_ = 0;

    static double rps_for_speed_open(double target_speed_mps);
    static double rps_for_speed_darus(double target_speed_mps);
};

}  // namespace nereus_rt
