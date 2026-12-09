#pragma once
/**
 * 3-DOF Maritime Dynamics, SE(2) Lie-Group Geometric Integration,
 * Calibrated Hydrodynamic IMEX Solver, and MMG-Inspired Maneuvering Model.
 */

#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>

namespace nereus_rt {

double wrap_pi(double x);
double clamp_val(double x, double lo, double hi);
double sigmoid_val(double x);
void sinc_cosc(double theta, double& sinc_out, double& cosc_out);

/** Exact exponential map step on SE(2) (heading CW from True North, ENU position). */
void se2_pose_step(
    double& east,
    double& north,
    double& psi,
    const Vec3& nu_prev,
    const Vec3& nu_next,
    double dt,
    bool midpoint = true
);

/** Diagonally preconditioned 3x3 SPD linear solve (Cramer/adjugate with safety clamp). */
Vec3 solve_spd_3x3(const double A[3][3], const Vec3& b);

/** Body-to-Earth velocity transformation (CW heading psi from North). */
Vec2 body_to_earth_vel(const Vec2& nu_uv, double psi);

/** Earth-to-Body velocity transformation (CW heading psi from North). */
Vec2 earth_to_body_vel(const Vec2& vel_en, double psi);

/** Propulsion + Coriolis generalized force for base vessel profile. */
Vec3 base_propulsion_and_coriolis(
    const VesselParams& vp,
    const Vec3& nu,
    const Control4& ctrl
);

/** Asymmetric/symmetric damping + strip crossflow drag matrix. */
void base_damping_matrix(
    const VesselParams& vp,
    const Vec3& nu,
    double D[3][3]
);

/** Base semi-implicit IMEX step + SE(2) pose integration. */
State6 base_imex_step(
    const VesselParams& vp,
    const State6& x,
    const Control4& ctrl,
    double dt,
    const Vec3& disturbance = {0.0, 0.0, 0.0}
);

/** 25-parameter calibrated passive physics D_phys, M, momentum, and explicit force. */
void compute_baseline_D_M_tau(
    const VesselParams& vp,
    const std::array<double, 25>& th,
    const State6& x,
    const Control4& ctrl,
    const Vec2& wind_en,
    double wind_valid,
    double D_out[3][3],
    double M_out[3][3],
    Vec3& mom_out,
    Vec3& tau_base_out,
    const Vec3* damping_scale = nullptr
);

struct ReachableBounds120 {
    Vec2 p0_xy{};
    Vec2 h0_unit{};
    std::array<double, kHorizonSteps> r_origin{};
    std::array<double, kHorizonSteps> max_stern{};
};

ReachableBounds120 compute_physical_reachable_bounds(
    const State6& x0,
    double u_max = 12.0,
    double a_max = 0.25,
    double drift_max = 1.5,
    double init_margin = 4.0,
    double stern_slack = 2.0
);

/** MMG-inspired 3-DOF maneuvering RHS and RK4 integration step for diverse hull types. */
State6 mmg_rk4_step(
    const MMGVesselParams& mp,
    const State6& x_water,
    double rudder_rad,
    double rps,
    double dt,
    const Vec2& current_en = {0.0, 0.0},
    const Vec2& wind_en = {0.0, 0.0}
);

/** Unwrap heading sequence cleanly without 2pi jumps. */
void unwrap_angles(const double* in_rad, double* out_rad, size_t n);

/** Small polynomial least squares (deg 1 or 2) matching np.polynomial.polyfit. */
Vec3 polyfit_small(const double* x, const double* y, size_t n, int deg, double ridge = 0.0);

}  // namespace nereus_rt
