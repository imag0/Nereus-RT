#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {
namespace {

State6 mmg_rhs(
    const MMGVesselParams& mp,
    const State6& x,
    double rudder_rad,
    double rps,
    const Vec2& current_en,
    const Vec2& wind_en
) {
    double psi = x[2];
    double u = x[3], v = x[4], r = x[5];
    double U = std::sqrt(u * u + v * v + 1e-6);
    double L = mp.lpp_m;
    double d_T = mp.draught_m;
    double q_dyn = 0.5 * mp.rho * L * d_T * U * U;
    double vm = v / U;
    double rm = (r * L) / U;

    // 1. Hull hydrodynamic forces (nondimensional MMG polynomial)
    double X_H = q_dyn * (-mp.X_0 + mp.X_vv * vm * vm + mp.X_vr * vm * rm + mp.X_rr * rm * rm);
    double Y_H = q_dyn * (mp.Y_v * vm + mp.Y_r * rm + mp.Y_vvv * vm * vm * vm
                          + mp.Y_vvr * vm * vm * rm + mp.Y_vrr * vm * rm * rm + mp.Y_rrr * rm * rm * rm);
    double N_H = q_dyn * L * (mp.N_v * vm + mp.N_r * rm + mp.N_vvv * vm * vm * vm
                              + mp.N_vvr * vm * vm * rm + mp.N_vrr * vm * rm * rm + mp.N_rrr * rm * rm * rm);

    // 2. Propeller thrust X_P
    double u_p = std::max(0.05, (1.0 - mp.w_p0) * u);
    double J = (std::abs(rps) > 0.05) ? clamp_val(u_p / (rps * mp.dp_m), -0.5, 1.5) : 0.0;
    double K_T = mp.kt_0 + mp.kt_1 * J + mp.kt_2 * J * J;
    double T_P = mp.rho * rps * std::abs(rps) * std::pow(mp.dp_m, 4) * K_T;
    double X_P = (1.0 - mp.t_p) * T_P;

    // 3. Rudder force X_R, Y_R, N_R with flow straightening & hull interaction
    double beta_R = std::atan2(-v - mp.rudder_xr_m * r, std::max(0.25, u));
    double u_R = std::max(0.3, u * (1.0 - mp.w_p0) + 0.5 * std::max(0.0, T_P / std::max(1.0, mp.rho * mp.dp_m * mp.dp_m * std::max(0.5, u))));
    double v_R = U * mp.gamma_R * beta_R;
    double U_R2 = u_R * u_R + v_R * v_R;
    double alpha_R = rudder_rad - std::atan2(v_R, std::max(0.2, u_R));
    double F_N = 0.5 * mp.rho * mp.rudder_area_m2 * U_R2 * mp.f_alpha * std::sin(alpha_R);
    double X_R = -(1.0 - mp.t_R) * F_N * std::sin(rudder_rad);
    double Y_R = -(1.0 + mp.a_H) * F_N * std::cos(rudder_rad);
    double N_R = -(mp.rudder_xr_m + mp.a_H * mp.x_H_norm * L) * F_N * std::cos(rudder_rad);

    // 4. Aerodynamic wind drag (simplified lateral/longitudinal projection)
    double sp = std::sin(psi), cp = std::cos(psi);
    double wbu = wind_en[0] * sp + wind_en[1] * cp - u;
    double wbv = wind_en[0] * cp - wind_en[1] * sp - v;
    double X_W = 0.5 * 1.225 * (mp.beam_m * d_T * 1.2) * 0.8 * wbu * std::abs(wbu);
    double Y_W = 0.5 * 1.225 * (mp.loa_m * d_T * 1.5) * 1.1 * wbv * std::abs(wbv);
    double N_W = 0.05 * mp.loa_m * Y_W;

    // 5. Rigid-body + added-mass equations of motion
    double m_u = mp.mass_kg + mp.mx_kg;
    double m_v = mp.mass_kg + mp.my_kg;
    double i_z = mp.izz_kgm2 + mp.jzz_kgm2;
    double tau_x = X_H + X_P + X_R + X_W + m_v * v * r;
    double tau_y = Y_H + Y_R + Y_W - m_u * u * r;
    double tau_n = N_H + N_R + N_W - mp.mass_kg * mp.xg_m * u * r;

    double du = tau_x / m_u;
    double dv = tau_y / m_v;
    double dr = tau_n / i_z;

    double ve = u * sp + v * cp + current_en[0];
    double vn = u * cp - v * sp + current_en[1];
    return {ve, vn, r, du, dv, dr};
}

}  // namespace

State6 mmg_rk4_step(
    const MMGVesselParams& mp,
    const State6& x,
    double rudder_rad,
    double rps,
    double dt,
    const Vec2& current_en,
    const Vec2& wind_en
) {
    auto add_scaled = [](const State6& a, const State6& b, double s) -> State6 {
        State6 out{};
        for (int i = 0; i < 6; ++i) out[i] = a[i] + s * b[i];
        return out;
    };
    State6 k1 = mmg_rhs(mp, x, rudder_rad, rps, current_en, wind_en);
    State6 k2 = mmg_rhs(mp, add_scaled(x, k1, 0.5 * dt), rudder_rad, rps, current_en, wind_en);
    State6 k3 = mmg_rhs(mp, add_scaled(x, k2, 0.5 * dt), rudder_rad, rps, current_en, wind_en);
    State6 k4 = mmg_rhs(mp, add_scaled(x, k3, dt), rudder_rad, rps, current_en, wind_en);
    State6 next{};
    for (int i = 0; i < 6; ++i) {
        next[i] = x[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    next[2] = wrap_pi(next[2]);
    return next;
}

}  // namespace nereus_rt
