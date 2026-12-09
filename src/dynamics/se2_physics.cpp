#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace nereus_rt {

double wrap_pi(double x) {
    double r = std::fmod(x + kPi, 2.0 * kPi);
    if (r < 0.0) r += 2.0 * kPi;
    return r - kPi;
}

double clamp_val(double x, double lo, double hi) {
    return std::max(lo, std::min(hi, x));
}

double sigmoid_val(double x) {
    if (x >= 0.0) {
        double e = std::exp(-x);
        return 1.0 / (1.0 + e);
    }
    double e = std::exp(x);
    return e / (1.0 + e);
}

void sinc_cosc(double theta, double& sinc_out, double& cosc_out) {
    if (std::abs(theta) < 1e-4) {
        double t2 = theta * theta;
        double t4 = t2 * t2;
        sinc_out = 1.0 - t2 / 6.0 + t4 / 120.0;
        cosc_out = 0.5 * theta - (theta * t2) / 24.0 + (theta * t4) / 720.0;
    } else {
        sinc_out = std::sin(theta) / theta;
        cosc_out = (1.0 - std::cos(theta)) / theta;
    }
}

void se2_pose_step(
    double& east,
    double& north,
    double& psi,
    const Vec3& nu_prev,
    const Vec3& nu_next,
    double dt,
    bool midpoint
) {
    double u_b = midpoint ? 0.5 * (nu_prev[0] + nu_next[0]) : nu_prev[0];
    double v_b = midpoint ? 0.5 * (nu_prev[1] + nu_next[1]) : nu_prev[1];
    double r_b = midpoint ? 0.5 * (nu_prev[2] + nu_next[2]) : nu_prev[2];
    double theta = r_b * dt;
    double sc = 1.0, cc = 0.0;
    sinc_cosc(theta, sc, cc);
    double du_b = dt * (sc * u_b - cc * v_b);
    double dv_b = dt * (cc * u_b + sc * v_b);
    double s0 = std::sin(psi);
    double c0 = std::cos(psi);
    east += du_b * s0 + dv_b * c0;
    north += du_b * c0 - dv_b * s0;
    psi += theta;
}

Vec3 solve_spd_3x3(const double A[3][3], const Vec3& b) {
    double s0 = 1.0 / std::sqrt(std::max(std::abs(A[0][0]), 1e-12));
    double s1 = 1.0 / std::sqrt(std::max(std::abs(A[1][1]), 1e-12));
    double s2 = 1.0 / std::sqrt(std::max(std::abs(A[2][2]), 1e-12));

    double a00 = s0 * A[0][0] * s0, a01 = s0 * A[0][1] * s1, a02 = s0 * A[0][2] * s2;
    double a10 = s1 * A[1][0] * s0, a11 = s1 * A[1][1] * s1, a12 = s1 * A[1][2] * s2;
    double a20 = s2 * A[2][0] * s0, a21 = s2 * A[2][1] * s1, a22 = s2 * A[2][2] * s2;
    double b0 = s0 * b[0], b1 = s1 * b[1], b2 = s2 * b[2];

    double adj00 = a11 * a22 - a12 * a21;
    double adj10 = -(a10 * a22 - a12 * a20);
    double adj20 = a10 * a21 - a11 * a20;
    double det = a00 * adj00 + a01 * adj10 + a02 * adj20;
    if (std::abs(det) <= 1e-18) {
        det = (det >= 0.0) ? 1e-18 : -1e-18;
    }
    double inv_det = 1.0 / det;

    double adj01 = -(a01 * a22 - a02 * a21);
    double adj02 = a01 * a12 - a02 * a11;
    double adj11 = a00 * a22 - a02 * a20;
    double adj12 = -(a00 * a12 - a02 * a10);
    double adj21 = -(a00 * a21 - a01 * a20);
    double adj22 = a00 * a11 - a01 * a10;

    double y0 = (adj00 * b0 + adj01 * b1 + adj02 * b2) * inv_det;
    double y1 = (adj10 * b0 + adj11 * b1 + adj12 * b2) * inv_det;
    double y2 = (adj20 * b0 + adj21 * b1 + adj22 * b2) * inv_det;
    return {y0 * s0, y1 * s1, y2 * s2};
}

Vec2 body_to_earth_vel(const Vec2& nu_uv, double psi) {
    double s = std::sin(psi), c = std::cos(psi);
    return {nu_uv[0] * s + nu_uv[1] * c, nu_uv[0] * c - nu_uv[1] * s};
}

Vec2 earth_to_body_vel(const Vec2& vel_en, double psi) {
    double s = std::sin(psi), c = std::cos(psi);
    return {vel_en[0] * s + vel_en[1] * c, vel_en[0] * c - vel_en[1] * s};
}

Vec3 base_propulsion_and_coriolis(
    const VesselParams& vp,
    const Vec3& nu,
    const Control4& ctrl
) {
    double u = nu[0], v = nu[1], r = nu[2];
    double delta = ctrl[0], n = ctrl[1], left = ctrl[2], right = ctrl[3];
    double kt = (n >= 0.0) ? vp.thrust_coefficient : vp.reverse_thrust_coefficient;
    double d = vp.propeller_diameter;
    double thrust = vp.rho * (d * d * d * d) * kt * n * std::abs(n);
    double fx = 0.0, fy = 0.0, fn = 0.0;

    if (vp.propulsion == "twin_azimuth") {
        double angles[2] = {left, right};
        double ys[2] = {-vp.propeller_separation / 2.0, vp.propeller_separation / 2.0};
        for (int p = 0; p < 2; ++p) {
            double ang = angles[p];
            double y = ys[p];
            double local = thrust;
            if (vp.ahead_thrust_polynomial.size() == 3) {
                double speed = std::max(0.0, (1.0 - vp.wake_fraction) * (std::cos(ang) * u + std::sin(ang) * v));
                double k2 = vp.ahead_thrust_polynomial[0];
                double k1 = vp.ahead_thrust_polynomial[1];
                double k0 = vp.ahead_thrust_polynomial[2];
                double ahead = std::max(
                    0.0,
                    vp.rho * (k2 * d * d * speed * speed + k1 * (d * d * d) * speed * n + k0 * (d * d * d * d) * n * n)
                );
                local = (n >= 0.0) ? ahead : thrust;
            }
            double tx = local * std::cos(ang);
            double ty = local * std::sin(ang);
            fx += tx;
            fy += ty;
            fn += vp.propeller_x * ty - y * tx;
        }
    } else {
        // Conventional propeller + rudder model
        double local = thrust;
        if (vp.ahead_thrust_polynomial.size() == 3 && n >= 0.0) {
            double speed = std::max(0.0, (1.0 - vp.wake_fraction) * u);
            double k2 = vp.ahead_thrust_polynomial[0];
            double k1 = vp.ahead_thrust_polynomial[1];
            double k0 = vp.ahead_thrust_polynomial[2];
            local = std::max(
                0.0,
                vp.rho * (k2 * d * d * speed * speed + k1 * (d * d * d) * speed * n + k0 * (d * d * d * d) * n * n)
            );
        }
        double u_flow = std::max(std::abs(u), 0.25);
        double f_rud = 0.5 * vp.rho * vp.rudder_area * (u_flow * u_flow) * vp.rudder_lift_slope * std::sin(delta);
        fx = local - std::abs(f_rud * std::sin(delta));
        fy = -f_rud * std::cos(delta);
        fn = vp.rudder_x * fy;
    }

    double mom[3] = {
        vp.mass[0][0] * u + vp.mass[0][1] * v + vp.mass[0][2] * r,
        vp.mass[1][0] * u + vp.mass[1][1] * v + vp.mass[1][2] * r,
        vp.mass[2][0] * u + vp.mass[2][1] * v + vp.mass[2][2] * r,
    };
    return {
        fx - (-mom[1] * r),
        fy - (mom[0] * r),
        fn - (mom[1] * u - mom[0] * v),
    };
}

void base_damping_matrix(const VesselParams& vp, const Vec3& nu, double D[3][3]) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            D[i][j] = vp.linear[i][j];
    for (int i = 0; i < 3; ++i) {
        D[i][i] += vp.quadratic[i] * std::sqrt(nu[i] * nu[i] + 1e-10);
    }
    double s0 = 0.0, s1 = 0.0, s2 = 0.0;
    for (int k = 0; k < 8; ++k) {
        double loc = nu[1] + nu[2] * vp.strip_x[k];
        double alpha = vp.strip_weight[k] * std::sqrt(loc * loc + 1e-10);
        s0 += alpha;
        s1 += alpha * vp.strip_x[k];
        s2 += alpha * vp.strip_x[k] * vp.strip_x[k];
    }
    D[1][1] += s0;
    D[1][2] += s1;
    D[2][1] += s1;
    D[2][2] += s2;
}

State6 base_imex_step(
    const VesselParams& vp,
    const State6& x,
    const Control4& ctrl,
    double dt,
    const Vec3& disturbance
) {
    Vec3 nu{x[3], x[4], x[5]};
    double D[3][3];
    base_damping_matrix(vp, nu, D);
    auto tau = base_propulsion_and_coriolis(vp, nu, ctrl);
    for (int i = 0; i < 3; ++i) tau[i] += disturbance[i];

    double lhs[3][3];
    Vec3 rhs{};
    for (int i = 0; i < 3; ++i) {
        double m_nu = 0.0;
        for (int j = 0; j < 3; ++j) {
            lhs[i][j] = vp.mass[i][j] + dt * D[i][j];
            m_nu += vp.mass[i][j] * nu[j];
        }
        rhs[i] = m_nu + dt * tau[i];
    }
    auto nu_next = solve_spd_3x3(lhs, rhs);
    double east = x[0], north = x[1], psi = x[2];
    double psi1 = psi + 0.5 * dt * (nu[2] + nu_next[2]);
    double s0 = std::sin(psi), c0 = std::cos(psi);
    double s1 = std::sin(psi1), c1 = std::cos(psi1);
    double v0e = nu[0] * s0 + nu[1] * c0, v0n = nu[0] * c0 - nu[1] * s0;
    double v1e = nu_next[0] * s1 + nu_next[1] * c1, v1n = nu_next[0] * c1 - nu_next[1] * s1;
    east += 0.5 * dt * (v0e + v1e);
    north += 0.5 * dt * (v0n + v1n);
    return {east, north, psi1, nu_next[0], nu_next[1], nu_next[2]};
}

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
    const Vec3* damping_scale
) {
    double lin_s[3] = {
        std::exp(clamp_val(th[0], -3.5, 2.2)),
        std::exp(clamp_val(th[1], -3.5, 2.2)),
        std::exp(clamp_val(th[2], -3.5, 2.2)),
    };
    double quad_s[3] = {
        std::exp(clamp_val(th[3], -4.0, 2.2)),
        std::exp(clamp_val(th[4], -4.0, 2.2)),
        std::exp(clamp_val(th[5], -4.0, 2.2)),
    };
    double cf_s = std::exp(clamp_val(th[6], -4.0, 2.2));
    double prop_s = std::exp(clamp_val(th[7], -1.5, 1.5));
    double rud_s = std::exp(clamp_val(th[8], -1.5, 1.5));
    double cor_uv_s = std::exp(clamp_val(th[9], -2.0, 1.5));
    double mass_s[3] = {
        std::exp(clamp_val(th[21], -0.4, 0.4)),
        std::exp(clamp_val(th[22], -0.4, 0.4)),
        std::exp(clamp_val(th[23], -0.4, 0.4)),
    };
    double m12_s = clamp_val(th[24], -0.9, 0.9) * 1.0e6;

    double u = x[3], v = x[4], r = x[5];
    double au = std::abs(u), av = std::abs(v);
    Vec3 nu{u, v, r};

    double quad[3];
    for (int i = 0; i < 3; ++i) {
        quad[i] = vp.quadratic[i] * quad_s[i] * std::sqrt(nu[i] * nu[i] + 1e-10);
    }
    double s0 = 0.0, s1 = 0.0, s2 = 0.0;
    for (int k = 0; k < 8; ++k) {
        double loc = v + r * vp.strip_x[k];
        double alpha = cf_s * vp.strip_weight[k] * std::sqrt(loc * loc + 1e-10);
        s0 += alpha;
        s1 += alpha * vp.strip_x[k];
        s2 += alpha * vp.strip_x[k] * vp.strip_x[k];
    }

    double c_yauv_d = std::max(0.0, th[11]) * 1.18e4;
    double c_naur = std::max(0.0, th[15]) * 4.71e6;
    double c_rav_d = std::max(0.0, th[17]) * 1.56e7;

    double d00 = vp.linear[0][0] * lin_s[0] + quad[0];
    double d11 = vp.linear[1][1] * lin_s[1] + quad[1] + s0 + c_yauv_d * au;
    double d22 = vp.linear[2][2] * lin_s[2] + quad[2] + s2 + c_naur * au + c_rav_d * av;
    double d12 = vp.linear[1][2] * std::sqrt(lin_s[1] * lin_s[2]) + s1;

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            D_out[i][j] = 0.0;
    D_out[0][0] = d00;
    D_out[1][1] = d11;
    D_out[2][2] = d22;
    D_out[1][2] = d12;
    D_out[2][1] = d12;
    if (damping_scale != nullptr) {
        double ds[3] = {
            std::sqrt(std::max((*damping_scale)[0], 0.25)),
            std::sqrt(std::max((*damping_scale)[1], 0.25)),
            std::sqrt(std::max((*damping_scale)[2], 0.25)),
        };
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                D_out[i][j] *= ds[i] * ds[j];
    }

    double ms_eff[3] = {std::sqrt(mass_s[0]), std::sqrt(mass_s[1]), std::sqrt(mass_s[2])};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            M_out[i][j] = vp.mass[i][j] * ms_eff[i] * ms_eff[j];

    if (std::abs(m12_s) > 0.0) {
        double max_c = 0.5 * std::sqrt(M_out[1][1] * M_out[2][2]);
        double m12_new = clamp_val(M_out[1][2] + m12_s, -max_c, max_c);
        M_out[1][2] = m12_new;
        M_out[2][1] = m12_new;
    }

    for (int i = 0; i < 3; ++i) {
        mom_out[i] = M_out[i][0] * u + M_out[i][1] * v + M_out[i][2] * r;
    }

    auto tau_raw = base_propulsion_and_coriolis(vp, nu, ctrl);
    double mom_base[3] = {
        vp.mass[0][0] * u + vp.mass[0][1] * v + vp.mass[0][2] * r,
        vp.mass[1][0] * u + vp.mass[1][1] * v + vp.mass[1][2] * r,
        vp.mass[2][0] * u + vp.mass[2][1] * v + vp.mass[2][2] * r,
    };
    double cor_base[3] = {
        -mom_base[1] * r,
        mom_base[0] * r,
        mom_base[1] * u - mom_base[0] * v,
    };
    double tau_act[3] = {
        (tau_raw[0] + cor_base[0]) * prop_s,
        (tau_raw[1] + cor_base[1]) * prop_s,
        (tau_raw[2] + cor_base[2]) * rud_s,
    };
    double cor[3] = {
        -mom_out[1] * r,
        mom_out[0] * r,
        (mom_out[1] * u - mom_out[0] * v) * cor_uv_s,
    };
    double b_f[3] = {
        th[10] * 1.0e5 * v * r,
        th[12] * 1.0e5 * u * r,
        th[13] * 1.0e6 * au * v + th[14] * 1.0e6 * u * v + th[16] * 5.0e6 * u * r,
    };

    double psi = x[2];
    double sp = std::sin(psi), cp = std::cos(psi);
    double wbu = wind_en[0] * sp + wind_en[1] * cp;
    double wbv = wind_en[0] * cp - wind_en[1] * sp;
    double rwu = vp.wind_is_apparent ? wbu : (wbu - u);
    double rwv = vp.wind_is_apparent ? wbv : (wbv - v);
    double w_f[3] = {
        th[18] * 2.0e3 * rwu * std::abs(rwu) * wind_valid,
        th[19] * 1.0e4 * rwv * std::abs(rwv) * wind_valid,
        th[20] * 1.0e5 * rwv * std::abs(rwv) * wind_valid,
    };

    for (int i = 0; i < 3; ++i) {
        tau_base_out[i] = tau_act[i] - cor[i] + b_f[i] + w_f[i];
    }
}

ReachableBounds120 compute_physical_reachable_bounds(
    const State6& x0,
    double u_max,
    double a_max,
    double drift_max,
    double init_margin,
    double stern_slack
) {
    ReachableBounds120 rb;
    rb.p0_xy = {x0[0], x0[1]};
    rb.h0_unit = {std::sin(x0[2]), std::cos(x0[2])};
    double speed0 = std::hypot(x0[3], x0[4]);
    double u0 = x0[3];
    const double a_rev = 0.30;
    for (int s = 0; s < kHorizonSteps; ++s) {
        double t = static_cast<double>(s + 1);
        double t_acc = std::min(t, std::max(0.0, u_max - speed0) / a_max);
        double d_acc = speed0 * t_acc + 0.5 * a_max * t_acc * t_acc + u_max * std::max(0.0, t - t_acc);
        rb.r_origin[s] = d_acc + drift_max * t + init_margin;

        double d_rev = 0.0;
        if (u0 >= 0.0) {
            double tp = std::max(0.0, t - u0 / a_rev);
            d_rev = std::max(0.0, 0.5 * a_rev * tp * tp - 0.5 * (u0 * u0) / a_rev);
        } else {
            d_rev = std::min(u_max, -u0 + a_rev * t) * t;
        }
        rb.max_stern[s] = d_rev + (drift_max + stern_slack) * t * 0.35 + init_margin + 15.0;
    }
    return rb;
}

void unwrap_angles(const double* in_rad, double* out_rad, size_t n) {
    if (n == 0) return;
    out_rad[0] = in_rad[0];
    double offset = 0.0;
    for (size_t i = 1; i < n; ++i) {
        double diff = in_rad[i] - in_rad[i - 1];
        double mod = std::fmod(diff + kPi, 2.0 * kPi);
        if (mod < 0.0) mod += 2.0 * kPi;
        double wrapped = mod - kPi;
        if (wrapped == -kPi && diff > 0.0) wrapped = kPi;
        offset += (wrapped - diff);
        out_rad[i] = in_rad[i] + offset;
    }
}

Vec3 polyfit_small(const double* x, const double* y, size_t n, int deg, double ridge) {
    Vec3 coef{0.0, 0.0, 0.0};
    if (n == 0) return coef;
    if (n == 1) { coef[0] = y[0]; return coef; }
    int d = (deg >= 2 && n >= 3) ? 2 : 1;
    if (d == 1) {
        double sx = 0.0, sxx = 0.0, sy = 0.0, sxy = 0.0;
        for (size_t i = 0; i < n; ++i) {
            sx += x[i];
            sxx += x[i] * x[i];
            sy += y[i];
            sxy += x[i] * y[i];
        }
        double a00 = static_cast<double>(n), a01 = sx, a11 = sxx + ridge;
        double det = a00 * a11 - a01 * a01;
        if (std::abs(det) < 1e-18) { coef[0] = sy / a00; return coef; }
        coef[0] = (sy * a11 - a01 * sxy) / det;
        coef[1] = (a00 * sxy - a01 * sy) / det;
        return coef;
    }
    double A[3][3]{};
    Vec3 b{};
    for (size_t i = 0; i < n; ++i) {
        double xi = x[i], xi2 = xi * xi, xi3 = xi2 * xi, xi4 = xi2 * xi2;
        double yi = y[i];
        A[0][0] += 1.0; A[0][1] += xi; A[0][2] += xi2;
        A[1][1] += xi2; A[1][2] += xi3;
        A[2][2] += xi4;
        b[0] += yi; b[1] += xi * yi; b[2] += xi2 * yi;
    }
    A[1][0] = A[0][1]; A[2][0] = A[0][2]; A[2][1] = A[1][2];
    if (ridge > 0.0) { A[1][1] += ridge; A[2][2] += ridge; }
    return solve_spd_3x3(A, b);
}

}  // namespace nereus_rt
