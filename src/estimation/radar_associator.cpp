#include "nereus_rt/estimation.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace nereus_rt {

void radar_landmark_prediction_and_jacobian(
    double e,
    double n,
    double psi,
    double lm_e,
    double lm_n,
    double sensor_fwd,
    double sensor_stbd,
    double out_pred[2],
    double out_H3[2][3]
) {
    double s = std::sin(psi);
    double c = std::cos(psi);
    double ax = e + sensor_fwd * s + sensor_stbd * c;
    double ay = n + sensor_fwd * c - sensor_stbd * s;
    double dx = lm_e - ax;
    double dy = lm_n - ay;
    double q = std::max(dx * dx + dy * dy, 1e-4);
    double rho = std::sqrt(q);
    double theta_earth = std::atan2(dx, dy);
    double rel_brg = wrap_pi(theta_earth - psi);

    double dax_dpsi = sensor_fwd * c - sensor_stbd * s;
    double day_dpsi = -sensor_fwd * s - sensor_stbd * c;

    out_pred[0] = rho;
    out_pred[1] = rel_brg;

    out_H3[0][0] = -dx / rho;
    out_H3[0][1] = -dy / rho;
    out_H3[0][2] = (-dx * dax_dpsi - dy * day_dpsi) / rho;

    out_H3[1][0] = -dy / q;
    out_H3[1][1] = dx / q;
    out_H3[1][2] = (-(dy * dax_dpsi - dx * day_dpsi) / q) - 1.0;
}

size_t RadarLandmarkAssociator::associate(
    const PolarRadarDetection* detections,
    size_t det_count,
    const StationaryLandmark* landmarks,
    size_t lm_count,
    const State9& est_state,
    const double P_enpsi[3][3],
    double sensor_fwd,
    double sensor_stbd,
    AssociatedLandmarkFix* out_matches,
    size_t max_matches
) const {
    if (!detections || !landmarks || !out_matches || det_count == 0 || lm_count == 0 || max_matches == 0) {
        return 0;
    }

    bool used_lm[kMaxLandmarks]{};
    size_t n_lm = std::min(lm_count, static_cast<size_t>(kMaxLandmarks));
    size_t count = 0;

    for (size_t di = 0; di < det_count && count < max_matches; ++di) {
        const auto& det = detections[di];
        if (!det.is_landmark || det.confidence < min_conf_) continue;

        double r_var = std::max(1.0, det.range_std_m * det.range_std_m);
        double b_var = std::max(1e-6, det.bearing_std_rad * det.bearing_std_rad);

        int best_idx = -1;
        double best_d2 = 1e30;

        for (size_t li = 0; li < n_lm; ++li) {
            if (used_lm[li]) continue;
            const auto& lm = landmarks[li];
            if (det.racon_code != '\0' && lm.racon_code != '\0' && det.racon_code != lm.racon_code) {
                continue;
            }
            double pred[2]{};
            double H3[2][3]{};
            radar_landmark_prediction_and_jacobian(
                est_state[0], est_state[1], est_state[2],
                lm.east_m, lm.north_m, sensor_fwd, sensor_stbd,
                pred, H3
            );
            double inn0 = det.range_m - pred[0];
            double inn1 = wrap_pi(det.rel_bearing_rad - pred[1]);

            // S = H3 * P3 * H3^T + R
            double HP[2][3]{};
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 3; ++j)
                    HP[i][j] = H3[i][0] * P_enpsi[0][j] + H3[i][1] * P_enpsi[1][j] + H3[i][2] * P_enpsi[2][j];

            double s00 = HP[0][0] * H3[0][0] + HP[0][1] * H3[0][1] + HP[0][2] * H3[0][2] + r_var + 1e-6;
            double s01 = HP[0][0] * H3[1][0] + HP[0][1] * H3[1][1] + HP[0][2] * H3[1][2];
            double s11 = HP[1][0] * H3[1][0] + HP[1][1] * H3[1][1] + HP[1][2] * H3[1][2] + b_var + 1e-6;

            double det_s = s00 * s11 - s01 * s01;
            if (det_s <= 1e-12) continue;
            double inv_det = 1.0 / det_s;
            double d2 = (inn0 * (s11 * inn0 - s01 * inn1) + inn1 * (-s01 * inn0 + s00 * inn1)) * inv_det;

            double gate = gate_mahal_ * ((det.racon_code != '\0' && det.racon_code == lm.racon_code) ? 2.0 : 1.0);
            if (d2 <= gate && d2 < best_d2) {
                best_d2 = d2;
                best_idx = static_cast<int>(li);
            }
        }

        if (best_idx >= 0) {
            used_lm[best_idx] = true;
            AssociatedLandmarkFix fix;
            fix.landmark = landmarks[best_idx];
            fix.timestamp_s = det.timestamp_s;
            fix.range_m = det.range_m;
            fix.rel_bearing_rad = det.rel_bearing_rad;
            fix.range_var_m2 = r_var;
            fix.bearing_var_rad2 = b_var;
            fix.confidence = det.confidence;
            fix.mahalanobis_d2 = best_d2;
            out_matches[count++] = fix;
        }
    }
    return count;
}

}  // namespace nereus_rt
