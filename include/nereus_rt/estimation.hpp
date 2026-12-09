#pragma once
/**
 * Uncertainty-Aware 9-State Disturbance-Observer Extended Kalman Filter (DO-EKF),
 * Reliability-Weighted Multi-Sensor Fusion, Disagreement Detection,
 * and Mahalanobis Polar Radar Landmark Association.
 *
 * Critical path executes with zero heap allocations using fixed-size stack matrices.
 */

#include "nereus_rt/types.hpp"
#include "nereus_rt/vessel_profile.hpp"

#include <array>
#include <cstddef>
#include <vector>

namespace nereus_rt {

struct DisturbanceConfig {
    Vec3 tau_filter_s{45.0, 45.0, 15.0};
    Vec3 tau_rollout_s{40.0, 40.0, 12.0};
    Vec3 d_max{2.5e5, 8.0e5, 1.2e7};
    Vec3 q_velocity{0.015, 0.008, 0.0015};
    Vec3 q_disturbance{1.0e3, 1.0e3, 8.0e3};
    double ttl_s = 3.0;
    double step_s = 0.2;
};

struct AssociatedLandmarkFix {
    StationaryLandmark landmark;
    double timestamp_s = 0.0;
    double range_m = 0.0;
    double rel_bearing_rad = 0.0;
    double range_var_m2 = 64.0;
    double bearing_var_rad2 = 0.0002;
    double confidence = 1.0;
    double mahalanobis_d2 = 0.0;
};

/** Compute predicted [range_m, rel_bearing_rad] and 2x3 Jacobian wrt [E, N, psi]. */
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
);

/** Preallocated Mahalanobis-gated chart associator for coastal RACON/buoy radar fixes. */
class RadarLandmarkAssociator {
public:
    explicit RadarLandmarkAssociator(double gate_mahal = 16.0, double min_conf = 0.25)
        : gate_mahal_(gate_mahal), min_conf_(min_conf) {}

    size_t associate(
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
    ) const;

private:
    double gate_mahal_;
    double min_conf_;
};

struct ChannelTracker {
    bool seen = false;
    bool stale = false;
    double last_acq_s = -1e12;
    uint32_t last_seq = 0;
    int consecutive_rejects = 0;
    double last_nis = 0.0;
    double reliability = 1.0;
    double rejected_vals[3][3]{};
    double rejected_acq[3]{};
};

class DisturbanceObserverEKF {
public:
    static constexpr int kDim = 9;

    explicit DisturbanceObserverEKF(
        const VesselParams& vp = VesselParams::default_darus_patrol(),
        const DisturbanceConfig& cfg = DisturbanceConfig()
    );

    void set_vessel_params(const VesselParams& vp) { vessel_ = vp; }
    void reset();

    void initialize(const State9& x0, const double P0[kDim][kDim], double time_s);
    void propagate(double target_time_s, const Control4& ctrl);

    /** Process a full telemetry snapshot with reliability weighting and GNSS-denied radar fallback. */
    EstimatedVesselState process_snapshot(const TelemetrySnapshot& snap);

    bool observe_position(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s);
    bool observe_heading(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s);
    bool observe_rot(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s);
    bool observe_body_velocity(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s);
    bool observe_ground_velocity(const SensorChannelObservation& obs, const Control4& ctrl, double receipt_now_s);
    bool observe_radar_landmark(const AssociatedLandmarkFix& fix, const Control4& ctrl);

    bool initialized() const { return initialized_; }
    double current_time_s() const { return time_s_; }
    const State9& state() const { return x_; }
    void get_covariance(double P_out[kDim][kDim]) const;
    const SensorHealthReport& health() const { return health_; }

private:
    VesselParams vessel_;
    DisturbanceConfig cfg_;
    RadarLandmarkAssociator radar_assoc_;

    bool initialized_ = false;
    double time_s_ = 0.0;
    State9 x_{};
    double P_scaled_[kDim][kDim]{};
    double scale_[kDim]{};
    Control4 last_ctrl_{};

    // Pending bootstrap observations
    SensorChannelObservation pend_pos_{};
    SensorChannelObservation pend_hdg_{};
    SensorChannelObservation pend_rot_{};
    SensorChannelObservation pend_bvel_{};
    SensorChannelObservation pend_gvel_{};

    ChannelTracker ch_pos_;
    ChannelTracker ch_hdg_;
    ChannelTracker ch_rot_;
    ChannelTracker ch_bvel_;
    ChannelTracker ch_gvel_;
    ChannelTracker ch_radar_;

    SensorHealthReport health_;
    uint32_t active_reset_epoch_ = 1;
    double gnss_nis_ewma_ = 2.0;
    double last_gnss_accept_s_ = -1e12;
    double last_radar_accept_s_ = -1e12;
    double last_disagree_eval_s_ = -1e12;
    double held_vel_disagreement_mps_ = 0.0;
    uint8_t held_sensor_disagreement_ = 0;

    bool try_bootstrap(double now_s);
    void step_augmented(const double x_in[kDim], const Control4& ctrl, double dt, double x_out[kDim]) const;
    bool kalman_update(
        ChannelTracker& ch,
        int meas_dim,
        const double H[3][kDim],
        const double innov[3],
        const double R_diag[3],
        double chi2_gate,
        double acq_s,
        double receipt_s,
        const double raw_val[3],
        bool allow_recovery
    );
    void enforce_symmetry(double M[kDim][kDim]) const;
};

/** Preallocated ARPA-style alpha-beta target track smoother eliminating raw AIS/radar jitter. */
class TargetTrackFilter {
public:
    TargetTrackFilter() : slots_(static_cast<size_t>(kMaxVessels)) {}
    void reset();
    void smooth_targets(
        uint32_t reset_epoch,
        double sim_time_s,
        const TrafficVesselTelemetry* raw_targets,
        TrafficVesselTelemetry* out_targets,
        uint32_t count
    );

private:
    struct TrackSlot {
        bool valid = false;
        uint32_t vessel_id = 0;
        double last_t = 0.0;
        State6 state{};
        double ve = 0.0;
        double vn = 0.0;
    };
    uint32_t epoch_ = 1;
    std::vector<TrackSlot> slots_;
};

}  // namespace nereus_rt
