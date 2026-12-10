#include "nereus_rt/estimation.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string_view>

namespace {
using namespace nereus_rt;

SensorChannelObservation observation(double time, double first, double second = 0.0) {
    SensorChannelObservation out;
    out.present = out.valid = 1;
    out.sequence = 4;
    out.acquisition_s = out.receipt_s = time;
    out.value[0] = first;
    out.value[1] = second;
    out.variance[0] = out.variance[1] = 0.1;
    return out;
}

bool finite(const EstimatedVesselState& state) {
    return std::all_of(state.state9.begin(), state.state9.end(), [](double v) { return std::isfinite(v); }) &&
           std::isfinite(state.health.vel_disagreement_mps) && std::isfinite(state.uncertainty_scale);
}
}

int main() {
    using namespace nereus_rt;
    using Observe = bool (DisturbanceObserverEKF::*)(const SensorChannelObservation&, const Control4&, double);
    const Observe handlers[] = {&DisturbanceObserverEKF::observe_position, &DisturbanceObserverEKF::observe_heading,
        &DisturbanceObserverEKF::observe_rot, &DisturbanceObserverEKF::observe_body_velocity,
        &DisturbanceObserverEKF::observe_ground_velocity};
    const char* names[] = {"position", "heading", "rate_of_turn", "speed_log", "ground_velocity"};
    DisturbanceObserverEKF ekf(VesselParams::default_open_patrol());
    double cov[9][9]{};
    for (int i = 0; i < 9; ++i) cov[i][i] = 0.01;
    const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
    int passed = 0, failed = 0;
    const auto report = [&](const char* channel, const char* fault, bool ok) {
        std::cout << channel << ',' << fault << ',' << (ok ? "pass" : "fail") << '\n';
        ok ? ++passed : ++failed;
    };
    std::cout << "channel,fault,status\n";
    for (size_t i = 0; i < 5; ++i) {
        for (const char* fault : {"nan", "infinity", "invalid_variance", "negative_variance",
             "missing", "invalid_flag", "future_acquisition", "future_receipt", "expired_receipt",
             "expired_acquisition", "out_of_order", "duplicate", "second_coordinate"}) {
            if (std::string_view(fault) == "second_coordinate" && (i == 1 || i == 2)) continue;
            ekf.reset();
            const std::string_view kind = fault;
            const double initial_time = kind == "expired_receipt" || kind == "expired_acquisition" ? 2 : 10;
            ekf.initialize({}, cov, initial_time);
            auto input = observation(10.0, 0);
            if (kind == "nan") input.value[0] = nan;
            else if (kind == "infinity") input.value[0] = inf;
            else if (kind == "invalid_variance") input.variance[0] = inf;
            else if (kind == "negative_variance") input.variance[0] = -1;
            else if (kind == "missing") input.present = 0;
            else if (kind == "invalid_flag") input.valid = 0;
            else if (kind == "future_acquisition") input.acquisition_s = 10.001;
            else if (kind == "future_receipt") input.receipt_s = 10.001;
            else if (kind == "expired_receipt") { input.acquisition_s = input.receipt_s = 6; }
            else if (kind == "expired_acquisition") input.acquisition_s = 3;
            else if (kind == "out_of_order") input.acquisition_s = 9;
            else if (kind == "second_coordinate") input.value[1] = nan;
            else {
                (ekf.*handlers[i])(input, {}, 10.0);
                input.value[0] = 1;
            }
            const auto before = ekf.state();
            const bool accepted = (ekf.*handlers[i])(input, {}, 10.0);
            report(names[i], fault, !accepted && before == ekf.state() && ekf.current_time_s() == initial_time);
        }
    }

    ekf.reset();
    TelemetrySnapshot snap;
    snap.reset_epoch = 2;
    snap.sim_time_s = 10.0;
    snap.gnss_pos = observation(10.0, 12, 32);
    snap.gnss_vel_earth = observation(10.0, 0, 0);
    snap.speed_log_body = observation(10.0, 0, 0);
    snap.gyro_heading = observation(10.0, nan);
    const auto cold = ekf.process_snapshot(snap);
    report("estimator", "invalid_heading_during_bootstrap", !cold.initialized && finite(cold));

    snap.sim_time_s = 10.02;
    snap.gyro_heading = observation(10.02, 0);
    const auto recovery = ekf.process_snapshot(snap);
    report("estimator", "fresh_heading_restores_bootstrap", recovery.initialized && finite(recovery));
    std::cerr << "checks_passed=" << passed << " checks_failed=" << failed << '\n';
    return failed == 0 ? 0 : 1;
}
