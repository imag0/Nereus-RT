#include "nereus_rt/collision.hpp"
#include "nereus_rt/dynamics.hpp"
#include "nereus_rt/prediction.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <string>

namespace {
using namespace nereus_rt;
constexpr double pi = std::numbers::pi_v<double>;

struct Random {
    uint64_t state;
    double between(double lo, double hi) {
        uint64_t value = (state += 0x9e3779b97f4a7c15ULL);
        value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
        value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
        value ^= value >> 31;
        return lo + (hi - lo) * static_cast<double>(value >> 11) * 0x1p-53;
    }
};

struct Checks {
    uint64_t index = 0, differential = 0, properties = 0, failures = 0;
    void require(bool result, const char* name) {
        if (!result && failures++ < 32)
            std::cerr << "case=" << index << " contract=" << name << '\n';
    }
    void same(double actual, double expected, double abs_tol, double rel_tol, const char* name) {
        const bool ok = std::isfinite(actual) && std::isfinite(expected) &&
            std::abs(actual - expected) <= abs_tol + rel_tol * std::abs(expected);
        if (!ok && failures < 32)
            std::cerr << std::setprecision(17) << "actual=" << actual << " reference=" << expected << ' ';
        require(ok, name);
    }
};

// Independent north-clockwise reference via a polar course and speed.
Vec2 polar_velocity(double forward, double right, double heading) {
    const long double course = static_cast<long double>(heading) +
        std::atan2(static_cast<long double>(right), static_cast<long double>(forward));
    const long double speed = std::hypot(static_cast<long double>(forward), static_cast<long double>(right));
    return {static_cast<double>(speed * std::sin(course)), static_cast<double>(speed * std::cos(course))};
}

void frame_case(Random& rng, Checks& check, std::ostream* vectors) {
    const double heading = rng.between(-pi, pi);
    const double angle = rng.between(-1000.0, 1000.0);
    const Vec2 body{rng.between(-4.0, 20.0), rng.between(-6.0, 6.0)};
    const Vec2 en = body_to_earth_vel(body, heading);
    const auto ref = polar_velocity(body[0], body[1], heading);
    const double wrapped = wrap_pi(angle);
    const double remainder = std::atan2(std::sin(angle), std::cos(angle));
    check.same(en[0], ref[0], 1e-12, 1e-12, "frame east");
    check.same(en[1], ref[1], 1e-12, 1e-12, "frame north");
    check.same(wrapped, remainder, 1e-12, 1e-12, "angle polar reference");
    NeuralInputWindow window;
    window.x0 = {rng.between(-1e4, 1e4), rng.between(-1e4, 1e4), heading, body[0], body[1], 0};
    window.ve0_fd = en[0];
    window.vn0_fd = en[1];
    const TrajectoryPredictor predictor;
    const auto trajectory = predictor.run_const_vel(window);
    for (size_t horizon : {1, 15, 30, 60, 120}) {
        const size_t k = (horizon - 1) * 6;
        check.same(trajectory[k], window.x0[0] + ref[0] * horizon, 1e-9, 1e-12, "constant-velocity east");
        check.same(trajectory[k + 1], window.x0[1] + ref[1] * horizon, 1e-9, 1e-12, "constant-velocity north");
    }
    ++check.differential;

    const auto restored = earth_to_body_vel(en, heading);
    check.same(restored[0], body[0], 1e-12, 1e-12, "roundtrip surge");
    check.same(restored[1], body[1], 1e-12, 1e-12, "roundtrip sway");
    check.require(wrapped >= -pi && wrapped < pi, "wrapped range");
    ++check.properties;
    if (vectors) *vectors << ',' << en[0] << ',' << en[1] << ',' << wrapped;
}

void turn_case(Random& rng, Checks& check, std::ostream* vectors) {
    const double start = rng.between(-pi, pi), dt = rng.between(0.01, 12.0);
    const bool midpoint = (check.index % 8) == 1;
    const double turn = check.index % 16 == 1 ? 0.0 : rng.between(-0.2, 0.2);
    const Vec3 from{rng.between(-4, 20), rng.between(-6, 6), turn};
    const Vec3 to{rng.between(-4, 20), rng.between(-6, 6), turn + rng.between(-0.01, 0.01)};
    double east = 0, north = 0, heading = start;
    se2_pose_step(east, north, heading, from, to, dt, midpoint);

    Vec3 motion = from;
    if (midpoint)
        for (size_t j = 0; j < motion.size(); ++j) motion[j] = (from[j] + to[j]) * 0.5;
    // Composite Simpson quadrature of the velocity samples over time.
    constexpr int intervals = 64;
    long double ref_e = 0, ref_n = 0;
    for (int j = 0; j <= intervals; ++j) {
        const auto v = polar_velocity(motion[0], motion[1], start + motion[2] * dt * j / intervals);
        const int weight = j == 0 || j == intervals ? 1 : (j % 2 == 0 ? 2 : 4);
        ref_e += weight * v[0];
        ref_n += weight * v[1];
    }
    check.same(east, static_cast<double>(ref_e * dt / (3 * intervals)), 3e-6, 1e-8, "SE2 east quadrature");
    check.same(north, static_cast<double>(ref_n * dt / (3 * intervals)), 3e-6, 1e-8, "SE2 north quadrature");
    check.same(heading, start + motion[2] * dt, 1e-12, 1e-12, "SE2 heading");
    ++check.differential;
    double split_e = 0, split_n = 0, split_heading = start;
    for (int j = 0; j < 2; ++j) se2_pose_step(split_e, split_n, split_heading, motion, motion, dt / 2);
    check.same(east, split_e, 1e-8, 1e-10, "constant twist composition east");
    check.same(north, split_n, 1e-8, 1e-10, "constant twist composition north");
    ++check.properties;
    if (vectors) *vectors << ',' << east << ',' << north << ',' << heading;
}

void spd_case(Random& rng, Checks& check, std::ostream* vectors) {
    double factor[3][3]{}, a[3][3]{};
    Vec3 expected{}, b{};
    for (size_t i = 0; i < 3; ++i) {
        const double scale = std::pow(10.0, rng.between(-2, 2));
        factor[i][i] = scale;
        for (size_t j = 0; j < i; ++j) factor[i][j] = rng.between(-0.4, 0.4) * scale;
        expected[i] = rng.between(-3, 3);
    }
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j) {
            for (size_t k = 0; k < 3; ++k) a[i][j] += factor[i][k] * factor[j][k];
            b[i] += a[i][j] * expected[j];
        }
    const auto solved = solve_spd_3x3(a, b);
    for (size_t i = 0; i < 3; ++i) {
        check.same(solved[i], expected[i], 2e-8, 1e-9, "SPD manufactured solution");
        long double reconstructed = 0, magnitude = 0;
        for (size_t j = 0; j < 3; ++j) {
            reconstructed += static_cast<long double>(a[i][j]) * solved[j];
            magnitude += std::abs(static_cast<long double>(a[i][j]) * solved[j]);
        }
        check.require(std::abs(reconstructed - b[i]) <= 1e-12L * (magnitude + 1), "SPD backward residual");
    }
    ++check.differential;
    ++check.properties;
    if (vectors) for (double value : solved) *vectors << ',' << value;
}

void cpa_case(Random& rng, Checks& check, CollisionRiskEngine& engine, std::ostream* vectors) {
    const bool matching_speed = check.index % 16 == 3;
    const State6 own{rng.between(-2000, 2000), rng.between(-2000, 2000),
        rng.between(-pi, pi), rng.between(0, 18), rng.between(-2, 2), 0};
    TrafficVesselTelemetry target;
    target.vessel_id = static_cast<uint32_t>(check.index % 257 + 1);
    target.active = 1;
    target.loa_m = rng.between(10, 260);
    target.pos_std_m = rng.between(2, 80);
    target.state = {own[0] + rng.between(-2700, 2700), own[1] + rng.between(-2700, 2700),
        matching_speed ? own[2] : rng.between(-pi, pi),
        matching_speed ? own[3] : rng.between(0, 18),
        matching_speed ? own[4] : rng.between(-2, 2), 0};
    const VesselPredictionResult absent{};
    const auto risk = engine.evaluate_pair(own, absent, target, absent, static_cast<double>(check.index));
    const auto ov = polar_velocity(own[3], own[4], own[2]);
    const auto tv = polar_velocity(target.state[3], target.state[4], target.state[2]);
    const long double x = target.state[0] - own[0], y = target.state[1] - own[1];
    const long double vx = tv[0] - ov[0], vy = tv[1] - ov[1];
    const auto distance = [&](long double t) { return std::hypot(x + vx * t, y + vy * t); };
    // Convex one-dimensional minimization independent of the production projection.
    long double lo = 0, hi = 120;
    if (std::hypot(vx, vy) <= 0.001L) hi = 0;
    for (int j = 0; j < 64 && hi > lo; ++j) {
        const long double a = (2 * lo + hi) / 3, b = (lo + 2 * hi) / 3;
        if (distance(a) <= distance(b)) hi = b;
        else lo = a;
    }
    const long double t = (lo + hi) / 2;
    check.same(risk.linear_tcpa_s, static_cast<double>(t), 3e-5, 1e-8, "continuous TCPA");
    check.same(risk.linear_cpa_m, static_cast<double>(distance(t)), 1e-8, 1e-10, "continuous CPA");
    const double discrete = static_cast<double>(std::min(distance(std::floor(t)), distance(std::ceil(t))));
    check.same(risk.nonlinear_cpa_m, discrete, 1e-8, 1e-10, "grid CPA without trajectories");
    // Circular domain with isotropic fallback covariance reduces to a scalar
    // Gaussian proximity integral. The maximum is over the forecast grid.
    long double intrusion = 0;
    for (int step = 1; step <= kHorizonSteps; ++step) {
        const long double sigma = std::hypot(2.0L + step / 2.0L, target.pos_std_m + step * 0.6L);
        const long double z = (100.0L + target.loa_m / 2.0L - distance(step)) /
            (sigma * std::numbers::sqrt2_v<long double>);
        intrusion = std::max(intrusion, 0.5L + std::erf(z) / 2.0L);
    }
    check.same(risk.domain_intrusion_prob, static_cast<double>(intrusion), 2e-12, 1e-11, "isotropic risk probability");
    ++check.differential;
    check.require(risk.risk_score >= 0 && risk.risk_score <= 1 &&
        risk.domain_intrusion_prob >= 0 && risk.domain_intrusion_prob <= 1, "bounded risk and probability");
    check.require(risk.linear_tcpa_s >= 0 && risk.linear_tcpa_s <= kHorizonSteps &&
        risk.nonlinear_cpa_m <= risk.range_now_m && risk.cpa_uncertainty_m >= 3, "CPA bounds");
    ++check.properties;
    if (vectors) *vectors << ',' << risk.linear_cpa_m << ',' << risk.linear_tcpa_s
        << ',' << risk.nonlinear_cpa_m << ',' << risk.domain_intrusion_prob;
}
}

int main(int argc, char** argv) {
    if (argc < 3 || argc > 5) {
        std::cerr << "usage: nereus_validation_numerical SEED COUNT [START [vectors]]\n";
        return 2;
    }
    const uint64_t seed = std::stoull(argv[1]);
    const uint64_t count = std::stoull(argv[2]);
    const uint64_t start = argc >= 4 ? std::stoull(argv[3]) : 0;
    if (count == 0 || count > std::numeric_limits<uint64_t>::max() - start) return 2;
    auto* vectors = argc == 5 && std::string(argv[4]) == "vectors" ? &std::cout : nullptr;
    std::cerr << "seed=" << seed << " start=" << start << " count=" << count << '\n';
    Checks checks;
    RiskConfig config;
    config.own_domain = {100, 100, 100, 100};
    CollisionRiskEngine engine(config);
    for (uint64_t offset = 0; offset < count; ++offset) {
        checks.index = start + offset;
        Random rng{seed ^ (checks.index * 0xd1b54a32d192ed03ULL)};
        if (vectors) *vectors << std::setprecision(17) << checks.index;
        switch (checks.index % 4) {
            case 0: frame_case(rng, checks, vectors); break;
            case 1: turn_case(rng, checks, vectors); break;
            case 2: spd_case(rng, checks, vectors); break;
            case 3: cpa_case(rng, checks, engine, vectors); break;
        }
        if (vectors) *vectors << '\n';
    }
    auto& summary = vectors ? std::cerr : std::cout;
    summary << "{\"seed\":" << seed << ",\"start\":" << start
        << ",\"differential_cases\":" << checks.differential
        << ",\"property_evaluations\":" << checks.properties
        << ",\"failed_assertions\":" << checks.failures << "}\n";
    return checks.failures == 0 ? 0 : 1;
}
