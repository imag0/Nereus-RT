#include "nereus_rt/collision.hpp"
#include "nereus_rt/estimation.hpp"
#include "nereus_rt/prediction.hpp"
#include "nereus_rt/scheduler.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>

namespace {
using namespace nereus_rt;
constexpr int family_count = 12;
constexpr int contact_cap = 5;

struct Random {
    uint64_t bits;
    double get(double lo, double hi) {
        bits ^= bits >> 12;
        bits ^= bits << 25;
        bits ^= bits >> 27;
        return lo + (hi - lo) * static_cast<double>((bits * 2685821657736338717ULL) >> 11) * 0x1p-53;
    }
};

struct Counts {
    uint64_t ticks = 0, checks = 0, failures = 0, forecasts = 0, cached = 0, sheds = 0;
    uint64_t added = 0, removed = 0, digest = 0;
    std::array<uint64_t, family_count> families{};
    std::array<uint64_t, 4> risks{};
    std::ostringstream trace;
    void require(bool ok, uint64_t episode, uint64_t tick, const char* contract) {
        ++checks;
        if (!ok && failures++ < 10)
            trace << "episode=" << episode << ",cycle=" << tick << ",contract=" << contract << '\n';
    }
};

TrafficVesselTelemetry target(Random& rng, size_t family, size_t j, uint32_t id) {
    TrafficVesselTelemetry vessel;
    vessel.vessel_id = id;
    vessel.active = 1;
    vessel.pos_std_m = rng.get(2, 15);
    vessel.loa_m = rng.get(15, 160);
    const double d = rng.get(160, 850), offset = rng.get(-38, 38);
    const double speed = rng.get(3, 10), turn = rng.get(-0.02, 0.02);
    switch (family) {
        case 0: vessel.state = {offset, d, kPi, speed, 0, 0}; break;
        case 1: vessel.state = {d, d * 0.7, -kPi / 2, speed, 0, 0}; break;
        case 2: vessel.state = {offset, d, 0, rng.get(0.8, 2.8), 0, 0}; break;
        case 3: vessel.state = {j % 2 == 0 ? d : -d, d * 0.7, j % 2 == 0 ? -kPi / 2 : kPi / 2, speed, 0, 0}; break;
        case 4:
            vessel.vessel_class = VesselClass::FISHING;
            vessel.state = {rng.get(-800, 800), rng.get(100, 800), rng.get(-kPi, kPi), rng.get(0.1, 4), 0, turn};
            break;
        case 5:
            vessel.state = {offset * 6, offset >= 0 ? d + 2450 : d, rng.get(-kPi, kPi), 0, 0, 0};
            break;
        case 6: vessel.state = {d, d * 0.8, -kPi / 2, rng.get(0.05, 0.4), 0, 0}; break;
        case 7: vessel.state = {offset * 7, d * 2, kPi, rng.get(17, 25), 0, 0}; break;
        case 8: vessel.state = {d, d, -kPi / 2, speed, 0, turn}; break;
        case 9: vessel.state = {d, d, -kPi / 2, speed, 0, 0}; break;
        case 10:
            vessel.vessel_class = VesselClass::RAM;
            vessel.nav_status = VesselNavStatus::RESTRICTED_MANOEUVRABILITY;
            vessel.state = {d, d * 0.8, -kPi / 2, speed, 0, 0};
            break;
        default:
            vessel.has_ais = 0;
            vessel.ais_status_discrepancy = 1;
            vessel.pos_std_m = rng.get(45, 200);
            vessel.state = {d, d * 0.8, -kPi / 2, speed, 0, turn};
    }
    return vessel;
}

bool valid_prediction(const VesselPredictionResult& p) {
    if (!p.valid) return false;
    for (size_t t : {0, 14, 29, 59, 119}) {
        for (size_t axis = 0; axis < 6; ++axis)
            if (!std::isfinite(p.trajectory[t * 6 + axis])) return false;
        const auto* c = p.cov_xy.data() + t * 4;
        if (!(c[0] >= 0 && c[3] >= 0 && c[0] * c[3] - c[1] * c[2] >= -1e-8))
            return false;
    }
    return true;
}

Counts run(uint64_t seed, uint64_t start, uint64_t end, uint64_t ticks) {
    Counts out;
    TrajectoryPredictor predictor;
    auto storage = std::make_unique<std::array<VesselPredictionResult, contact_cap>>();
    auto& predictions = *storage;
    CollisionRiskEngine engine;
    TargetTrackFilter filter;
    std::array<TrafficVesselTelemetry, contact_cap> actors{}, filtered{};
    std::array<TargetCollisionRisk, contact_cap> risks{};
    std::array<uint64_t, contact_cap> last_update{};
    const VesselPredictionResult straight_own{};
    for (uint64_t id = start; id < end; ++id) {
        const size_t family = id % family_count;
        ++out.families[family];
        const uint64_t bits = seed ^ id * 0xd1b54a32d192ed03ULL;
        Random rng{bits ? bits : 0xe9a2358e9ae9caaeULL};
        const size_t count = (family == 3 || family == 4) ? contact_cap : 1;
        for (size_t j = 0; j < count; ++j) actors[j] = target(rng, family, j, static_cast<uint32_t>(j + 1));
        last_update.fill(0);
        engine.reset();
        filter.reset();
        RiskAdaptiveScheduler scheduler;
        State6 own{0, 0, 0, rng.get(6, 12), 0, 0};
        const bool drops = id % 4 == 2;
        const auto visibility = family == 11 ? VisibilityRegime::RESTRICTED_VISIBILITY : VisibilityRegime::IN_SIGHT;
        uint64_t digest = id + 1;
        for (uint64_t cycle = 0; cycle < ticks; ++cycle) {
            const double time = static_cast<double>(cycle) * 0.1;
            const bool replace = drops && cycle == ticks / 2;
            if (replace) {
                actors[0] = target(rng, family, 0, 20);
                ++out.added;
                ++out.removed;
            }
            if (family == 8 && cycle == ticks / 3) actors[0].state[2] += 0.7;
            if (family == 9 && cycle == ticks / 3) actors[0].state[3] *= 0.5;
            for (size_t j = 0; j < count; ++j) {
                auto& actor = actors[j];
                const Vec3 velocity{actor.state[3], actor.state[4], actor.state[5]};
                se2_pose_step(actor.state[0], actor.state[1], actor.state[2], velocity, velocity, 0.1);
                actor.timestamp_s = time;
                actor.sog_mps = actor.state[3];
                actor.cog_rad = wrap_pi(actor.state[2]);
            }
            filter.smooth_targets(2, time, actors.data(), filtered.data(), static_cast<uint32_t>(count));
            const double elapsed_us = (cycle < ticks / 2 || id % 4 == 0) ? 76000 : 45000;
            for (size_t j = 0; j < count; ++j) {
                auto& contact = filtered[j];
                const auto decision = scheduler.plan_target(contact.vessel_id, cycle, elapsed_us);
                out.require(decision.effective_risk != RiskTier::CRITICAL ||
                    cycle == 0 || last_update[j] == cycle || decision.run_this_cycle,
                    id, cycle, "critical contacts refresh every cycle");
                if (decision.deadline_shed) ++out.sheds;
                if (cycle == 0 || decision.run_this_cycle || (j == 0 && replace)) {
                    predictions[j] = predictor.predict_target(contact, decision.fidelity,
                        decision.effective_risk, time, cycle, 10.0);
                    scheduler.mark_updated(contact.vessel_id, cycle);
                    last_update[j] = cycle;
                    ++out.forecasts;
                } else {
                    predictions[j] = TrajectoryPredictor::advance_cached_prediction(predictions[j],
                        contact, time, decision.effective_risk, decision.fidelity, 10.0);
                    ++out.cached;
                }
                out.require(predictions[j].vessel_id == actors[j].vessel_id &&
                    valid_prediction(predictions[j]), id, cycle, "target identity, finite trajectory and PSD covariance");
                out.require(cycle - last_update[j] < 10 && predictions[j].freshness_age_s >= 0 &&
                    predictions[j].freshness_age_s < 1.01, id, cycle, "bounded target forecast age");
            }
            const size_t n = engine.evaluate_all(own, straight_own, filtered.data(), predictions.data(),
                count, risks.data(), risks.size(), time, visibility, WaterwayType::OPEN_SEA);
            out.require(n == count, id, cycle, "all tracked contacts evaluated");
            scheduler.update_risks(risks.data(), n);
            for (size_t j = 0; j < n; ++j) {
                const auto& r = risks[j];
                const auto* schedule = scheduler.find_state(r.target_id);
                out.require(r.risk_score >= 0 && r.risk_score <= 1 &&
                    r.domain_intrusion_prob >= 0 && r.domain_intrusion_prob <= 1 &&
                    r.linear_tcpa_s >= 0 && r.linear_tcpa_s <= 120 && r.nonlinear_cpa_m >= 0,
                    id, cycle, "finite bounded risk, probability and CPA");
                out.require(schedule && schedule->effective_tier >= r.risk_tier,
                    id, cycle, "immediate escalation");
                ++out.risks[static_cast<size_t>(r.risk_tier)];
                digest = (digest ^ (static_cast<uint64_t>(r.encounter) << 16 |
                    static_cast<uint64_t>(r.own_role) << 8 | static_cast<uint64_t>(r.risk_tier))) * 1099511628211ULL;
            }
            ++out.ticks;
            own[1] += own[3] * 0.1;
        }
        out.digest ^= digest;
    }
    return out;
}

template <size_t N>
void write_array(const std::array<uint64_t, N>& entries) {
    std::cout << '[';
    for (size_t j = 0; j < N; ++j) std::cout << (j == 0 ? "" : ",") << entries[j];
    std::cout << ']';
}
}

int main(int argc, char** argv) {
    if (argc < 4 || argc > 6) {
        std::cerr << "usage: nereus_validation_replay SEED SCENARIOS JOBS [TICKS [START]]\n";
        return 2;
    }
    const uint64_t seed = std::stoull(argv[1]), episodes = std::stoull(argv[2]);
    const uint64_t jobs = std::stoull(argv[3]), ticks = argc >= 5 ? std::stoull(argv[4]) : 12;
    const uint64_t start = argc >= 6 ? std::stoull(argv[5]) : 0;
    if (episodes == 0 || jobs == 0 || jobs > 128 || ticks < 4 || ticks > 1000000 ||
        episodes > std::numeric_limits<uint64_t>::max() - start) return 2;
    const auto begin = std::chrono::steady_clock::now();
    std::vector<std::future<Counts>> pool;
    for (uint64_t j = 0, n = std::min(jobs, episodes); j < n; ++j) {
        const auto boundary = [=](uint64_t i) { return start + (episodes / n) * i + std::min(i, episodes % n); };
        pool.push_back(std::async(std::launch::async, run, seed, boundary(j), boundary(j + 1), ticks));
    }
    Counts total;
    for (auto& pending : pool) {
        auto part = pending.get();
        total.ticks += part.ticks;
        total.checks += part.checks;
        total.failures += part.failures;
        total.forecasts += part.forecasts;
        total.cached += part.cached;
        total.sheds += part.sheds;
        total.added += part.added;
        total.removed += part.removed;
        total.digest ^= part.digest;
        for (size_t j = 0; j < total.families.size(); ++j) total.families[j] += part.families[j];
        for (size_t j = 0; j < total.risks.size(); ++j) total.risks[j] += part.risks[j];
        std::cerr << part.trace.str();
    }
    std::cout << "{\"seed\":" << seed << ",\"start\":" << start << ",\"scenarios\":" << episodes
        << ",\"ticks_per_scenario\":" << ticks << ",\"ticks\":" << total.ticks
        << ",\"assertions\":" << total.checks << ",\"failed_assertions\":" << total.failures
        << ",\"forecast_refreshes\":" << total.forecasts << ",\"cache_advances\":" << total.cached
        << ",\"shed_decisions\":" << total.sheds << ",\"spawned\":" << total.added
        << ",\"despawned\":" << total.removed << ",\"discrete_digest\":\"" << std::hex << total.digest
        << std::dec << "\",\"wall_s\":" << std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count()
        << ",\"family_counts\":";
    write_array(total.families);
    std::cout << ",\"risk_counts_low_to_critical\":";
    write_array(total.risks);
    std::cout << "}\n";
    return total.failures == 0 ? 0 : 1;
}
