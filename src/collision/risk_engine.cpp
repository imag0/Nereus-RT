#include "nereus_rt/collision.hpp"
#include "nereus_rt/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace nereus_rt {
namespace {

double elliptical_domain_radius(const VesselSafetyDomain& dom, double rel_angle_body_rad) {
    double ca = std::cos(rel_angle_body_rad);
    double sa = std::sin(rel_angle_body_rad);
    double a = (ca >= 0.0) ? dom.fore_m : dom.aft_m;
    double b = (sa >= 0.0) ? dom.stbd_m : dom.port_m;
    double denom = std::sqrt((ca / a) * (ca / a) + (sa / b) * (sa / b));
    return (denom > 1e-9) ? (1.0 / denom) : std::min(a, b);
}

double normal_cdf(double z) {
    return 0.5 * std::erfc(-z * 0.7071067811865475);
}

}  // namespace

void CollisionRiskEngine::reset() {
    colreg_.reset();
    std::fill(risk_hist_.begin(), risk_hist_.end(), TargetRiskHysteresis{});
    eval_seq_ = 0;
    risk_oscillation_count_ = 0;
}

RiskTier CollisionRiskEngine::apply_risk_hysteresis(uint32_t vessel_id, RiskTier raw_tier) {
    ++eval_seq_;
    TargetRiskHysteresis* entry = nullptr;
    TargetRiskHysteresis* free_slot = nullptr;
    TargetRiskHysteresis* oldest_slot = &risk_hist_[0];
    for (auto& rh : risk_hist_) {
        if (rh.active && rh.vessel_id == vessel_id) {
            entry = &rh;
            break;
        }
        if (!rh.active && !free_slot) free_slot = &rh;
        if (rh.last_seen_seq < oldest_slot->last_seen_seq) oldest_slot = &rh;
    }
    if (!entry) {
        TargetRiskHysteresis& pick = free_slot ? *free_slot : *oldest_slot;
        pick = TargetRiskHysteresis{};
        pick.active = true;
        pick.vessel_id = vessel_id;
        pick.stable_tier = raw_tier;
        pick.demote_count = 0;
        pick.last_seen_seq = eval_seq_;
        return raw_tier;
    }
    entry->last_seen_seq = eval_seq_;

    int raw_v = static_cast<int>(raw_tier);
    int cur_v = static_cast<int>(entry->stable_tier);
    if (raw_v > cur_v) {
        // Safety-critical escalation is always immediate
        entry->stable_tier = raw_tier;
        entry->demote_count = 0;
    } else if (raw_v == cur_v) {
        entry->demote_count = 0;
    } else {
        ++entry->demote_count;
        if (entry->demote_count >= cfg_.demote_hysteresis_cycles) {
            if (cur_v >= static_cast<int>(RiskTier::HIGH) && raw_v < cur_v) {
                ++risk_oscillation_count_;
            }
            entry->stable_tier = raw_tier;
            entry->demote_count = 0;
        }
    }
    return entry->stable_tier;
}

TargetCollisionRisk CollisionRiskEngine::evaluate_pair(
    const State6& own_now,
    const VesselPredictionResult& own_pred,
    const TrafficVesselTelemetry& tgt_now,
    const VesselPredictionResult& tgt_pred,
    double sim_time_s,
    VisibilityRegime visibility,
    WaterwayType waterway
) {
    TargetCollisionRisk out;
    out.target_id = tgt_now.vessel_id;
    std::memcpy(out.name, tgt_now.name, sizeof(out.name));

    double de0 = tgt_now.state[0] - own_now[0];
    double dn0 = tgt_now.state[1] - own_now[1];
    out.range_now_m = std::hypot(de0, dn0);
    double brg_true = std::atan2(de0, dn0);
    out.bearing_rel_rad = wrap_pi(brg_true - own_now[2]);

    // 1. Classical linear CV CPA / TCPA using true earth velocities (heading + drift)
    auto vo_en = body_to_earth_vel({own_now[3], own_now[4]}, own_now[2]);
    double own_sog = std::hypot(vo_en[0], vo_en[1]);
    double own_cog = (own_sog > 0.3) ? std::atan2(vo_en[0], vo_en[1]) : own_now[2];
    auto vt_en = body_to_earth_vel({tgt_now.state[3], tgt_now.state[4]}, tgt_now.state[2]);
    double rve = vt_en[0] - vo_en[0];
    double rvn = vt_en[1] - vo_en[1];
    double rv2 = rve * rve + rvn * rvn;
    if (rv2 > 1e-6) {
        double tcpa = -(de0 * rve + dn0 * rvn) / rv2;
        out.linear_tcpa_s = clamp_val(tcpa, 0.0, static_cast<double>(kHorizonSteps));
        double de_c = de0 + rve * out.linear_tcpa_s;
        double dn_c = dn0 + rvn * out.linear_tcpa_s;
        out.linear_cpa_m = std::hypot(de_c, dn_c);
    } else {
        out.linear_tcpa_s = 0.0;
        out.linear_cpa_m = out.range_now_m;
    }

    // 2. Nonlinear trajectory-based CPA / TCPA & uncertainty-aware intrusion prob over t=1..120s
    double best_dist = out.range_now_m;
    double best_t = 0.0;
    double best_sigma = std::max(5.0, tgt_now.pos_std_m);
    double best_oe = own_now[0], best_on = own_now[1], best_te = tgt_now.state[0], best_tn = tgt_now.state[1];
    double max_intrusion_prob = 0.0;
    uint8_t breach = 0;

    for (int s = 0; s < kHorizonSteps; ++s) {
        double oe = own_pred.valid ? own_pred.trajectory[s * 6 + 0] : (own_now[0] + vo_en[0] * (s + 1));
        double on = own_pred.valid ? own_pred.trajectory[s * 6 + 1] : (own_now[1] + vo_en[1] * (s + 1));
        double opsi = own_pred.valid ? own_pred.trajectory[s * 6 + 2] : own_now[2];

        double te = tgt_pred.valid ? tgt_pred.trajectory[s * 6 + 0] : (tgt_now.state[0] + vt_en[0] * (s + 1));
        double tn = tgt_pred.valid ? tgt_pred.trajectory[s * 6 + 1] : (tgt_now.state[1] + vt_en[1] * (s + 1));

        double de = te - oe;
        double dn = tn - on;
        double dist = std::hypot(de, dn);

        double ux = (dist > 1e-3) ? (de / dist) : 1.0;
        double uy = (dist > 1e-3) ? (dn / dist) : 0.0;

        double see = own_pred.valid ? own_pred.cov_xy[s * 4 + 0] : std::pow(2.0 + 0.5 * (s + 1), 2);
        double sen = own_pred.valid ? own_pred.cov_xy[s * 4 + 1] : 0.0;
        double snn = own_pred.valid ? own_pred.cov_xy[s * 4 + 3] : std::pow(2.0 + 0.5 * (s + 1), 2);

        double t_var_base = std::pow(tgt_now.pos_std_m + 0.6 * (s + 1), 2);
        double tee = tgt_pred.valid ? tgt_pred.cov_xy[s * 4 + 0] : t_var_base;
        double ten = tgt_pred.valid ? tgt_pred.cov_xy[s * 4 + 1] : 0.0;
        double tnn = tgt_pred.valid ? tgt_pred.cov_xy[s * 4 + 3] : t_var_base;

        double c_ee = see + tee;
        double c_en = sen + ten;
        double c_nn = snn + tnn;
        double los_var = std::max(9.0, ux * ux * c_ee + 2.0 * ux * uy * c_en + uy * uy * c_nn);
        double los_std = std::sqrt(los_var);

        double rel_ang = wrap_pi(std::atan2(de, dn) - opsi);
        double dom_r = elliptical_domain_radius(cfg_.own_domain, rel_ang) + 0.5 * tgt_now.loa_m;

        double p_breach = normal_cdf((dom_r - dist) / los_std);
        if (p_breach > max_intrusion_prob) max_intrusion_prob = p_breach;
        if (dist <= dom_r) breach = 1;

        if (dist < best_dist) {
            best_dist = dist;
            best_t = static_cast<double>(s + 1);
            best_sigma = los_std;
            best_oe = oe;
            best_on = on;
            best_te = te;
            best_tn = tn;
        }
    }

    out.nonlinear_cpa_m = best_dist;
    out.nonlinear_tcpa_s = best_t;
    out.own_cpa_e = best_oe;
    out.own_cpa_n = best_on;
    out.tgt_cpa_e = best_te;
    out.tgt_cpa_n = best_tn;
    out.cpa_uncertainty_m = best_sigma;
    out.domain_intrusion_prob = clamp_val(max_intrusion_prob, 0.0, 1.0);
    out.domain_breach_predicted = breach;

    // 3. Deterministic COLREG 1972 assessment & persistence
    colreg_.evaluate_target(
        sim_time_s, visibility, waterway,
        own_now, own_sog, own_cog, tgt_now, out
    );

    // 4. Composite risk score in [0, 1] with hysteretic risk classification
    double eff_cpa = std::min(out.nonlinear_cpa_m, out.linear_cpa_m);
    double eff_tcpa = (out.nonlinear_cpa_m <= out.linear_cpa_m) ? out.nonlinear_tcpa_s : out.linear_tcpa_s;

    double dist_term = std::exp(-eff_cpa / 450.0);
    double time_term = std::exp(-std::max(0.0, eff_tcpa) / 90.0);
    double score = clamp_val(
        0.50 * dist_term * (0.4 + 0.6 * time_term) + 0.50 * out.domain_intrusion_prob,
        0.0,
        1.0
    );
    out.risk_score = score;

    RiskTier raw_risk = RiskTier::LOW;
    if ((eff_cpa <= cfg_.cpa_critical_m && eff_tcpa <= cfg_.tcpa_critical_s) ||
        out.domain_intrusion_prob >= cfg_.domain_prob_critical || breach || out.intervention_required) {
        raw_risk = RiskTier::CRITICAL;
    } else if ((eff_cpa <= cfg_.cpa_high_m && eff_tcpa <= cfg_.tcpa_high_s) ||
               out.domain_intrusion_prob >= cfg_.domain_prob_high || score >= 0.45) {
        raw_risk = RiskTier::HIGH;
    } else if (eff_cpa <= cfg_.cpa_moderate_m || out.range_now_m <= 1600.0 || score >= 0.18) {
        raw_risk = RiskTier::MODERATE;
    } else {
        raw_risk = RiskTier::LOW;
    }

    out.risk_tier = apply_risk_hysteresis(tgt_now.vessel_id, raw_risk);
    return out;
}

size_t CollisionRiskEngine::evaluate_all(
    const State6& own_now,
    const VesselPredictionResult& own_pred,
    const TrafficVesselTelemetry* targets,
    const VesselPredictionResult* tgt_preds,
    size_t count,
    TargetCollisionRisk* out_risks,
    size_t max_out,
    double sim_time_s,
    VisibilityRegime visibility,
    WaterwayType waterway
) {
    size_t n = std::min(count, max_out);
    for (auto& rh : risk_hist_) {
        if (!rh.active) continue;
        bool seen = false;
        for (size_t i = 0; i < n; ++i) {
            if (targets[i].active && targets[i].vessel_id == rh.vessel_id) {
                seen = true;
                break;
            }
        }
        if (!seen) rh = TargetRiskHysteresis{};
    }
    for (size_t i = 0; i < n; ++i) {
        out_risks[i] = evaluate_pair(
            own_now, own_pred, targets[i], tgt_preds[i],
            sim_time_s, visibility, waterway
        );
    }
    std::sort(out_risks, out_risks + n, [](const TargetCollisionRisk& a, const TargetCollisionRisk& b) {
        if (a.risk_tier != b.risk_tier) return static_cast<int>(a.risk_tier) > static_cast<int>(b.risk_tier);
        return a.risk_score > b.risk_score;
    });
    return n;
}

}  // namespace nereus_rt
