#include "nereus_rt/colreg.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace nereus_rt {
namespace {

int vessel_privilege_rank(VesselClass vc, VesselNavStatus st) {
    // Rule 18 rough priority hierarchy (higher = more privileged / restricted)
    if (vc == VesselClass::NUC || st == VesselNavStatus::NOT_UNDER_COMMAND || st == VesselNavStatus::AGROUND) return 5;
    if (vc == VesselClass::RAM || st == VesselNavStatus::RESTRICTED_MANOEUVRABILITY) return 4;
    if (vc == VesselClass::CBD || st == VesselNavStatus::CONSTRAINED_BY_DRAUGHT) return 3;
    if (vc == VesselClass::FISHING || st == VesselNavStatus::ENGAGED_IN_FISHING) return 2;
    if (vc == VesselClass::SAILING || st == VesselNavStatus::UNDERWAY_SAILING) return 1;
    return 0;  // POWER_DRIVEN / PILOT
}

const char* nav_status_short(VesselNavStatus st) {
    switch (st) {
        case VesselNavStatus::NOT_UNDER_COMMAND: return "NUC";
        case VesselNavStatus::RESTRICTED_MANOEUVRABILITY: return "RAM";
        case VesselNavStatus::CONSTRAINED_BY_DRAUGHT: return "CBD";
        case VesselNavStatus::ENGAGED_IN_FISHING: return "FISHING";
        case VesselNavStatus::UNDERWAY_SAILING: return "SAILING";
        case VesselNavStatus::AT_ANCHOR: return "AT_ANCHOR";
        case VesselNavStatus::MOORED: return "MOORED";
        case VesselNavStatus::AGROUND: return "AGROUND";
        default: return "POWER_UNDERWAY";
    }
}

}  // namespace

void ColregEngine::reset() {
    std::fill(records_.begin(), records_.end(), EncounterRecord{});
    encounter_oscillation_count_ = 0;
}

const EncounterRecord* ColregEngine::find_record(uint32_t target_id) const {
    for (const auto& r : records_) {
        if (r.active && r.target_id == target_id) return &r;
    }
    return nullptr;
}

EncounterRecord& ColregEngine::get_or_create(uint32_t target_id) {
    EncounterRecord* free_slot = nullptr;
    EncounterRecord* oldest_slot = &records_[0];
    for (auto& r : records_) {
        if (r.active && r.target_id == target_id) return r;
        if (!r.active && !free_slot) free_slot = &r;
        if (r.prev_sim_time_s < oldest_slot->prev_sim_time_s) oldest_slot = &r;
    }
    EncounterRecord& pick = free_slot ? *free_slot : *oldest_slot;
    pick = EncounterRecord{};
    pick.active = true;
    pick.target_id = target_id;
    return pick;
}

const char* ColregEngine::encounter_name(EncounterType e) {
    switch (e) {
        case EncounterType::HEAD_ON: return "HEAD_ON";
        case EncounterType::CROSSING_GIVE_WAY: return "CROSSING_GIVE_WAY";
        case EncounterType::CROSSING_STAND_ON: return "CROSSING_STAND_ON";
        case EncounterType::OVERTAKING: return "OVERTAKING";
        case EncounterType::BEING_OVERTAKEN: return "BEING_OVERTAKEN";
        case EncounterType::PARALLEL_NAV: return "PARALLEL_NAV";
        case EncounterType::DIVERGING: return "DIVERGING";
        case EncounterType::RESTRICTED_VIS_RADAR: return "RESTRICTED_VIS_RADAR";
        case EncounterType::SPECIAL_PRIVILEGED: return "SPECIAL_PRIVILEGED";
        case EncounterType::AMBIGUOUS_UNCERTAIN: return "AMBIGUOUS_UNCERTAIN";
        case EncounterType::SAFE_MONITOR: return "SAFE_MONITOR";
        default: return "NONE";
    }
}

const char* ColregEngine::role_name(ColregRole r) {
    switch (r) {
        case ColregRole::GIVE_WAY: return "Give-way";
        case ColregRole::STAND_ON: return "Stand-on";
        case ColregRole::MUTUAL_STARBOARD: return "Both vessels alter starboard";
        case ColregRole::RESTRICTED_PRECAUTION: return "Rule 19 Precaution (Both Keep Clear)";
        case ColregRole::UNCERTAIN_CONSERVATIVE: return "Conservative Keep-Clear";
        default: return "Monitoring";
    }
}

const char* ColregEngine::phase_name(EncounterPhase p) {
    switch (p) {
        case EncounterPhase::DETECTED: return "Detected";
        case EncounterPhase::MONITORING: return "Monitoring";
        case EncounterPhase::ENCOUNTER_ESTABLISHED: return "Encounter Established";
        case EncounterPhase::GIVE_WAY_REQUIRED: return "Give-way Action Required";
        case EncounterPhase::STAND_ON_MONITORING: return "Stand-on (Monitoring Give-way)";
        case EncounterPhase::STAND_ON_ACTION_PERMITTED: return "Stand-on Action Permitted (Rule 17a(ii))";
        case EncounterPhase::EMERGENCY_ACTION_REQUIRED: return "Emergency Avoiding Action Required (Rule 17b)";
        case EncounterPhase::MANOEUVRE_IN_PROGRESS: return "Manoeuvre In Progress";
        case EncounterPhase::PASSING: return "Passing Clear";
        case EncounterPhase::PAST_AND_CLEAR: return "Past and Clear";
        default: return "Indeterminate";
    }
}

std::string ColregEngine::rules_summary(uint32_t m) {
    if (m == ColregRuleMask::NONE) return "5, 7";
    std::string out;
    auto add = [&](const char* r) {
        if (!out.empty()) out += ", ";
        out += r;
    };
    if (m & ColregRuleMask::R2_RESPONSIBILITY) add("2");
    if (m & ColregRuleMask::R6_SAFE_SPEED) add("6");
    if (m & ColregRuleMask::R7_RISK_COLLISION) add("7");
    if (m & ColregRuleMask::R8_ACTION_AVOID) add("8");
    if (m & ColregRuleMask::R9_NARROW_CHANNEL) add("9");
    if (m & ColregRuleMask::R10_TSS) add("10");
    if (m & ColregRuleMask::R13_OVERTAKING) add("13");
    if (m & ColregRuleMask::R14_HEAD_ON) add("14");
    if (m & ColregRuleMask::R15_CROSSING) add("15");
    if (m & ColregRuleMask::R16_GIVE_WAY) add("16");
    if (m & ColregRuleMask::R17_STAND_ON) add("17");
    if (m & ColregRuleMask::R18_RESPONSIBILITIES) add("18");
    if (m & ColregRuleMask::R19_RESTRICTED_VIS) add("19");
    return out;
}

void ColregEngine::evaluate_target(
    double sim_time_s,
    VisibilityRegime visibility,
    WaterwayType waterway,
    const State6& own_state,
    double own_sog,
    double own_cog,
    const TrafficVesselTelemetry& tgt,
    TargetCollisionRisk& rk
) {
    EncounterRecord& rec = get_or_create(tgt.vessel_id);
    rk.visibility = visibility;
    rk.tgt_class = tgt.vessel_class;
    rk.tgt_nav_status = tgt.nav_status;

    double de = tgt.state[0] - own_state[0];
    double dn = tgt.state[1] - own_state[1];
    double rng = std::max(1.0, std::hypot(de, dn));

    // Distinct True Heading (lights/aspect) vs Course Over Ground (drift kinematics)
    double own_hdg = own_state[2];
    double tgt_hdg = tgt.state[2];
    auto vo_en = body_to_earth_vel({own_state[3], own_state[4]}, own_hdg);
    auto vt_en = body_to_earth_vel({tgt.state[3], tgt.state[4]}, tgt_hdg);
    double rve = vt_en[0] - vo_en[0];
    double rvn = vt_en[1] - vo_en[1];
    double closing_spd = -(de * rve + dn * rvn) / rng;  // >0 = range shrinking
    double brg_true_o2t = std::atan2(de, dn);
    double brg_true_t2o = std::atan2(-de, -dn);

    // Light-sector geometry MUST use TRUE HEADING (bow orientation), never confused with COG
    double brg_rel_rad = wrap_pi(brg_true_o2t - own_hdg);
    double tgt_aspect_rad = wrap_pi(brg_true_t2o - tgt_hdg);  // where ownship appears from target's bow
    double brg_deg = brg_rel_rad * (180.0 / kPi);
    double aspect_deg = tgt_aspect_rad * (180.0 / kPi);
    double hdg_diff_deg = std::abs(wrap_pi(tgt_hdg - own_hdg)) * (180.0 / kPi);
    double cog_diff_deg = std::abs(wrap_pi(tgt.cog_rad - own_cog)) * (180.0 / kPi);

    double d_brg_rate = 0.0;
    if (rec.prev_sim_time_s >= 0.0 && (sim_time_s - rec.prev_sim_time_s) > 1e-3) {
        double dt = sim_time_s - rec.prev_sim_time_s;
        d_brg_rate = wrap_pi(brg_rel_rad - rec.prev_bearing_rel_rad) / dt;
    }

    rk.bearing_rel_rad = brg_rel_rad;
    rk.bearing_rate_rps = d_brg_rate;
    rk.tgt_aspect_rad = tgt_aspect_rad;
    rk.closing_speed_mps = closing_spd;

    // 1. Validate AIS metadata consistency
    bool fixed_status = (tgt.nav_status == VesselNavStatus::AT_ANCHOR ||
                         tgt.nav_status == VesselNavStatus::MOORED ||
                         tgt.nav_status == VesselNavStatus::AGROUND);
    bool implausible_nuc = (tgt.nav_status == VesselNavStatus::NOT_UNDER_COMMAND && tgt.sog_mps > 4.5);
    bool ais_conflict = (!tgt.has_ais) || (tgt.ais_status_discrepancy != 0) ||
                        (fixed_status && tgt.sog_mps > 1.5) || implausible_nuc;
    rk.ais_uncertain = ais_conflict ? 1 : 0;

    // 2. Effective collision metrics
    double eff_cpa = std::min(rk.linear_cpa_m, rk.nonlinear_cpa_m);
    double eff_tcpa = (rk.nonlinear_cpa_m <= rk.linear_cpa_m) ? rk.nonlinear_tcpa_s : rk.linear_tcpa_s;
    double safe_dom = std::max(cfg_.safe_clear_cpa_m, 260.0 + tgt.loa_m);
    bool col_risk = (closing_spd > 0.05 && eff_cpa <= safe_dom && eff_tcpa <= 180.0) ||
                    (rng <= 380.0 && eff_cpa <= 300.0);

    // Track target manoeuvre observation (sustained COG/SOG change relative to last evaluation)
    if (rec.prev_sim_time_s >= 0.0) {
        double dcog_deg = std::abs(wrap_pi(tgt.cog_rad - rec.prev_tgt_cog_rad)) * (180.0 / kPi);
        double dsog = std::abs(tgt.sog_mps - rec.prev_tgt_sog_mps);
        if (dcog_deg > 1.2 || dsog > 0.35) {
            rk.target_manoeuvre_observed = 1;
        }
    }

    uint32_t rules = ColregRuleMask::R5_LOOKOUT | ColregRuleMask::R7_RISK_COLLISION;
    if (waterway == WaterwayType::NARROW_CHANNEL) rules |= ColregRuleMask::R9_NARROW_CHANNEL;
    if (waterway == WaterwayType::TSS) rules |= ColregRuleMask::R10_TSS;
    if (eff_cpa <= safe_dom) rules |= ColregRuleMask::R6_SAFE_SPEED | ColregRuleMask::R8_ACTION_AVOID;

    // 3. Determine raw classification for this tick
    EncounterType raw_type = EncounterType::SAFE_MONITOR;
    ColregRole raw_own_role = ColregRole::NONE;
    ColregRole raw_tgt_role = ColregRole::NONE;
    double conf = (tgt.pos_std_m > 12.0 || ais_conflict) ? 0.65 : 0.96;

    // Outside detection/risk bubble or clearly diverging safely
    if (rng > cfg_.detect_range_m || (closing_spd < -0.25 && eff_cpa > safe_dom && !rec.latched_overtaking)) {
        raw_type = (closing_spd < -0.25 && rng < 2600.0) ? EncounterType::DIVERGING : EncounterType::SAFE_MONITOR;
    } else if (visibility == VisibilityRegime::RESTRICTED_VISIBILITY) {
        // SECTION III: Rule 19 overrides Rules 11-18 ("not in sight of one another")
        raw_type = EncounterType::RESTRICTED_VIS_RADAR;
        raw_own_role = ColregRole::RESTRICTED_PRECAUTION;
        raw_tgt_role = ColregRole::RESTRICTED_PRECAUTION;
        rules |= ColregRuleMask::R6_SAFE_SPEED | ColregRuleMask::R8_ACTION_AVOID | ColregRuleMask::R19_RESTRICTED_VIS;
        if (col_risk && std::abs(aspect_deg) >= cfg_.sternlight_sector_deg && own_sog > tgt.sog_mps + 0.3) {
            rules |= ColregRuleMask::R13_OVERTAKING;
        }
    } else if (rec.latched_overtaking) {
        // RULE 13 PERSISTENCE: Overtaking never converts into crossing until FINALLY PAST AND CLEAR!
        raw_type = rec.own_is_overtaking ? EncounterType::OVERTAKING : EncounterType::BEING_OVERTAKEN;
        rules |= ColregRuleMask::R13_OVERTAKING;
        if (rec.own_is_overtaking) {
            raw_own_role = ColregRole::GIVE_WAY;
            raw_tgt_role = ColregRole::STAND_ON;
            rules |= ColregRuleMask::R16_GIVE_WAY;
        } else {
            raw_own_role = ColregRole::STAND_ON;
            raw_tgt_role = ColregRole::GIVE_WAY;
            rules |= ColregRuleMask::R17_STAND_ON;
        }
        bool fwd_clear = rec.own_is_overtaking ? (std::abs(aspect_deg) < 75.0) : (std::abs(brg_deg) < 80.0);
        if (closing_spd < -0.20 && fwd_clear && rng > std::max(450.0, 4.0 * tgt.loa_m)) {
            ++rec.clear_dwell;
            if (rec.clear_dwell >= 12) {
                rec.latched_overtaking = false;
                raw_type = EncounterType::DIVERGING;
                rec.phase = EncounterPhase::PAST_AND_CLEAR;
            }
        } else {
            rec.clear_dwell = 0;
        }
    } else {
        // Fresh evaluation in sight (Rules 11-18)
        bool target_aft_of_own_sternlight = (std::abs(brg_deg) >= cfg_.sternlight_sector_deg);
        bool target_aft_doubt = (std::abs(brg_deg) >= cfg_.overtaking_doubt_deg);
        bool own_aft_of_tgt_sternlight = (std::abs(aspect_deg) >= cfg_.sternlight_sector_deg);
        bool own_aft_doubt = (std::abs(aspect_deg) >= cfg_.overtaking_doubt_deg);

        // A. Rule 13 Overtaking (Target overtaking ownship OR ownship overtaking target)
        if (own_aft_of_tgt_sternlight && closing_spd > 0.25 && own_sog > 0.5) {
            raw_type = EncounterType::OVERTAKING;
            raw_own_role = ColregRole::GIVE_WAY;
            raw_tgt_role = ColregRole::STAND_ON;
            rules |= ColregRuleMask::R13_OVERTAKING | ColregRuleMask::R16_GIVE_WAY;
            if (col_risk || rng < 1400.0) {
                rec.latched_overtaking = true;
                rec.own_is_overtaking = true;
            }
        } else if (target_aft_of_own_sternlight && closing_spd > 0.25 && tgt.sog_mps > own_sog * 0.75) {
            raw_type = EncounterType::BEING_OVERTAKEN;
            raw_own_role = ColregRole::STAND_ON;
            raw_tgt_role = ColregRole::GIVE_WAY;
            rules |= ColregRuleMask::R13_OVERTAKING | ColregRuleMask::R17_STAND_ON;
            if (col_risk || rng < 1400.0) {
                rec.latched_overtaking = true;
                rec.own_is_overtaking = false;
            }
        } else if (own_aft_doubt && closing_spd > 0.35 && col_risk) {
            // Rule 13(c): When in any doubt, ownship shall assume she is overtaking and act accordingly
            raw_type = EncounterType::OVERTAKING;
            raw_own_role = ColregRole::UNCERTAIN_CONSERVATIVE;
            raw_tgt_role = ColregRole::STAND_ON;
            rules |= ColregRuleMask::R13_OVERTAKING | ColregRuleMask::R16_GIVE_WAY;
            conf *= 0.80;
        } else if (target_aft_doubt && closing_spd > 0.35 && std::abs(brg_deg) > 105.0 && col_risk) {
            raw_type = EncounterType::BEING_OVERTAKEN;
            raw_own_role = ColregRole::STAND_ON;
            raw_tgt_role = ColregRole::GIVE_WAY;
            rules |= ColregRuleMask::R13_OVERTAKING | ColregRuleMask::R17_STAND_ON;
            conf *= 0.85;
        } else {
            // B. Rule 18 Vessel-type priority (only when NOT overtaking under Rule 13!)
            int own_priv = vessel_privilege_rank(VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE);
            int tgt_priv = ais_conflict ? 0 : vessel_privilege_rank(tgt.vessel_class, tgt.nav_status);
            if (tgt_priv > own_priv && (col_risk || rng < 1800.0)) {
                raw_type = EncounterType::SPECIAL_PRIVILEGED;
                raw_own_role = ColregRole::GIVE_WAY;
                raw_tgt_role = ColregRole::STAND_ON;
                rules |= ColregRuleMask::R18_RESPONSIBILITIES | ColregRuleMask::R16_GIVE_WAY;
                if (waterway == WaterwayType::TSS) rules |= ColregRuleMask::R10_TSS;
            } else if (col_risk || rng < 2200.0) {
                // C. Power-driven Rules 14 & 15 in sight
                bool reciprocal_hdg = (hdg_diff_deg >= 162.0) || (cog_diff_deg >= 162.0);
                if (reciprocal_hdg && std::abs(brg_deg) <= cfg_.headon_doubt_deg && std::abs(aspect_deg) <= 22.5) {
                    raw_type = EncounterType::HEAD_ON;
                    raw_own_role = ColregRole::MUTUAL_STARBOARD;
                    raw_tgt_role = ColregRole::MUTUAL_STARBOARD;
                    rules |= ColregRuleMask::R14_HEAD_ON;
                    if (std::abs(brg_deg) > cfg_.headon_sector_deg) conf *= 0.82;  // Head-on doubt boundary
                } else if (brg_deg > cfg_.headon_sector_deg && brg_deg < cfg_.sternlight_sector_deg && closing_spd > 0.05) {
                    raw_type = EncounterType::CROSSING_GIVE_WAY;
                    raw_own_role = ColregRole::GIVE_WAY;
                    raw_tgt_role = ColregRole::STAND_ON;
                    rules |= ColregRuleMask::R15_CROSSING | ColregRuleMask::R16_GIVE_WAY;
                } else if (brg_deg < -cfg_.headon_sector_deg && brg_deg > -cfg_.sternlight_sector_deg && closing_spd > 0.05) {
                    raw_type = EncounterType::CROSSING_STAND_ON;
                    raw_own_role = ColregRole::STAND_ON;
                    raw_tgt_role = ColregRole::GIVE_WAY;
                    rules |= ColregRuleMask::R15_CROSSING | ColregRuleMask::R17_STAND_ON;
                } else if (cog_diff_deg <= 15.0 && std::abs(tgt.sog_mps - own_sog) < 1.0 && rng > 350.0) {
                    raw_type = EncounterType::PARALLEL_NAV;
                    raw_own_role = ColregRole::NONE;
                    raw_tgt_role = ColregRole::NONE;
                } else if (col_risk) {
                    raw_type = EncounterType::AMBIGUOUS_UNCERTAIN;
                    raw_own_role = ColregRole::UNCERTAIN_CONSERVATIVE;
                    raw_tgt_role = ColregRole::UNCERTAIN_CONSERVATIVE;
                    rules |= ColregRuleMask::R2_RESPONSIBILITY | ColregRuleMask::R8_ACTION_AVOID;
                    conf *= 0.68;
                }
            }
        }
    }

    // 4. Hysteretic encounter persistence (prevents minor sensor bearing flips from toggling obligations)
    if (rec.current_type == EncounterType::NONE || rec.latched_overtaking) {
        rec.current_type = raw_type;
        rec.candidate_type = raw_type;
        rec.candidate_dwell = 0;
    } else if (raw_type == rec.current_type) {
        rec.candidate_type = raw_type;
        rec.candidate_dwell = 0;
    } else {
        if (rec.candidate_type == raw_type) {
            ++rec.candidate_dwell;
        } else {
            rec.candidate_type = raw_type;
            rec.candidate_dwell = 1;
        }
        bool urgent_escalate = (raw_type == EncounterType::HEAD_ON || raw_type == EncounterType::OVERTAKING ||
                                raw_type == EncounterType::SPECIAL_PRIVILEGED ||
                                raw_type == EncounterType::RESTRICTED_VIS_RADAR);
        uint32_t need = urgent_escalate ? 2u : cfg_.switch_dwell_cycles;
        if (rec.candidate_dwell >= need) {
            if (rec.current_type != EncounterType::SAFE_MONITOR && raw_type != EncounterType::SAFE_MONITOR &&
                rec.current_type != EncounterType::DIVERGING && raw_type != EncounterType::DIVERGING) {
                ++encounter_oscillation_count_;
            }
            rec.current_type = raw_type;
            rec.candidate_dwell = 0;
        }
    }

    rec.own_role = raw_own_role;
    rec.tgt_role = raw_tgt_role;
    rec.rule_mask = rules;
    rec.confidence = clamp_val(conf, 0.25, 1.0);

    // 5. Persistent Encounter Phase & Rule 17 Multi-Stage Stand-On State Machine
    rk.intervention_permitted = 0;
    rk.intervention_required = 0;

    if (rec.phase == EncounterPhase::PAST_AND_CLEAR && closing_spd < 0.0) {
        // Keep PAST_AND_CLEAR until divergent track exits bubble
    } else if (!col_risk && rng > 1600.0) {
        rec.phase = (rng > 3000.0) ? EncounterPhase::DETECTED : EncounterPhase::MONITORING;
        rec.give_way_monitor_ticks = 0;
        rec.cpa_worsen_ticks = 0;
    } else if (rec.own_role == ColregRole::GIVE_WAY ||
               rec.own_role == ColregRole::MUTUAL_STARBOARD ||
               rec.own_role == ColregRole::RESTRICTED_PRECAUTION ||
               rec.own_role == ColregRole::UNCERTAIN_CONSERVATIVE) {
        rec.phase = col_risk ? EncounterPhase::GIVE_WAY_REQUIRED : EncounterPhase::ENCOUNTER_ESTABLISHED;
        if (eff_cpa <= cfg_.cpa_emergency_m && eff_tcpa <= cfg_.tcpa_emergency_s && closing_spd > 0.1) {
            rk.intervention_permitted = 1;
            rk.intervention_required = 1;
        }
    } else if (rec.own_role == ColregRole::STAND_ON) {
        // Track whether the give-way vessel is taking adequate action
        if (eff_cpa < rec.prev_cpa_m + 1.5 && eff_cpa <= cfg_.cpa_action_permitted_m && closing_spd > 0.1) {
            ++rec.give_way_monitor_ticks;
            if (eff_cpa < rec.prev_cpa_m - 0.5) ++rec.cpa_worsen_ticks;
        } else if (eff_cpa > rec.prev_cpa_m + 4.0) {
            rec.give_way_monitor_ticks = (rec.give_way_monitor_ticks > 2) ? (rec.give_way_monitor_ticks - 2) : 0;
        }

        if (eff_cpa <= cfg_.cpa_emergency_m && eff_tcpa <= cfg_.tcpa_emergency_s && closing_spd > 0.1) {
            rec.phase = EncounterPhase::EMERGENCY_ACTION_REQUIRED;
            rk.intervention_permitted = 1;
            rk.intervention_required = 1;
        } else if (rec.give_way_monitor_ticks >= cfg_.give_way_wait_cycles &&
                   eff_cpa <= cfg_.cpa_action_permitted_m &&
                   eff_tcpa <= cfg_.tcpa_action_permitted_s &&
                   closing_spd > 0.1) {
            rec.phase = EncounterPhase::STAND_ON_ACTION_PERMITTED;
            rk.intervention_permitted = 1;
        } else {
            rec.phase = col_risk ? EncounterPhase::STAND_ON_MONITORING : EncounterPhase::MONITORING;
        }
    } else if (rec.current_type == EncounterType::AMBIGUOUS_UNCERTAIN) {
        rec.phase = EncounterPhase::INDETERMINATE;
    } else {
        rec.phase = col_risk ? EncounterPhase::MONITORING : EncounterPhase::PASSING;
    }

    rec.prev_cpa_m = eff_cpa;
    rec.prev_bearing_rel_rad = brg_rel_rad;
    rec.prev_tgt_cog_rad = tgt.cog_rad;
    rec.prev_tgt_sog_mps = tgt.sog_mps;
    rec.prev_sim_time_s = sim_time_s;

    rk.encounter = rec.current_type;
    rk.own_role = rec.own_role;
    rk.tgt_role = rec.tgt_role;
    rk.phase = rec.phase;
    rk.colreg_rule_mask = rec.rule_mask;
    rk.classification_confidence = rec.confidence;
    rk.latched_overtaking = rec.latched_overtaking ? 1 : 0;

    // 6. Generate deterministic, auditable C++ explanation strings (NO LLM / NO speculation)
    const char* sector = (std::abs(brg_deg) < 22.5) ? "ahead"
                       : (brg_deg >= 112.5) ? "aft starboard quarter"
                       : (brg_deg <= -112.5) ? "aft port quarter"
                       : (brg_deg > 0.0 ? "starboard bow/beam" : "port bow/beam");

    if (visibility == VisibilityRegime::RESTRICTED_VISIBILITY) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Rule 19 restricted visibility (radar-only, not in sight). Target %.0f deg rel (%s), closing %.1f m/s, CPA %.0f m. Avoid port turn fwd of beam or turn toward aft vessel.",
            brg_deg, sector, closing_spd, eff_cpa
        );
    } else if (rec.current_type == EncounterType::BEING_OVERTAKEN) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Target on %s (%.0f deg rel, >22.5 deg abaft beam) closing %.1f m/s. Overtaking latched (%s) until past and clear (Rules 13, 17).",
            sector, brg_deg, closing_spd, phase_name(rec.phase)
        );
    } else if (rec.current_type == EncounterType::OVERTAKING) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Own ship approaching >22.5 deg abaft target's beam (aspect %.0f deg, closing %.1f m/s). Own ship must keep clear even past abeam until finally clear (Rule 13).",
            aspect_deg, closing_spd
        );
    } else if (rec.current_type == EncounterType::HEAD_ON) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Reciprocal headings (dHdg %.0f deg, dCOG %.0f deg, rel brg %.0f deg). Both vessels alter starboard to pass port-to-port (Rule 14).",
            hdg_diff_deg, cog_diff_deg, brg_deg
        );
    } else if (rec.current_type == EncounterType::CROSSING_GIVE_WAY) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Crossing target on starboard (%+.0f deg rel, %s) closing %.1f m/s. Own ship give-way: keep clear and avoid crossing ahead (Rules 15, 16).",
            brg_deg, sector, closing_spd
        );
    } else if (rec.current_type == EncounterType::CROSSING_STAND_ON) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Crossing target on port (%+.0f deg rel). Own ship Stand-on (%s); Rule 17(c) prohibits port turn against port vessel.",
            brg_deg, phase_name(rec.phase)
        );
    } else if (rec.current_type == EncounterType::SPECIAL_PRIVILEGED) {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Target reports special status (%s) with priority over power-driven underway under Rule 18; own ship keeps clear.",
            nav_status_short(tgt.nav_status)
        );
    } else {
        std::snprintf(
            rk.reason_text, sizeof(rk.reason_text),
            "Status %s: brg %+.0f deg, closing %.1f m/s, CPA %.0f m in %.0f s. Maintain lookout & monitoring (Rules 5, 7).",
            encounter_name(rec.current_type), brg_deg, closing_spd, eff_cpa, eff_tcpa
        );
    }

    if (ais_conflict) {
        std::snprintf(
            rk.limitations_text, sizeof(rk.limitations_text),
            "AIS uncertainty: reported status %s conflicts with SOG=%.1f m/s or AIS missing; geometric kinematics prioritized.",
            nav_status_short(tgt.nav_status), tgt.sog_mps
        );
    } else if (tgt.pos_std_m > 10.0) {
        std::snprintf(
            rk.limitations_text, sizeof(rk.limitations_text),
            "Elevated track uncertainty (sigma=%.1f m); default mode remains advisory route-following.",
            tgt.pos_std_m
        );
    } else {
        std::snprintf(
            rk.limitations_text, sizeof(rk.limitations_text),
            "Advisory C++ rule assessment; assumes reported AIS status (%s) valid. Not COLREG certified.",
            nav_status_short(tgt.nav_status)
        );
    }
}

ExperimentalManoeuvrePlanner::ExperimentalManoeuvrePlanner()
    : strategic_(std::make_unique<StrategicNavigator>()) {}

void ExperimentalManoeuvrePlanner::reset() {
    if (strategic_) strategic_->reset();
}

CandidateManoeuvrePlan ExperimentalManoeuvrePlanner::evaluate_plan(
    double sim_time_s,
    uint64_t tick_seq,
    uint64_t mono_ns,
    uint32_t reset_epoch,
    bool experimental_enabled,
    VisibilityRegime visibility,
    WaterwayType waterway,
    const State6& own_state,
    const RouteProgress& route,
    const TrafficVesselTelemetry* targets,
    const VesselPredictionResult* tgt_preds,
    const TargetCollisionRisk* risks,
    size_t count,
    SearchProfile profile_override,
    bool swarm_active,
    const WorldPolygonZone* hazard_zones,
    size_t hazard_zone_count,
    const VoyagePlan* voyage_plan
) {
    if (!strategic_) strategic_ = std::make_unique<StrategicNavigator>();
    return strategic_->evaluate(
        sim_time_s, tick_seq, mono_ns, reset_epoch, experimental_enabled,
        visibility, waterway, own_state, route, targets, tgt_preds, risks, count,
        profile_override, swarm_active, hazard_zones, hazard_zone_count, voyage_plan
    );
}

}  // namespace nereus_rt
