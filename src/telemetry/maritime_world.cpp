#include "nereus_rt/telemetry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace nereus_rt {
namespace {

inline uint64_t hash_str_u64(const std::string& s) {
    uint64_t h = 14695981039346656037ULL;
    for (unsigned char c : s) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return h;
}

inline uint64_t splitmix64_step(uint64_t& s) {
    uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

struct ArchetypeSpec {
    VesselArchetype archetype;
    VesselClass default_class;
    VesselNavStatus default_status;
    double loa_min;
    double loa_max;
    double beam_ratio;
    double draught_ratio;
    double spd_min;
    double spd_max;
    double rcs;
    double sway_damp_mult;
    double turn_agility;
};

constexpr ArchetypeSpec kArchetypes[14] = {
    {VesselArchetype::CONTAINER_SHIP,   VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE, 195.0, 310.0, 0.14, 0.042, 6.2,  8.8, 2.1, 1.0, 0.80},
    {VesselArchetype::TANKER,           VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE, 165.0, 260.0, 0.16, 0.048, 4.9,  6.8, 1.9, 1.1, 0.72},
    {VesselArchetype::BULK_CARRIER,     VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE, 150.0, 225.0, 0.16, 0.045, 4.8,  6.5, 1.8, 1.0, 0.76},
    {VesselArchetype::ROPAX_FERRY,      VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE, 125.0, 195.0, 0.15, 0.036, 6.8,  9.4, 1.7, 1.0, 1.05},
    {VesselArchetype::GENERAL_CARGO,    VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE,  82.0, 132.0, 0.16, 0.040, 4.6,  6.7, 1.2, 1.0, 1.00},
    {VesselArchetype::COASTAL_COASTER,  VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE,  55.0,  88.0, 0.17, 0.040, 4.2,  6.1, 1.0, 1.0, 1.15},
    {VesselArchetype::OFFSHORE_SUPPLY,  VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE,  60.0,  86.0, 0.21, 0.048, 4.5,  6.8, 1.1, 1.0, 1.20},
    {VesselArchetype::HIGH_SPEED_CRAFT, VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE,  26.0,  46.0, 0.22, 0.035, 9.2, 13.0, 0.85, 1.2, 1.45},
    {VesselArchetype::TUG_TOW,          VesselClass::RAM,          VesselNavStatus::RESTRICTED_MANOEUVRABILITY, 28.0, 46.0, 0.28, 0.065, 2.8, 4.8, 0.9, 1.2, 0.95},
    {VesselArchetype::FISHING_TRAWLER,  VesselClass::FISHING,      VesselNavStatus::ENGAGED_IN_FISHING,    22.0,  44.0, 0.24, 0.055, 2.0,  4.0, 0.78, 1.1, 1.25},
    {VesselArchetype::SAILING_YACHT,    VesselClass::SAILING,      VesselNavStatus::UNDERWAY_SAILING,       12.0,  24.0, 0.26, 0.060, 2.4,  4.6, 0.55, 1.2, 1.35},
    {VesselArchetype::PILOT_BOAT,       VesselClass::PILOT,        VesselNavStatus::UNDERWAY_USING_ENGINE,  16.0,  25.0, 0.27, 0.045, 7.2, 10.5, 0.70, 1.1, 1.50},
    {VesselArchetype::PATROL_SAR,       VesselClass::POWER_DRIVEN, VesselNavStatus::UNDERWAY_USING_ENGINE,  34.0,  62.0, 0.18, 0.042, 6.2, 10.2, 0.95, 1.1, 1.38},
    {VesselArchetype::WORKBOAT,         VesselClass::RAM,          VesselNavStatus::RESTRICTED_MANOEUVRABILITY, 18.0, 34.0, 0.27, 0.055, 2.5, 5.2, 0.72, 1.1, 1.20}
};

// Note: VesselClass::WORKBOAT maps to RAM/POWER_DRIVEN inside existing COLREG privilege ranking safely; let's check existing enum values cleanly below!
const char* kVesselPrefixes[14] = {
    "MV ", "MT ", "MV ", "MS ", "MV ", "MV ", "PSV ", "HSC ", "TUG ", "FV ", "SY ", "PLT ", "SAR ", "WB "
};

const char* kVesselNames[32] = {
    "NORDIC CROWN", "SKAGERRAK", "KATTEGAT", "GOTHIA", "BOREAS", "VEGA STAR",
    "STENA AURORA", "FJORD LINK", "ALBATROSS", "HAVBRIS", "VIKING BAY", "DANNEBROG",
    "SVEA SPIRIT", "ORION WAVE", "NORSEMEN", "SCANIA PEAK", "POLAR MIST", "MERIDIAN",
    "TITANIA", "FJORD FALCON", "MALMO TRADER", "AALBORG SUN", "DRAGOR", "TRITON",
    "NORTH SEA", "SEAFORTH", "CARMEN", "LUNDGREN", "KRONBORG", "NORDKAPP",
    "BALTIC REEFER", "ARGO VENTURE"
};

MMGVesselParams scale_mmg_for_hull(const ArchetypeSpec& sp, double loa, double beam) {
    MMGVesselParams mp = MMGVesselParams::coastal_cargo_default();
    double l0 = mp.loa_m;
    double b0 = mp.beam_m;
    double t0 = mp.draught_m;
    double draught = std::max(1.4, loa * sp.draught_ratio);
    double vol_scale = (loa / l0) * (beam / b0) * (draught / t0);
    double len_ratio = loa / l0;

    mp.loa_m = loa;
    mp.lpp_m = loa * 0.96;
    mp.beam_m = beam;
    mp.draught_m = draught;
    mp.mass_kg *= vol_scale;
    mp.mx_kg *= vol_scale;
    mp.my_kg *= vol_scale;
    mp.izz_kgm2 *= vol_scale * len_ratio * len_ratio;
    mp.jzz_kgm2 *= vol_scale * len_ratio * len_ratio;
    mp.xg_m *= len_ratio;
    mp.dp_m = clamp_val(t0 * 0.50 * (draught / t0), 0.75, 8.5);
    mp.rudder_xr_m = -0.49 * mp.lpp_m;
    mp.rudder_area_m2 *= (loa / l0) * (draught / t0) * sp.turn_agility;
    return mp;
}

double target_equilibrium_rps_helper(const MMGVesselParams& mp, double u_des) {
    if (u_des < 0.15) return 0.0;
    double num = 0.5 * mp.rho * mp.lpp_m * mp.draught_m * mp.X_0 * u_des * u_des;
    double t_req = num / std::max(0.25, 1.0 - mp.t_p);
    double den = mp.rho * std::max(0.12, mp.kt_0) * std::pow(mp.dp_m, 4);
    double rps = std::sqrt(std::max(0.0, t_req) / std::max(1.0, den));
    return clamp_val(rps, 0.35, 16.0);
}

CorridorSegment make_corridor(
    uint32_t id,
    const char* lbl,
    double e0,
    double n0,
    double e1,
    double n1,
    double width_m,
    double speed_mps,
    uint8_t bidir = 1
) {
    CorridorSegment c;
    c.id = id;
    std::snprintf(c.label, sizeof(c.label), "%s", lbl);
    c.e0 = e0;
    c.n0 = n0;
    c.e1 = e1;
    c.n1 = n1;
    c.half_width_m = width_m;
    c.speed_mps = speed_mps;
    c.bidirectional = bidir;
    return c;
}

WorldPolygonZone make_organic_polygon(
    uint32_t id,
    HazardZoneType type,
    const char* lbl,
    double ce,
    double cn,
    double base_r,
    double stretch_e,
    double stretch_n,
    double rot_rad,
    RngStream& rng
) {
    WorldPolygonZone z;
    z.id = id;
    z.type = type;
    std::snprintf(z.label, sizeof(z.label), "%s", lbl);
    z.center_e = ce;
    z.center_n = cn;
    uint32_t n_pts = 9;
    z.vert_count = n_pts;
    double max_r = 0.0;
    double cr = std::cos(rot_rad), sr = std::sin(rot_rad);
    for (uint32_t k = 0; k < n_pts; ++k) {
        double a = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(n_pts);
        double lobe = 1.0 + 0.24 * std::sin(2.0 * a + rng.uniform(-0.4, 0.4))
                          + 0.16 * std::cos(3.0 * a + rng.uniform(-0.3, 0.3));
        double lx = base_r * lobe * stretch_e * std::sin(a) + rng.uniform(-0.08, 0.08) * base_r;
        double ly = base_r * lobe * stretch_n * std::cos(a) + rng.uniform(-0.08, 0.08) * base_r;
        double rx = lx * cr + ly * sr;
        double ry = -lx * sr + ly * cr;
        z.vert_e[k] = ce + rx;
        z.vert_n[k] = cn + ry;
        max_r = std::max(max_r, std::hypot(rx, ry));
    }
    z.bounding_radius_m = max_r;
    return z;
}

bool point_in_poly(const WorldPolygonZone& z, double e, double n) {
    if (std::hypot(e - z.center_e, n - z.center_n) > z.bounding_radius_m) return false;
    bool inside = false;
    uint32_t nv = z.vert_count;
    for (uint32_t i = 0, j = nv - 1; i < nv; j = i++) {
        double ei = z.vert_e[i], ni = z.vert_n[i];
        double ej = z.vert_e[j], nj = z.vert_n[j];
        if (((ni > n) != (nj > n)) &&
            (e < (ej - ei) * (n - ni) / ((nj - ni) + 1e-12) + ei)) {
            inside = !inside;
        }
    }
    return inside;
}

VesselArchetype choose_weighted_archetype(EnvironmentPreset p, RngStream& rng) {
    double u = rng.uniform(0.0, 1.0);
    switch (p) {
        case EnvironmentPreset::OPEN_SEA:
            if (u < 0.24) return VesselArchetype::CONTAINER_SHIP;
            if (u < 0.44) return VesselArchetype::TANKER;
            if (u < 0.62) return VesselArchetype::BULK_CARRIER;
            if (u < 0.78) return VesselArchetype::GENERAL_CARGO;
            if (u < 0.88) return VesselArchetype::ROPAX_FERRY;
            if (u < 0.94) return VesselArchetype::OFFSHORE_SUPPLY;
            return VesselArchetype::SAILING_YACHT;
        case EnvironmentPreset::SHIPPING_CORRIDORS:
            if (u < 0.28) return VesselArchetype::CONTAINER_SHIP;
            if (u < 0.46) return VesselArchetype::TANKER;
            if (u < 0.62) return VesselArchetype::BULK_CARRIER;
            if (u < 0.76) return VesselArchetype::ROPAX_FERRY;
            if (u < 0.88) return VesselArchetype::GENERAL_CARGO;
            if (u < 0.94) return VesselArchetype::HIGH_SPEED_CRAFT;
            return VesselArchetype::PILOT_BOAT;
        case EnvironmentPreset::FISHING_GROUNDS:
            if (u < 0.56) return VesselArchetype::FISHING_TRAWLER;
            if (u < 0.70) return VesselArchetype::COASTAL_COASTER;
            if (u < 0.80) return VesselArchetype::WORKBOAT;
            if (u < 0.88) return VesselArchetype::SAILING_YACHT;
            if (u < 0.95) return VesselArchetype::GENERAL_CARGO;
            return VesselArchetype::PATROL_SAR;
        case EnvironmentPreset::ANCHORAGE:
            if (u < 0.22) return VesselArchetype::BULK_CARRIER;
            if (u < 0.40) return VesselArchetype::TANKER;
            if (u < 0.56) return VesselArchetype::GENERAL_CARGO;
            if (u < 0.70) return VesselArchetype::COASTAL_COASTER;
            if (u < 0.82) return VesselArchetype::TUG_TOW;
            if (u < 0.92) return VesselArchetype::PILOT_BOAT;
            return VesselArchetype::WORKBOAT;
        case EnvironmentPreset::RESTRICTED_WATERS:
            if (u < 0.20) return VesselArchetype::COASTAL_COASTER;
            if (u < 0.36) return VesselArchetype::GENERAL_CARGO;
            if (u < 0.50) return VesselArchetype::ROPAX_FERRY;
            if (u < 0.64) return VesselArchetype::TUG_TOW;
            if (u < 0.76) return VesselArchetype::PILOT_BOAT;
            if (u < 0.88) return VesselArchetype::WORKBOAT;
            return VesselArchetype::TANKER;
        case EnvironmentPreset::COASTAL_WATERS:
            if (u < 0.18) return VesselArchetype::COASTAL_COASTER;
            if (u < 0.34) return VesselArchetype::GENERAL_CARGO;
            if (u < 0.48) return VesselArchetype::FISHING_TRAWLER;
            if (u < 0.60) return VesselArchetype::SAILING_YACHT;
            if (u < 0.72) return VesselArchetype::ROPAX_FERRY;
            if (u < 0.84) return VesselArchetype::HIGH_SPEED_CRAFT;
            if (u < 0.93) return VesselArchetype::OFFSHORE_SUPPLY;
            return VesselArchetype::PATROL_SAR;
        case EnvironmentPreset::PORT_APPROACH:
        case EnvironmentPreset::MIXED_MARITIME:
        default: {
            int idx = static_cast<int>(rng.uniform(0.0, 14.0)) % 14;
            return static_cast<VesselArchetype>(idx);
        }
    }
}

VesselClass colreg_class_for(VesselArchetype arch, VesselNavStatus st) {
    if (st == VesselNavStatus::NOT_UNDER_COMMAND || st == VesselNavStatus::AGROUND) return VesselClass::NUC;
    if (st == VesselNavStatus::RESTRICTED_MANOEUVRABILITY) return VesselClass::RAM;
    if (st == VesselNavStatus::CONSTRAINED_BY_DRAUGHT) return VesselClass::CBD;
    if (st == VesselNavStatus::ENGAGED_IN_FISHING) return VesselClass::FISHING;
    if (st == VesselNavStatus::UNDERWAY_SAILING) return VesselClass::SAILING;
    if (arch == VesselArchetype::PILOT_BOAT) return VesselClass::PILOT;
    return VesselClass::POWER_DRIVEN;
}

struct SpatialEntry {
    uint64_t cell_key;
    uint32_t idx;
};

inline uint64_t pack_cell(double e, double n, double cell_size) {
    int64_t gx = static_cast<int64_t>(std::floor(e / cell_size));
    int64_t gy = static_cast<int64_t>(std::floor(n / cell_size));
    return (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(gy));
}

}  // namespace

uint64_t RngStream::next_u64() {
    return splitmix64_step(state);
}

double target_equilibrium_rps(const MMGVesselParams& mp, double u_des) {
    return target_equilibrium_rps_helper(mp, u_des);
}

double RngStream::uniform(double lo, double hi) {
    uint64_t x = next_u64();
    double u = static_cast<double>(x >> 11) * (1.0 / 9007199254740992.0);
    return lo + (hi - lo) * u;
}

double RngStream::normal(double stddev) {
    double u1 = std::max(1e-12, uniform(0.0, 1.0));
    double u2 = uniform(0.0, 1.0);
    return stddev * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
}

EnvironmentPreset MaritimeScenarioGenerator::parse_environment_preset(const std::string& name) {
    if (name == "open_sea" || name == "straight_cruise") return EnvironmentPreset::OPEN_SEA;
    if (name == "coastal_waters" || name == "heavy_weather") return EnvironmentPreset::COASTAL_WATERS;
    if (name == "shipping_corridors" || name == "tss_corridor" || name == "tss_fairway" ||
        name == "crossing_lanes" || name == "crossing_swarm") {
        return EnvironmentPreset::SHIPPING_CORRIDORS;
    }
    if (name == "fishing_grounds") return EnvironmentPreset::FISHING_GROUNDS;
    if (name == "anchorage") return EnvironmentPreset::ANCHORAGE;
    if (name == "restricted_waters" || name == "narrow_channel") return EnvironmentPreset::RESTRICTED_WATERS;
    if (name == "mixed_maritime" || name == "stress_density_128") return EnvironmentPreset::MIXED_MARITIME;
    return EnvironmentPreset::PORT_APPROACH;
}

const char* MaritimeScenarioGenerator::environment_preset_name(EnvironmentPreset p) {
    switch (p) {
        case EnvironmentPreset::OPEN_SEA: return "open_sea";
        case EnvironmentPreset::COASTAL_WATERS: return "coastal_waters";
        case EnvironmentPreset::PORT_APPROACH: return "port_approach";
        case EnvironmentPreset::SHIPPING_CORRIDORS: return "shipping_corridors";
        case EnvironmentPreset::FISHING_GROUNDS: return "fishing_grounds";
        case EnvironmentPreset::ANCHORAGE: return "anchorage";
        case EnvironmentPreset::MIXED_MARITIME: return "mixed_maritime";
        case EnvironmentPreset::RESTRICTED_WATERS: return "restricted_waters";
    }
    return "port_approach";
}

const char* MaritimeScenarioGenerator::archetype_name(VesselArchetype a) {
    switch (a) {
        case VesselArchetype::CONTAINER_SHIP: return "CONTAINER_SHIP";
        case VesselArchetype::TANKER: return "TANKER";
        case VesselArchetype::BULK_CARRIER: return "BULK_CARRIER";
        case VesselArchetype::ROPAX_FERRY: return "ROPAX_FERRY";
        case VesselArchetype::GENERAL_CARGO: return "GENERAL_CARGO";
        case VesselArchetype::COASTAL_COASTER: return "COASTAL_COASTER";
        case VesselArchetype::OFFSHORE_SUPPLY: return "OFFSHORE_SUPPLY";
        case VesselArchetype::HIGH_SPEED_CRAFT: return "HIGH_SPEED_CRAFT";
        case VesselArchetype::TUG_TOW: return "TUG_TOW";
        case VesselArchetype::FISHING_TRAWLER: return "FISHING_TRAWLER";
        case VesselArchetype::SAILING_YACHT: return "SAILING_YACHT";
        case VesselArchetype::PILOT_BOAT: return "PILOT_BOAT";
        case VesselArchetype::PATROL_SAR: return "PATROL_SAR";
        case VesselArchetype::WORKBOAT: return "WORKBOAT";
    }
    return "GENERAL_CARGO";
}

const char* MaritimeScenarioGenerator::policy_name(TargetBehaviorPolicy p) {
    switch (p) {
        case TargetBehaviorPolicy::STEADY_TRANSIT: return "STEADY_TRANSIT";
        case TargetBehaviorPolicy::CAUTIOUS_COLREG: return "CAUTIOUS_COLREG";
        case TargetBehaviorPolicy::STANDARD_COLREG: return "STANDARD_COLREG";
        case TargetBehaviorPolicy::LATE_MANOEUVRING: return "LATE_MANOEUVRING";
        case TargetBehaviorPolicy::NON_COOPERATIVE: return "NON_COOPERATIVE";
        case TargetBehaviorPolicy::BLUNDER_WRONG_WAY: return "BLUNDER_WRONG_WAY";
        case TargetBehaviorPolicy::FISHING_ERRATIC: return "FISHING_ERRATIC";
        case TargetBehaviorPolicy::ANCHORED_DRIFTING: return "ANCHORED_DRIFTING";
        case TargetBehaviorPolicy::HIGH_SPEED_CROSSING: return "HIGH_SPEED_CROSSING";
        case TargetBehaviorPolicy::CONVOY_FOLLOWER: return "CONVOY_FOLLOWER";
        case TargetBehaviorPolicy::ADVERSARIAL_SWARM: return "ADVERSARIAL_SWARM";
    }
    return "STEADY_TRANSIT";
}

namespace {
void generate_world_features_impl(
    EnvironmentPreset env_preset,
    RngStream& rng_world,
    std::vector<CorridorSegment>& corridors,
    std::vector<WorldPolygonZone>& zones
) {
    corridors.clear();
    zones.clear();

    double rot = rng_world.uniform(-0.32, 0.32);
    auto rot_pt = [rot](double e, double n) -> Vec2 {
        double c = std::cos(rot), s = std::sin(rot);
        return {e * c + n * s, -e * s + n * c};
    };

    if (env_preset == EnvironmentPreset::OPEN_SEA) {
        auto p0 = rot_pt(-3800.0, 2600.0), p1 = rot_pt(4200.0, 3200.0);
        auto p2 = rot_pt(1900.0, -2500.0), p3 = rot_pt(-2200.0, 5600.0);
        corridors.push_back(make_corridor(1, "ATLANTIC_XING", p0[0], p0[1], p1[0], p1[1], 750.0, 7.2, 1));
        corridors.push_back(make_corridor(2, "DEEP_ROUTE_NW", p2[0], p2[1], p3[0], p3[1], 850.0, 6.8, 1));
    } else if (env_preset == EnvironmentPreset::SHIPPING_CORRIDORS) {
        auto a0 = rot_pt(-4600.0, 1450.0), a1 = rot_pt(4600.0, 2250.0);
        auto b0 = rot_pt(-4200.0, 3600.0), b1 = rot_pt(4600.0, 2950.0);
        auto c0 = rot_pt(650.0, -2200.0), c1 = rot_pt(900.0, 6500.0);
        corridors.push_back(make_corridor(1, "TSS_MAIN_EB", a0[0], a0[1], a1[0], a1[1], 520.0, 7.4, 1));
        corridors.push_back(make_corridor(2, "TSS_CROSS_LANE", b0[0], b0[1], b1[0], b1[1], 480.0, 6.9, 1));
        corridors.push_back(make_corridor(3, "NORTHBOUND_TRUNK", c0[0], c0[1], c1[0], c1[1], 440.0, 6.4, 1));
    } else if (env_preset == EnvironmentPreset::FISHING_GROUNDS) {
        auto m0 = rot_pt(-4200.0, 4400.0), m1 = rot_pt(4400.0, 5100.0);
        corridors.push_back(make_corridor(1, "OFFSHORE_STEAM", m0[0], m0[1], m1[0], m1[1], 650.0, 6.4, 1));
        zones.push_back(make_organic_polygon(1, HazardZoneType::FISHING_ZONE, "Kattegat_Bank",
            rng_world.uniform(-950.0, -350.0), rng_world.uniform(1550.0, 2400.0), 920.0, 1.35, 0.85, rot + 0.4, rng_world));
        zones.push_back(make_organic_polygon(2, HazardZoneType::FISHING_ZONE, "North_Shoal_Grounds",
            rng_world.uniform(650.0, 1450.0), rng_world.uniform(2300.0, 3400.0), 1050.0, 0.90, 1.30, rot - 0.5, rng_world));
        zones.push_back(make_organic_polygon(3, HazardZoneType::FISHING_ZONE, "Pelagic_Shelf_W",
            rng_world.uniform(-1900.0, -1100.0), rng_world.uniform(3100.0, 4300.0), 880.0, 1.25, 0.95, rot + 0.2, rng_world));
    } else if (env_preset == EnvironmentPreset::ANCHORAGE) {
        auto f0 = rot_pt(-3600.0, 1100.0), f1 = rot_pt(4200.0, 1650.0);
        corridors.push_back(make_corridor(1, "HARBOR_APPROACH", f0[0], f0[1], f1[0], f1[1], 460.0, 5.2, 1));
        zones.push_back(make_organic_polygon(1, HazardZoneType::ANCHORAGE_BASIN, "Anchorage_West",
            -980.0 + rng_world.uniform(-180.0, 180.0), 1850.0 + rng_world.uniform(-180.0, 180.0),
            880.0, 1.25, 0.85, 0.35, rng_world));
        zones.push_back(make_organic_polygon(2, HazardZoneType::ANCHORAGE_BASIN, "Anchorage_East",
            1080.0 + rng_world.uniform(-180.0, 180.0), 2750.0 + rng_world.uniform(-180.0, 180.0),
            920.0, 1.15, 0.92, -0.45, rng_world));
        zones.push_back(make_organic_polygon(3, HazardZoneType::ANCHORAGE_BASIN, "Outer_Waiting",
            -420.0 + rng_world.uniform(-180.0, 180.0), 4050.0 + rng_world.uniform(-180.0, 180.0),
            780.0, 1.05, 1.15, 0.65, rng_world));
    } else if (env_preset == EnvironmentPreset::RESTRICTED_WATERS) {
        corridors.push_back(make_corridor(1, "NARROWS_SOUTH", 45.0, -1600.0, 160.0, 2600.0, 280.0, 5.4, 1));
        corridors.push_back(make_corridor(2, "NARROWS_NORTH", 160.0, 2600.0, 90.0, 6800.0, 310.0, 5.6, 1));
        zones.push_back(make_organic_polygon(1, HazardZoneType::COAST_SHOAL, "West_Skerry_Bank",
            -960.0, 1550.0, 620.0, 0.72, 1.45, 0.12, rng_world));
        zones.push_back(make_organic_polygon(2, HazardZoneType::COAST_SHOAL, "East_Headland_Shoal",
            1040.0, 2500.0, 640.0, 0.78, 1.40, -0.18, rng_world));
    } else if (env_preset == EnvironmentPreset::COASTAL_WATERS) {
        auto c0 = rot_pt(-3200.0, 900.0), c1 = rot_pt(3800.0, 2600.0);
        auto d0 = rot_pt(2400.0, -1200.0), d1 = rot_pt(-1900.0, 5200.0);
        corridors.push_back(make_corridor(1, "INSHORE_LANE", c0[0], c0[1], c1[0], c1[1], 560.0, 5.8, 1));
        corridors.push_back(make_corridor(2, "COASTAL_TRUNK", d0[0], d0[1], d1[0], d1[1], 620.0, 6.2, 1));
        zones.push_back(make_organic_polygon(1, HazardZoneType::COAST_SHOAL, "Outer_Skerries",
            -1650.0, 1900.0, 740.0, 1.2, 0.8, 0.5, rng_world));
        zones.push_back(make_organic_polygon(2, HazardZoneType::FISHING_ZONE, "Coastal_Nets",
            1450.0, 2400.0, 780.0, 1.1, 1.1, -0.3, rng_world));
    } else {
        // PORT_APPROACH or MIXED_MARITIME: converging harbor approaches + coastal feeder + trawler/anchorage margin
        auto f0 = rot_pt(-3800.0, 1250.0), f1 = rot_pt(4200.0, 1950.0);
        auto g0 = rot_pt(520.0, -1800.0), g1 = rot_pt(280.0, 5900.0);
        auto h0 = rot_pt(-2800.0, 3900.0), h1 = rot_pt(3400.0, 2700.0);
        corridors.push_back(make_corridor(1, "PORT_FERRY_XING", f0[0], f0[1], f1[0], f1[1], 490.0, 6.1, 1));
        corridors.push_back(make_corridor(2, "APPROACH_FAIRWAY", g0[0], g0[1], g1[0], g1[1], 420.0, 5.8, 1));
        corridors.push_back(make_corridor(3, "OUTER_FEEDER", h0[0], h0[1], h1[0], h1[1], 620.0, 6.6, 1));
        zones.push_back(make_organic_polygon(1, HazardZoneType::FISHING_ZONE, "Outer_Bank_E",
            1650.0, 2850.0, 760.0, 1.25, 0.85, -0.4, rng_world));
        zones.push_back(make_organic_polygon(2, HazardZoneType::ANCHORAGE_BASIN, "Roadstead_W",
            -1450.0, 2100.0, 720.0, 1.15, 0.90, 0.3, rng_world));
    }
}
}  // namespace

void MaritimeScenarioGenerator::describe_world_features(
    const std::string& preset_or_scenario,
    uint64_t seed,
    std::vector<CorridorSegment>& out_corridors,
    std::vector<WorldPolygonZone>& out_zones
) {
    EnvironmentPreset ep = parse_environment_preset(preset_or_scenario);
    uint64_t s_use = (seed != 0ULL) ? seed : 20261215ULL;
    uint64_t world_mix = s_use ^ (static_cast<uint64_t>(ep) * 0x9E3779B97F4A7C15ULL);
    RngStream rng;
    rng.seed(world_mix ^ 0xA0761D6478BD642FULL);
    generate_world_features_impl(ep, rng, out_corridors, out_zones);
}

void MaritimeScenarioGenerator::build_world_features() {
    generate_world_features_impl(env_preset_, rng_world_, corridors_, zones_);
}

void MaritimeScenarioGenerator::spawn_landmarks() {
    const char racons[16] = {'M','D','N','K','P','Q','G','Z','A','B','C','R','T','W','X','Y'};
    landmark_count_ = 12;
    for (uint32_t i = 0; i < landmark_count_; ++i) {
        StationaryLandmark lm;
        lm.id = i + 1;
        double side = (i % 2 == 0) ? -1.0 : 1.0;
        double along_n = 480.0 + static_cast<double>(i) * 560.0 + rng_world_.uniform(-90.0, 90.0);
        double offset_e = side * rng_world_.uniform(540.0, 1280.0);
        if (i < zones_.size() * 2 && zones_[i / 2].type == HazardZoneType::COAST_SHOAL) {
            const auto& z = zones_[i / 2];
            offset_e = z.center_e + side * 0.45 * z.bounding_radius_m;
            along_n = z.center_n + rng_world_.uniform(-250.0, 250.0);
        }
        std::snprintf(lm.label, sizeof(lm.label), "RACON_%02u", i + 1);
        lm.east_m = offset_e;
        lm.north_m = along_n;
        lm.height_m = 16.0 + 2.5 * static_cast<double>(i % 6);
        lm.rcs = 0.88;
        lm.racon_code = racons[i];
        landmarks_[i] = lm;
    }
}

bool MaritimeScenarioGenerator::is_spawn_clear(double e, double n, double loa_m) const {
    double own_clearance = std::max(340.0, 2.8 * own_vp_.lbp + loa_m);
    if (std::hypot(e - own_truth_[0], n - own_truth_[1]) < own_clearance) return false;
    for (const auto& z : zones_) {
        if (z.type == HazardZoneType::COAST_SHOAL && point_in_poly(z, e, n)) return false;
    }
    double min_inter = std::max(210.0, 1.4 * loa_m);
    for (const auto& other : traffic_) {
        if (!other.active) continue;
        if (std::hypot(e - other.state[0], n - other.state[1]) < min_inter) return false;
    }
    return true;
}

SimTrafficActor MaritimeScenarioGenerator::build_procedural_actor(
    uint32_t id,
    bool on_horizon_rim,
    double obs_radius_m,
    bool force_swarm
) {
    VesselArchetype arch = choose_weighted_archetype(env_preset_, rng_world_);
    const ArchetypeSpec& sp = kArchetypes[static_cast<int>(arch)];

    SimTrafficActor act;
    act.vessel_id = id;
    act.active = 1;
    act.archetype = arch;
    act.loa_m = rng_world_.uniform(sp.loa_min, sp.loa_max);
    act.beam_m = act.loa_m * sp.beam_ratio * rng_world_.uniform(0.92, 1.08);
    act.rcs_factor = sp.rcs;
    act.mmg = scale_mmg_for_hull(sp, act.loa_m, act.beam_m);
    act.desired_speed_mps = rng_world_.uniform(sp.spd_min, sp.spd_max);
    act.max_speed_mps = sp.spd_max * 1.15;
    act.has_ais = (rng_world_.uniform(0.0, 1.0) > 0.04) ? 1 : 0;

    // Separate structural class from operational COLREG nav_status
    VesselNavStatus nav_st = sp.default_status;
    if (arch == VesselArchetype::FISHING_TRAWLER && rng_world_.uniform(0.0, 1.0) < 0.25) {
        nav_st = VesselNavStatus::UNDERWAY_USING_ENGINE;  // Steaming home with gear stowed
    } else if (arch == VesselArchetype::SAILING_YACHT && rng_world_.uniform(0.0, 1.0) < 0.28) {
        nav_st = VesselNavStatus::UNDERWAY_USING_ENGINE;  // Motoring
    } else if ((arch == VesselArchetype::CONTAINER_SHIP || arch == VesselArchetype::TANKER) &&
               env_preset_ == EnvironmentPreset::RESTRICTED_WATERS && rng_world_.uniform(0.0, 1.0) < 0.35) {
        nav_st = VesselNavStatus::CONSTRAINED_BY_DRAUGHT;
    } else if (rng_world_.uniform(0.0, 1.0) < 0.02) {
        nav_st = VesselNavStatus::NOT_UNDER_COMMAND;  // Rare distressed / drifting vessel
        act.desired_speed_mps = rng_world_.uniform(0.3, 1.2);
    }

    // Determine behavior policy
    TargetBehaviorPolicy pol = TargetBehaviorPolicy::STANDARD_COLREG;
    double pu = rng_world_.uniform(0.0, 1.0);
    if (force_swarm) {
        pol = TargetBehaviorPolicy::ADVERSARIAL_SWARM;
        act.is_swarm = 1;
        nav_st = VesselNavStatus::UNDERWAY_USING_ENGINE;
    } else if (nav_st == VesselNavStatus::ENGAGED_IN_FISHING) {
        pol = TargetBehaviorPolicy::FISHING_ERRATIC;
    } else if (arch == VesselArchetype::HIGH_SPEED_CRAFT || arch == VesselArchetype::PILOT_BOAT) {
        pol = (pu < 0.55) ? TargetBehaviorPolicy::HIGH_SPEED_CROSSING : TargetBehaviorPolicy::STANDARD_COLREG;
    } else if (env_preset_ == EnvironmentPreset::ANCHORAGE && pu < 0.52 && !zones_.empty()) {
        pol = TargetBehaviorPolicy::ANCHORED_DRIFTING;
        nav_st = VesselNavStatus::AT_ANCHOR;
        act.desired_speed_mps = 0.0;
    } else if (pu < 0.18) {
        pol = TargetBehaviorPolicy::CAUTIOUS_COLREG;
    } else if (pu < 0.48) {
        pol = TargetBehaviorPolicy::STANDARD_COLREG;
    } else if (pu < 0.72) {
        pol = TargetBehaviorPolicy::STEADY_TRANSIT;
    } else if (pu < 0.85) {
        pol = TargetBehaviorPolicy::NON_COOPERATIVE;
    } else if (pu < 0.94) {
        pol = TargetBehaviorPolicy::LATE_MANOEUVRING;
    } else if (pu < 0.98) {
        pol = TargetBehaviorPolicy::CONVOY_FOLLOWER;
    } else {
        pol = TargetBehaviorPolicy::BLUNDER_WRONG_WAY;
    }

    // Rare realistic AIS discrepancy (e.g., moored/anchor status left switched on while underway)
    if (act.desired_speed_mps > 3.5 && rng_world_.uniform(0.0, 1.0) < 0.025) {
        act.ais_status_discrepancy = 1;
        nav_st = VesselNavStatus::AT_ANCHOR;
    }

    act.nav_status = nav_st;
    act.vessel_class = colreg_class_for(arch, nav_st);
    act.behavior_policy = pol;

    const char* pfx = kVesselPrefixes[static_cast<int>(arch)];
    const char* nm_base = kVesselNames[id % 32];
    std::snprintf(act.name, sizeof(act.name), "%s%.12s_%u", pfx, nm_base, id);

    // Choose initial world position & authentic heading
    double e = own_truth_[0], n = own_truth_[1], hdg = 0.0;
    bool placed = false;

    for (int attempt = 0; attempt < 18 && !placed; ++attempt) {
        if (pol == TargetBehaviorPolicy::ANCHORED_DRIFTING && !zones_.empty()) {
            for (const auto& z : zones_) {
                if (z.type == HazardZoneType::ANCHORAGE_BASIN) {
                    double a = rng_world_.uniform(0.0, 2.0 * kPi);
                    double r = z.bounding_radius_m * std::sqrt(rng_world_.uniform(0.05, 0.75));
                    e = z.center_e + r * std::sin(a);
                    n = z.center_n + r * std::cos(a);
                    hdg = wrap_pi(std::atan2(-wind_en_[0], -wind_en_[1]) + rng_world_.uniform(-0.25, 0.25));
                    act.anchor_e = e;
                    act.anchor_n = n;
                    act.zone_idx = static_cast<int32_t>(z.id);
                    break;
                }
            }
        } else if (pol == TargetBehaviorPolicy::FISHING_ERRATIC && !zones_.empty() && !on_horizon_rim) {
            for (const auto& z : zones_) {
                if (z.type == HazardZoneType::FISHING_ZONE) {
                    double a = rng_world_.uniform(0.0, 2.0 * kPi);
                    double r = z.bounding_radius_m * std::sqrt(rng_world_.uniform(0.08, 0.85));
                    e = z.center_e + r * std::sin(a);
                    n = z.center_n + r * std::cos(a);
                    hdg = rng_world_.uniform(-kPi, kPi);
                    act.zone_idx = static_cast<int32_t>(z.id);
                    break;
                }
            }
        } else if (!corridors_.empty() && rng_world_.uniform(0.0, 1.0) < (on_horizon_rim ? 0.58 : 0.65)) {
            uint32_t ci = static_cast<uint32_t>(rng_world_.uniform(0.0, static_cast<double>(corridors_.size()))) % corridors_.size();
            const auto& corr = corridors_[ci];
            act.corridor_idx = static_cast<int32_t>(ci);
            double de_c = corr.e1 - corr.e0;
            double dn_c = corr.n1 - corr.n0;
            double len_c = std::max(100.0, std::hypot(de_c, dn_c));
            double c_dir = std::atan2(de_c, dn_c);
            bool reverse = corr.bidirectional && (rng_world_.uniform(0.0, 1.0) < 0.5);
            double lane_sign = reverse ? -1.0 : 1.0;
            double s_frac = on_horizon_rim
                ? (reverse ? rng_world_.uniform(0.75, 1.15) : rng_world_.uniform(-0.15, 0.25))
                : rng_world_.uniform(0.02, 0.98);
            // Offset corridor to surround moving own ship as it transits far ahead
            double world_shift_n = std::floor(own_truth_[1] / 6000.0) * 6000.0;
            double lat = rng_world_.uniform(0.15, 0.92) * corr.half_width_m * lane_sign;
            double ux = de_c / len_c, uy = dn_c / len_c;
            double rx = uy, ry = -ux;  // starboard normal of corridor
            e = corr.e0 + de_c * s_frac + rx * lat;
            n = corr.n0 + world_shift_n + dn_c * s_frac + ry * lat;
            hdg = wrap_pi((reverse ? (c_dir + kPi) : c_dir) + rng_world_.uniform(-0.07, 0.07));
            if (act.desired_speed_mps < corr.speed_mps * 0.85 && arch <= VesselArchetype::ROPAX_FERRY) {
                act.desired_speed_mps = corr.speed_mps * rng_world_.uniform(0.90, 1.12);
            }
        } else {
            double r_lo = on_horizon_rim ? (0.76 * obs_radius_m) : 780.0;
            double r_hi = on_horizon_rim ? (1.03 * obs_radius_m) : obs_radius_m;
            double u_r = rng_world_.uniform(0.0, 1.0);
            double r = r_lo + (r_hi - r_lo) * (on_horizon_rim ? u_r : std::sqrt(u_r));
            double brg = on_horizon_rim
                ? wrap_pi(own_truth_[2] + rng_world_.uniform(-1.95, 1.95))
                : rng_world_.uniform(-kPi, kPi);
            e = own_truth_[0] + r * std::sin(brg);
            n = own_truth_[1] + r * std::cos(brg);
            if (on_horizon_rim) {
                // Incoming vessels enter toward the broad sea sector (non-radial jittered angle)
                hdg = wrap_pi(brg + kPi + rng_world_.uniform(-0.85, 0.85));
            } else {
                hdg = rng_world_.uniform(-kPi, kPi);
            }
        }

        if (is_spawn_clear(e, n, act.loa_m)) placed = true;
    }

    if (!placed) {
        double brg = rng_world_.uniform(-kPi, kPi);
        double r = std::max(obs_radius_m * 0.88, 3200.0);
        e = own_truth_[0] + r * std::sin(brg);
        n = own_truth_[1] + r * std::cos(brg);
        hdg = wrap_pi(brg + kPi + rng_world_.uniform(-0.65, 0.65));
    }

    act.state = {e, n, hdg, act.desired_speed_mps, 0.0, 0.0};
    act.nominal_heading_rad = hdg;
    act.target_heading_rad = hdg;
    act.rps_cmd = target_equilibrium_rps(act.mmg, act.desired_speed_mps);
    act.wobble_phase_rad = rng_world_.uniform(0.0, 2.0 * kPi);
    act.turn_freq_rad_s = (pol == TargetBehaviorPolicy::FISHING_ERRATIC) ? rng_world_.uniform(0.025, 0.055) : 0.0;
    act.turn_amplitude_rad = (pol == TargetBehaviorPolicy::FISHING_ERRATIC) ? rng_world_.uniform(0.35, 0.85) : 0.0;
    act.spawn_time_s = sim_time_s_;
    return act;
}

void MaritimeScenarioGenerator::apply_swarm_assignments(uint8_t enabled, uint8_t ratio_pct) {
    swarm_enabled_ = enabled;
    swarm_ratio_pct_ = ratio_pct;
    swarm_active_count_ = 0;
    size_t n = traffic_.size();
    if (n == 0) return;
    size_t target_swarm = (enabled && ratio_pct > 0)
        ? static_cast<size_t>(std::lround(static_cast<double>(n) * clamp_val(static_cast<double>(ratio_pct), 0.0, 100.0) / 100.0))
        : 0U;
    for (size_t i = 0; i < n; ++i) {
        bool want = (i < target_swarm);
        if (want && !traffic_[i].is_swarm) {
            traffic_[i].is_swarm = 1;
            traffic_[i].behavior_policy = TargetBehaviorPolicy::ADVERSARIAL_SWARM;
            traffic_[i].nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
            traffic_[i].vessel_class = colreg_class_for(traffic_[i].archetype, traffic_[i].nav_status);
            traffic_[i].desired_speed_mps = std::max(traffic_[i].desired_speed_mps, 6.2);
        } else if (!want && traffic_[i].is_swarm) {
            traffic_[i].is_swarm = 0;
            traffic_[i].behavior_policy = TargetBehaviorPolicy::STANDARD_COLREG;
        }
        if (traffic_[i].is_swarm) ++swarm_active_count_;
    }
}

void MaritimeScenarioGenerator::spawn_traffic(uint32_t target_count, bool reset_existing) {
    uint32_t n = std::max<uint32_t>(1U, std::min<uint32_t>(target_count, 10000U));
    desired_target_count_ = n;
    double obs_r = 6800.0 + std::min(20000.0, 260.0 * std::sqrt(static_cast<double>(n)));

    if (reset_existing) {
        traffic_.clear();
        traffic_.reserve(n);
        next_vessel_id_ = 1;
        spawn_events_total_ = 0;
        despawn_events_total_ = 0;
    }

    while (traffic_.size() > n) {
        traffic_.pop_back();
    }

    while (traffic_.size() < n) {
        uint32_t vid = next_vessel_id_++;
        bool want_swarm = false;
        if (swarm_enabled_ && swarm_ratio_pct_ > 0) {
            uint32_t cur_idx = static_cast<uint32_t>(traffic_.size());
            want_swarm = ((cur_idx * 100U + 50U) / n) < swarm_ratio_pct_;
        }
        SimTrafficActor act = build_procedural_actor(vid, false, obs_r, want_swarm);
        traffic_.push_back(std::move(act));
        ++spawn_events_total_;
    }

#ifdef NEREUS_RT_ECO_TEST_TRAFFIC
    // Controlled low-risk performance fixture, available only in validation builds.
    const char* clear_fixture = std::getenv("NEREUS_RT_TEST_ECO_CLEAR_TRAFFIC");
    if (reset_existing && env_preset_ == EnvironmentPreset::OPEN_SEA && n <= 6 &&
        clear_fixture && std::strcmp(clear_fixture, "1") == 0) {
        for (size_t i = 0; i < traffic_.size(); ++i) {
            auto& target = traffic_[i];
            target.state = {3600.0 + 300.0 * i, 700.0 + 230.0 * i, 0.0, 6.0, 0.0, 0.0};
            target.nominal_heading_rad = target.target_heading_rad = 0.0;
            target.desired_speed_mps = 6.0;
            target.rps_cmd = target_equilibrium_rps(target.mmg, 6.0);
            target.behavior_policy = TargetBehaviorPolicy::STEADY_TRANSIT;
            target.vessel_class = VesselClass::POWER_DRIVEN;
            target.nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
            target.has_ais = 1;
            target.ais_status_discrepancy = 0;
            target.is_swarm = 0;
            target.corridor_idx = -1;
            target.zone_idx = -1;
            target.turn_amplitude_rad = 0.0;
            target.manoeuvre_at_s = 1e9;
        }
        return;
    }
#endif

    // Ensure non-trivial realistic tactical baseline encounters exist for small scenarios (N<=24) at t=0
    if (reset_existing && traffic_.size() >= 2 && env_preset_ != EnvironmentPreset::ANCHORAGE) {
        // Vessel 0: Distant incoming crossing or head-on ship (~1.5-2.0 km) converging organically around 35-95s
        auto& v0 = traffic_[0];
        v0.archetype = VesselArchetype::GENERAL_CARGO;
        v0.nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
        v0.vessel_class = VesselClass::POWER_DRIVEN;
        if (v0.behavior_policy == TargetBehaviorPolicy::ANCHORED_DRIFTING) {
            v0.behavior_policy = TargetBehaviorPolicy::NON_COOPERATIVE;
        }
        v0.loa_m = 104.0;
        v0.beam_m = 17.5;
        v0.mmg = scale_mmg_for_hull(kArchetypes[4], v0.loa_m, v0.beam_m);
        double spd0 = 5.8 + rng_world_.uniform(-0.3, 0.4);
        v0.desired_speed_mps = spd0;
        v0.rps_cmd = target_equilibrium_rps(v0.mmg, spd0);
        if (env_preset_ == EnvironmentPreset::OPEN_SEA || env_preset_ == EnvironmentPreset::RESTRICTED_WATERS) {
            // Head-on inbound vessel arriving from ~1.55 km North-North-East
            double e0 = own_truth_[0] + 68.0 + rng_world_.uniform(-25.0, 25.0);
            double n0 = own_truth_[1] + 1550.0 + rng_world_.uniform(-120.0, 120.0);
            double h0 = wrap_pi(kPi + rng_world_.uniform(-0.04, 0.04));
            v0.state = {e0, n0, h0, spd0, 0.0, 0.0};
            v0.nominal_heading_rad = h0;
            v0.target_heading_rad = h0;
        } else {
            // Starboard crossing vessel converging around t ~ 55-80s
            double tc = 65.0;
            auto vo = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);
            double meet_e = own_truth_[0] + vo[0] * tc + rng_world_.uniform(-25.0, 25.0);
            double meet_n = own_truth_[1] + vo[1] * tc + 60.0 + rng_world_.uniform(-35.0, 35.0);
            double c_hdg = wrap_pi(-1.35 + rng_world_.uniform(-0.18, 0.18));
            double e0 = meet_e - std::sin(c_hdg) * spd0 * tc;
            double n0 = meet_n - std::cos(c_hdg) * spd0 * tc;
            v0.state = {e0, n0, c_hdg, spd0, 0.0, 0.0};
            v0.nominal_heading_rad = c_hdg;
            v0.target_heading_rad = c_hdg;
        }

        // Vessel 1: Port crossing / second corridor ship (~1.2-1.8 km) for multi-ship COLREG diversity
        auto& v1 = traffic_[1];
        if (!v1.is_swarm && traffic_.size() >= 3) {
            v1.archetype = VesselArchetype::ROPAX_FERRY;
            v1.nav_status = VesselNavStatus::UNDERWAY_USING_ENGINE;
            v1.vessel_class = VesselClass::POWER_DRIVEN;
            v1.behavior_policy = TargetBehaviorPolicy::STANDARD_COLREG;
            v1.loa_m = 148.0;
            v1.beam_m = 23.0;
            v1.mmg = scale_mmg_for_hull(kArchetypes[3], v1.loa_m, v1.beam_m);
            v1.desired_speed_mps = 6.6;
            v1.rps_cmd = target_equilibrium_rps(v1.mmg, 6.6);
            double tc1 = 98.0;
            auto vo = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);
            double meet_e = own_truth_[0] + vo[0] * tc1;
            double meet_n = own_truth_[1] + vo[1] * tc1 + 180.0;
            double c_hdg = wrap_pi(1.42 + rng_world_.uniform(-0.14, 0.14));
            v1.state = {
                meet_e - std::sin(c_hdg) * 6.6 * tc1,
                meet_n - std::cos(c_hdg) * 6.6 * tc1,
                c_hdg, 6.6, 0.0, 0.0
            };
            v1.nominal_heading_rad = c_hdg;
            v1.target_heading_rad = c_hdg;
        }
    }

    apply_swarm_assignments(swarm_enabled_, swarm_ratio_pct_);
}

void MaritimeScenarioGenerator::step_target_interactions() {
    if ((sim_time_s_ - last_interact_s_) < 0.50 || traffic_.size() < 2) return;
    last_interact_s_ = sim_time_s_;

    constexpr double kCellM = 700.0;
    constexpr double kBubbleSq = 10200.0 * 10200.0;
    const size_t n = traffic_.size();
    spatial_buf_.clear();
    if (spatial_buf_.capacity() < std::min<size_t>(n, 2048)) spatial_buf_.reserve(std::min<size_t>(n, 2048));
    for (size_t i = 0; i < n; ++i) {
        if (!traffic_[i].active) continue;
        double de_o = traffic_[i].state[0] - own_truth_[0];
        double dn_o = traffic_[i].state[1] - own_truth_[1];
        if (de_o * de_o + dn_o * dn_o > kBubbleSq) continue;
        spatial_buf_.push_back({pack_cell(traffic_[i].state[0], traffic_[i].state[1], kCellM), static_cast<uint32_t>(i)});
    }
    std::sort(spatial_buf_.begin(), spatial_buf_.end(), [](const SpatialScratchEntry& a, const SpatialScratchEntry& b) {
        return a.cell_key < b.cell_key;
    });

    auto find_cell_range = [&](uint64_t key) {
        auto it_lo = std::lower_bound(spatial_buf_.begin(), spatial_buf_.end(), key, [](const SpatialScratchEntry& a, uint64_t k) {
            return a.cell_key < k;
        });
        auto it_hi = std::upper_bound(it_lo, spatial_buf_.end(), key, [](uint64_t k, const SpatialScratchEntry& b) {
            return k < b.cell_key;
        });
        return std::pair{it_lo, it_hi};
    };

    for (const auto& ent : spatial_buf_) {
        size_t i = ent.idx;
        auto& act = traffic_[i];
        if (!act.active || act.is_swarm) continue;
        if (act.behavior_policy == TargetBehaviorPolicy::ANCHORED_DRIFTING ||
            act.behavior_policy == TargetBehaviorPolicy::NON_COOPERATIVE ||
            act.behavior_policy == TargetBehaviorPolicy::BLUNDER_WRONG_WAY ||
            act.nav_status == VesselNavStatus::NOT_UNDER_COMMAND) {
            continue;
        }
        double de_o = act.state[0] - own_truth_[0];
        double dn_o = act.state[1] - own_truth_[1];
        if ((de_o * de_o + dn_o * dn_o) > 9500.0 * 9500.0) continue;

        auto vi = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
        int64_t gx = static_cast<int64_t>(std::floor(act.state[0] / kCellM));
        int64_t gy = static_cast<int64_t>(std::floor(act.state[1] / kCellM));

        double best_threat_score = 1e9;
        double best_avoid_rad = 0.0;
        double best_spd_scale = 1.0;

        for (int64_t dx_c = -1; dx_c <= 1; ++dx_c) {
            for (int64_t dy_c = -1; dy_c <= 1; ++dy_c) {
                uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(gx + dx_c)) << 32) |
                               static_cast<uint64_t>(static_cast<uint32_t>(gy + dy_c));
                auto [it0, it1] = find_cell_range(key);
                for (auto it = it0; it != it1; ++it) {
                    uint32_t j = it->idx;
                    if (j == i) continue;
                    const auto& other = traffic_[j];
                    double de = other.state[0] - act.state[0];
                    double dn = other.state[1] - act.state[1];
                    double rng = std::hypot(de, dn);
                    if (rng > 680.0) continue;

                    auto vj = body_to_earth_vel({other.state[3], other.state[4]}, other.state[2]);
                    double rve = vj[0] - vi[0], rvn = vj[1] - vi[1];
                    double rv2 = rve * rve + rvn * rvn;
                    double tcpa = (rv2 > 0.05) ? clamp_val(-(de * rve + dn * rvn) / rv2, 0.0, 80.0) : 0.0;
                    double cpa = std::hypot(de + rve * tcpa, dn + rvn * tcpa);
                    double rel_brg = wrap_pi(std::atan2(de, dn) - act.state[2]);
                    double safe_r = 160.0 + 0.65 * (act.loa_m + other.loa_m);

                    if (act.behavior_policy == TargetBehaviorPolicy::CONVOY_FOLLOWER &&
                        std::abs(rel_brg) < 0.45 &&
                        std::abs(wrap_pi(other.state[2] - act.state[2])) < 0.35 &&
                        rng < 460.0 && other.desired_speed_mps < act.desired_speed_mps) {
                        best_spd_scale = std::min(best_spd_scale, clamp_val(other.desired_speed_mps / std::max(0.5, act.desired_speed_mps), 0.55, 1.0));
                    }

                    if (cpa < safe_r && rng < 620.0 && std::abs(rel_brg) < 1.85) {
                        bool give_way_other = (rel_brg > -0.18 && rel_brg < 1.85) ||
                                              (other.nav_status == VesselNavStatus::AT_ANCHOR) ||
                                              (other.nav_status == VesselNavStatus::ENGAGED_IN_FISHING);
                        if (give_way_other && cpa < best_threat_score) {
                            best_threat_score = cpa;
                            best_avoid_rad = 0.42;  // Rule 14/15 starboard keep-clear nudge
                            if (rng < safe_r * 0.95) best_spd_scale = 0.72;
                        }
                    }
                }
            }
        }

        if (best_threat_score < 1e8) {
            act.avoid_offset_rad = best_avoid_rad;
            act.avoid_speed_scale = best_spd_scale;
            act.avoid_hold_until_s = sim_time_s_ + 10.0;
        } else if (sim_time_s_ > act.avoid_hold_until_s) {
            act.avoid_offset_rad = 0.0;
            act.avoid_speed_scale = 1.0;
        }
    }
}

void MaritimeScenarioGenerator::step_encounter_director(bool enabled) {
    if (!enabled || (sim_time_s_ - last_director_s_) < 12.0 || traffic_.empty()) return;
    last_director_s_ = sim_time_s_;
    if (swarm_enabled_ && swarm_ratio_pct_ >= 50) return;

    auto vo = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);
    bool active_threat_present = false;
    int far_candidate_idx = -1;
    double best_far_dist = -1.0;

    for (size_t i = 0; i < traffic_.size(); ++i) {
        const auto& a = traffic_[i];
        if (!a.active || a.is_swarm) continue;
        double de = a.state[0] - own_truth_[0];
        double dn = a.state[1] - own_truth_[1];
        double rng = std::hypot(de, dn);
        auto vt = body_to_earth_vel({a.state[3], a.state[4]}, a.state[2]);
        double rvx = vt[0] - vo[0], rvy = vt[1] - vo[1];
        double rv2 = rvx * rvx + rvy * rvy;
        double tcpa = (rv2 > 0.04) ? clamp_val(-(de * rvx + dn * rvy) / rv2, 0.0, 320.0) : 0.0;
        double cpa = std::hypot(de + rvx * tcpa, dn + rvy * tcpa);
        if (rng < 3600.0 && cpa < 520.0 && tcpa > 12.0 && tcpa < 260.0) {
            active_threat_present = true;
            break;
        }
        double rel_brg = std::abs(wrap_pi(std::atan2(de, dn) - own_truth_[2]));
        if (rng > 3400.0 && rel_brg > 1.35 && rng > best_far_dist &&
            a.behavior_policy != TargetBehaviorPolicy::ANCHORED_DRIFTING) {
            best_far_dist = rng;
            far_candidate_idx = static_cast<int>(i);
        }
    }

    if (active_threat_present || far_candidate_idx < 0) return;

    // Retask a distant behind-beam actor to enter on a realistic far-horizon converging approach (>2.5 km ahead)
    SimTrafficActor& tgt = traffic_[static_cast<size_t>(far_candidate_idx)];
    double own_cog = (std::hypot(vo[0], vo[1]) > 0.3) ? std::atan2(vo[0], vo[1]) : own_truth_[2];
    double own_sog = std::max(3.5, std::hypot(vo[0], vo[1]));
    uint32_t pat = next_director_pattern_++ % 4U;

    double tc = rng_director_.uniform(210.0, 290.0);
    double meet_e = own_truth_[0] + std::sin(own_cog) * own_sog * tc;
    double meet_n = own_truth_[1] + std::cos(own_cog) * own_sog * tc;
    double tgt_spd = rng_director_.uniform(5.0, 7.2);
    double tgt_hdg = own_cog;
    TargetBehaviorPolicy pol = TargetBehaviorPolicy::STANDARD_COLREG;
    VesselNavStatus nav_st = VesselNavStatus::UNDERWAY_USING_ENGINE;
    VesselArchetype arch = VesselArchetype::GENERAL_CARGO;

    if (pat == 0) {
        // Head-on merchant ship arriving ~3.2 km ahead
        tgt_hdg = wrap_pi(own_cog + kPi + rng_director_.uniform(-0.05, 0.05));
        arch = VesselArchetype::CONTAINER_SHIP;
        pol = (rng_director_.uniform(0.0, 1.0) < 0.5) ? TargetBehaviorPolicy::STANDARD_COLREG : TargetBehaviorPolicy::NON_COOPERATIVE;
    } else if (pat == 1) {
        // Starboard crossing feeder (own ship give-way)
        tgt_hdg = wrap_pi(own_cog - 1.35 + rng_director_.uniform(-0.18, 0.18));
        arch = VesselArchetype::ROPAX_FERRY;
        pol = TargetBehaviorPolicy::STEADY_TRANSIT;
    } else if (pat == 2) {
        // Port crossing coaster (own ship stand-on test)
        tgt_hdg = wrap_pi(own_cog + 1.38 + rng_director_.uniform(-0.18, 0.18));
        arch = VesselArchetype::COASTAL_COASTER;
        pol = (rng_director_.uniform(0.0, 1.0) < 0.4) ? TargetBehaviorPolicy::LATE_MANOEUVRING : TargetBehaviorPolicy::STANDARD_COLREG;
    } else {
        // Ahead slow trawler (overtaking + Rule 18)
        tgt_hdg = wrap_pi(own_cog + rng_director_.uniform(-0.12, 0.12));
        tgt_spd = 2.6;
        arch = VesselArchetype::FISHING_TRAWLER;
        nav_st = VesselNavStatus::ENGAGED_IN_FISHING;
        pol = TargetBehaviorPolicy::FISHING_ERRATIC;
        meet_e = own_truth_[0] + std::sin(own_cog) * (own_sog * tc * 0.55 + 950.0);
        meet_n = own_truth_[1] + std::cos(own_cog) * (own_sog * tc * 0.55 + 950.0);
    }

    double e0 = meet_e - std::sin(tgt_hdg) * tgt_spd * tc;
    double n0 = meet_n - std::cos(tgt_hdg) * tgt_spd * tc;
    if (std::hypot(e0 - own_truth_[0], n0 - own_truth_[1]) < 2200.0) return;

    const ArchetypeSpec& sp = kArchetypes[static_cast<int>(arch)];
    tgt.vessel_id = next_vessel_id_++;
    tgt.archetype = arch;
    tgt.nav_status = nav_st;
    tgt.vessel_class = colreg_class_for(arch, nav_st);
    tgt.behavior_policy = pol;
    tgt.loa_m = rng_director_.uniform(sp.loa_min, sp.loa_max);
    tgt.beam_m = tgt.loa_m * sp.beam_ratio;
    tgt.mmg = scale_mmg_for_hull(sp, tgt.loa_m, tgt.beam_m);
    tgt.desired_speed_mps = tgt_spd;
    tgt.rps_cmd = target_equilibrium_rps(tgt.mmg, tgt_spd);
    tgt.state = {e0, n0, tgt_hdg, tgt_spd, 0.0, 0.0};
    tgt.nominal_heading_rad = tgt_hdg;
    tgt.target_heading_rad = tgt_hdg;
    tgt.is_director_vessel = 1;
    tgt.give_way_responsive = false;
    std::snprintf(tgt.name, sizeof(tgt.name), "%sDIR_%u", kVesselPrefixes[static_cast<int>(arch)], tgt.vessel_id);
    ++director_encounters_total_;
}

void MaritimeScenarioGenerator::maintain_rolling_horizon(const FaultControlState& faults) {
    if (traffic_.empty()) return;
    double n_d = static_cast<double>(traffic_.size());
    double obs_r = 6800.0 + std::min(20000.0, 260.0 * std::sqrt(n_d));
    double despawn_r = obs_r * 1.28 + 1400.0;
    double despawn_r_sq = despawn_r * despawn_r;
    auto vo = body_to_earth_vel({own_truth_[3], own_truth_[4]}, own_truth_[2]);

    for (size_t i = 0; i < traffic_.size(); ++i) {
        auto& act = traffic_[i];
        double de = act.state[0] - own_truth_[0];
        double dn = act.state[1] - own_truth_[1];
        double r2 = de * de + dn * dn;
        if (r2 <= despawn_r_sq) continue;

        double rng = std::sqrt(r2);
        auto vt = body_to_earth_vel({act.state[3], act.state[4]}, act.state[2]);
        double radial_out = (de * (vt[0] - vo[0]) + dn * (vt[1] - vo[1])) / std::max(1.0, rng);
        if (radial_out < -0.25 && rng < despawn_r + 1200.0) continue;

        bool was_swarm = (act.is_swarm != 0) && faults.swarm_enabled && faults.swarm_ratio_pct > 0;
        uint32_t new_id = next_vessel_id_++;
        act = build_procedural_actor(new_id, true, obs_r, was_swarm);
        ++despawn_events_total_;
        ++spawn_events_total_;
    }
}

void MaritimeScenarioGenerator::extend_route_if_needed() {
    auto& plan = route_planner_.mutable_plan();
    if (!plan.active || plan.waypoint_count < 2) return;
    if (latest_progress_.total_remaining_m > 750.0) return;
    if (plan.active_leg_idx + 2 < plan.waypoint_count) return;

    const Waypoint& prev = plan.waypoints[plan.waypoint_count - 2];
    const Waypoint& tail = plan.waypoints[plan.waypoint_count - 1];
    double leg_hdg = std::atan2(tail.east_m - prev.east_m, tail.north_m - prev.north_m);
    double turn = rng_world_.uniform(-0.35, 0.35);
    double next_hdg = clamp_val(leg_hdg + turn, -0.65, 0.65);  // Gentle north-trending coastal progression
    double seg_len = rng_world_.uniform(1600.0, 2400.0);

    Waypoint nw = tail;
    nw.east_m = tail.east_m + seg_len * std::sin(next_hdg);
    nw.north_m = tail.north_m + seg_len * std::cos(next_hdg);
    std::snprintf(nw.label, sizeof(nw.label), "LEG_%llu", static_cast<unsigned long long>(tick_seq_ / 100ULL + plan.waypoint_count));

    if (plan.waypoint_count >= static_cast<uint32_t>(kMaxWaypoints)) {
        for (uint32_t i = 0; i + 1 < plan.waypoint_count; ++i) {
            plan.waypoints[i] = plan.waypoints[i + 1];
        }
        plan.waypoints[plan.waypoint_count - 1] = nw;
        if (plan.active_leg_idx > 0) --plan.active_leg_idx;
    } else {
        plan.waypoints[plan.waypoint_count++] = nw;
    }
    for (uint32_t i = 0; i < plan.waypoint_count; ++i) plan.waypoints[i].id = i + 1;
    ++plan.version;

    // Advance behind-stern RACON landmarks ahead onto the new leg so radar-only DR stays operational on 8h voyages
    double rear_limit = own_truth_[1] - 2800.0;
    for (uint32_t i = 0; i < landmark_count_; ++i) {
        if (landmarks_[i].north_m < rear_limit) {
            double side = (i % 2 == 0) ? -1.0 : 1.0;
            landmarks_[i].east_m = nw.east_m + side * rng_world_.uniform(550.0, 1200.0);
            landmarks_[i].north_m = nw.north_m + rng_world_.uniform(-450.0, 650.0);
        }
    }
}

}  // namespace nereus_rt
