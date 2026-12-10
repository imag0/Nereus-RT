#pragma once

#include <cstdint>

namespace nereus_rt::training {
#pragma pack(push, 1)
struct N3DatasetHeader {
    char magic[8];          // "N3DS0001"
    uint32_t version;       // 1
    uint32_t record_bytes;  // sizeof(N3SampleRecord)
    uint64_t num_records;   // total records in file
    uint64_t base_seed;
};

struct N3SampleRecord {
    // Partition & Leakage Tracking Metadata (64 B)
    int32_t partition_id;      // 0=train, 1=val, 2=cal, 3=test, 4=ood_test
    int32_t episode_id;
    int32_t vessel_id;
    uint64_t scenario_seed;
    int32_t maneuver_id;       // 0..10
    int32_t polarity;          // -1, 0, +1
    int32_t gnss_outage_flag;  // 0/1
    int32_t wind_valid;        // 0/1
    float t0_s;
    float hist_len_s;
    float mass_scale;
    float damp_scale;
    float prop_scale;
    float wind_speed_mps;
    float cur_speed_mps;
    float is_nominal_vessel;   // 1.0 if exact default_open_patrol, else 0.0
    float m_scale_u;
    float m_scale_v;
    float m_scale_r;
    float is_calm_nominal;

    // Causal Inputs matching NeuralInputWindow bit-for-bit
    float x0[6];               // EKF estimate at t0
    float x0_truth[6];         // True vessel state at t0
    float d0[3];               // DO-EKF disturbance [d_u, d_v, d_r]
    float ctrl0[4];            // Executed controls [delta, rps, az_l, az_r]
    float wind_en[2];          // Reported wind (0 if wind_valid==0)
    float backtest_err;
    float ar0_abs;
    float ood_feats[12];
    float ms_fast[10 * 8];
    float ms_maneuver[30 * 8];
    float ms_momentum[30 * 8];
    float ms_persistent[60 * 8];
    float ms_avail[4];
    float nu_kin[300 * 3];
    float hist_seq[120 * 13];
    float vel_acc[6];          // ve0_fd, vn0_fd, ve0_acc, vn0_acc, ax0, ay0

    // Future Labels (Relative position to x0[0..1] for sub-mm float32 precision)
    float gt_rel_traj[120 * 6];  // [gt_E - x0[0], gt_N - x0[1], gt_psi, gt_u, gt_v, gt_r]
    float gt_ctrl[120 * 4];      // [delta, rps, az_l, az_r] at t0+1..t0+120
    float gt_event[5];           // [onset_flag, t_onset_s, mag_rad, dur_frac, dir_cls(0/1/2)]

    // Precomputed C++20 Baselines (Relative position to x0[0..1])
    float base_cv[120 * 6];
    float base_ctrv[120 * 6];
    float base_cacc[120 * 6];
    float base_t3_causal[120 * 6];
    float base_t3_cond[120 * 6];
    float base_open_b3[120 * 6];
};
#pragma pack(pop)
static_assert(sizeof(N3DatasetHeader) == 32);
static_assert(sizeof(N3SampleRecord) == 36364);
}
