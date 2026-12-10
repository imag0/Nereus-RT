#include "nereus_rt/prediction.hpp"
#include "../tools/training/n3_record.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>

namespace {
using namespace nereus_rt;
using namespace nereus_rt::training;
constexpr std::array horizons{15, 30, 60, 120};
constexpr const char* names[] = {"CV", "CTRV", "Physics", "Open", "GRIFFITH"};

NeuralInputWindow causal_window(const N3SampleRecord& record) {
    NeuralInputWindow win;
    std::copy_n(record.x0, 6, win.x0.begin());
    std::copy_n(record.d0, 3, win.d0.begin());
    std::copy_n(record.ctrl0, 4, win.ctrl0.begin());
    std::copy_n(record.wind_en, 2, win.wind_en.begin());
    win.wind_valid = record.wind_valid;
    win.backtest_err = record.backtest_err;
    win.ar0_abs = record.ar0_abs;
    std::copy_n(record.ood_feats, 12, win.ood_feats.begin());
    std::copy_n(record.ms_fast, win.ms_fast.size(), win.ms_fast.begin());
    std::copy_n(record.ms_maneuver, win.ms_maneuver.size(), win.ms_maneuver.begin());
    std::copy_n(record.ms_momentum, win.ms_momentum.size(), win.ms_momentum.begin());
    std::copy_n(record.ms_persistent, win.ms_persistent.size(), win.ms_persistent.begin());
    std::copy_n(record.ms_avail, 4, win.ms_avail.begin());
    win.nu_kin_steps = 300;
    std::copy_n(record.nu_kin, win.nu_kin.size(), win.nu_kin.begin());
    std::copy_n(record.hist_seq, win.hist_seq.size(), win.hist_seq.begin());
    std::copy_n(record.hist_seq + 119 * 13, 13, win.hist_seq_last64.begin());
    win.ve0_fd = record.vel_acc[0];
    win.vn0_fd = record.vel_acc[1];
    win.ve0_acc = record.vel_acc[2];
    win.vn0_acc = record.vel_acc[3];
    win.ax0 = record.vel_acc[4];
    win.ay0 = record.vel_acc[5];
    return win;
}

void evaluate(std::ostream& out, const N3SampleRecord& r, const TrajectoryPredictor& loaded,
              const TrajectoryPredictor& open) {
    const auto win = causal_window(r);
    EstimatedVesselState state;
    state.initialized = 1;
    std::copy(win.x0.begin(), win.x0.end(), state.state9.begin());
    const auto start = std::chrono::steady_clock::now();
    const auto result = loaded.predict_ownship(state, win, PredictionTier::TIER4_HYBRID_PH_V3, true);
    const auto end = std::chrono::steady_clock::now();
    if (!result.valid) throw std::runtime_error("invalid GRIFFITH evaluation result");
    const double inference_us = std::chrono::duration<double, std::micro>(end - start).count();
    const auto open_result = open.predict_ownship(state, win, PredictionTier::TIER4_HYBRID_PH_V3, true);
    const std::array paths{loaded.run_const_vel(win), loaded.run_ctrv(win), loaded.run_pure_physics(win),
        open_result.trajectory, result.trajectory};
    for (size_t model = 0; model < paths.size(); ++model) {
        double sum = 0, sum_sq = 0;
        size_t horizon = 0;
        for (size_t t = 0; t < kHorizonSteps; ++t) {
            const double de = (paths[model][6 * t] - win.x0[0]) - r.gt_rel_traj[6 * t];
            const double dn = (paths[model][6 * t + 1] - win.x0[1]) - r.gt_rel_traj[6 * t + 1];
            const double distance = std::hypot(de, dn);
            if (!std::isfinite(distance)) throw std::runtime_error("nonfinite path error");
            sum += distance;
            sum_sq += distance * distance;
            if (t + 1 != static_cast<size_t>(horizons[horizon])) continue;
            out << r.partition_id << ',' << r.episode_id << ',' << r.scenario_seed << ','
                << r.maneuver_id << ',' << r.hist_len_s << ',' << r.gnss_outage_flag << ','
                << r.wind_valid << ',' << r.x0_truth[3] << ',' << r.t0_s << ','
                << names[model] << ',' << horizons[horizon++] << ',' << sum / (t + 1)
                << ',' << distance << ',' << sum_sq / (t + 1) << ',';
            if (model == paths.size() - 1) {
                const auto& ellipse = result.ellipses_p3[t];
                if (!(std::isfinite(ellipse.angle_rad) && ellipse.semi_major_m >= ellipse.semi_minor_m &&
                    ellipse.semi_minor_m > 0 && std::isfinite(ellipse.semi_major_m)))
                    throw std::runtime_error("invalid P3 ellipse");
                const double s = std::sin(ellipse.angle_rad), c = std::cos(ellipse.angle_rad);
                const double a = (s * de + c * dn) / ellipse.semi_major_m;
                const double b = (c * de - s * dn) / ellipse.semi_minor_m;
                out << a * a + b * b << ',' << int(result.ood_abstain) << ','
                    << inference_us << ',' << result.executed_model << ','
                    << ellipse.area_m2 << ',' << result.ood_gate << ',' << result.ood_dk;
            } else {
                out << ",,,,,,";
            }
            out << '\n';
        }
    }
}
}

int main(int argc, char** argv) try {
    if (argc < 4 || argc > 5 || (argc == 5 && std::string(argv[4]) != "cal")) {
        std::cerr << "usage: nereus_validation_prediction MODELS DATASET_DIR OUTPUT_CSV [cal]\n";
        return 2;
    }
    static_assert(std::endian::native == std::endian::little);
    const std::string models = argv[1], dataset = argv[2];
    const auto cfg = RuntimeModelConfig::load_from_json_file(models + "/griffith_runtime_config.json");
    const auto open_cfg = RuntimeModelConfig::load_from_json_file(models + "/open_runtime_config.json");
    const auto griffith = std::make_unique<PhNeuralEngine>();
    const auto open_neural = std::make_unique<PhNeuralEngine>();
    if (!griffith->initialize(models + "/nereus_griffith.nrtw", cfg) ||
        !open_neural->initialize(models + "/nereus_open_baseline.nrtw", open_cfg))
        throw std::runtime_error("failed to initialize a public model bundle");
    TrajectoryPredictor loaded, open;
    loaded.configure(cfg, griffith.get());
    open.configure(open_cfg, open_neural.get());
    std::ofstream out(argv[3]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(10)
        << "split,episode,seed,maneuver,history_s,gnss_outage,wind_valid,surge_mps,t0_s,model,horizon_s,"
        << "ade_m,fde_m,path_mse_m2,ellipse_distance_sq,ood_abstain,inference_us,executed_model,"
        << "ellipse_area_m2,ood_gate,ood_distance\n";
    std::set<uint64_t> seen_seeds;
    const std::array<const char*, 3> names{"cal", "test", "ood_test"};
    for (size_t i = argc == 5 ? 0 : 1; i < (argc == 5 ? 1 : names.size()); ++i) {
        std::ifstream in(dataset + "/" + names[i] + ".bin", std::ios::binary);
        N3DatasetHeader header{};
        if (!in.read(reinterpret_cast<char*>(&header), sizeof(header)) ||
            std::memcmp(header.magic, "N3DS0001", 8) != 0 || header.version != 1 ||
            header.record_bytes != sizeof(N3SampleRecord) || header.num_records == 0)
            throw std::runtime_error("invalid N3DS header");
        std::set<uint64_t> split_seeds;
        std::set<std::pair<uint64_t, float>> windows;
        for (uint64_t j = 0; j < header.num_records; ++j) {
            N3SampleRecord record{};
            if (!in.read(reinterpret_cast<char*>(&record), sizeof(record)) ||
                record.partition_id != static_cast<int32_t>(i + 2) ||
                seen_seeds.contains(record.scenario_seed) ||
                !windows.emplace(record.scenario_seed, record.t0_s).second)
                throw std::runtime_error("truncated data, duplicate window or split leakage");
            split_seeds.insert(record.scenario_seed);
            evaluate(out, record, loaded, open);
        }
        if (in.peek() != std::char_traits<char>::eof()) throw std::runtime_error("trailing bytes in shard");
        seen_seeds.insert(split_seeds.begin(), split_seeds.end());
        std::cout << names[i] << ": " << header.num_records << " windows in "
            << split_seeds.size() << " episodes, base seed " << header.base_seed << '\n';
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
