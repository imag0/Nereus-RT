#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: cpu_load SECONDS THREADS DUTY_PERCENT\n";
        return 2;
    }
    const int seconds = std::atoi(argv[1]);
    const int workers = std::atoi(argv[2]);
    const int duty = std::atoi(argv[3]);
    if (seconds < 1 || seconds > 120 || workers < 1 || workers > 4 || duty < 1 || duty > 95) return 2;

    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    const auto start = Clock::now() + 50ms;
    const auto end = start + std::chrono::seconds(seconds);
    const auto busy = std::chrono::microseconds(100 * duty);
    std::vector<uint64_t> checksums(static_cast<size_t>(workers));
    std::vector<std::thread> threads;
    threads.reserve(workers);
    for (int i = 0; i < workers; ++i) {
        threads.emplace_back([&, i] {
            uint64_t accumulator = static_cast<uint64_t>(i + 1);
            for (auto tick = start; tick < end; tick += 10ms) {
                std::this_thread::sleep_until(tick);
                const auto deadline = tick + busy;
                while (Clock::now() < deadline) {
                    for (int j = 0; j < 256; ++j) {
                        accumulator ^= accumulator << 13;
                        accumulator ^= accumulator >> 7;
                        accumulator ^= accumulator << 17;
                    }
                }
            }
            checksums[i] = accumulator;
        });
    }
    for (auto& worker : threads) worker.join();
    std::cout << "duration_s=" << seconds << " threads=" << workers << " duty_pct=" << duty;
    for (auto checksum : checksums) std::cout << ' ' << checksum;
    std::cout << '\n';
}
