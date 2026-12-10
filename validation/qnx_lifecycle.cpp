#include "nereus_rt/json.hpp"
#include "nereus_rt/platform.hpp"

#include <atomic>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

using namespace nereus_rt;

namespace {

std::string read_document(const std::string& path, size_t chunk) {
    const int fd = open(path.c_str(), O_RDONLY);
    if (fd == -1) return {};
    char buffer[512];
    std::string content;
    while (content.size() <= sizeof(buffer)) {
        const auto count = read(fd, buffer, chunk);
        if (count < 0) content.clear();
        if (count <= 0) break;
        content.append(buffer, static_cast<size_t>(count));
    }
    close(fd);
    return content;
}

bool coherent(const std::string& content) {
    if (content.empty()) return false;
    try {
        const auto doc = json::parse(content);
        const auto tick = doc.get("tick_seq").as_double(-1);
        return doc.get("snapshot_status").as_string() == "fresh" && tick > 0 &&
               doc.get("sim_time_s").as_double() == tick * 2 &&
               doc.get("cycle_p99_us").as_double() == tick * 3 &&
               doc.get("target_count").as_double() == static_cast<uint64_t>(tick) % 31;
    } catch (const std::exception&) {
        return false;
    }
}

void publish(ipc::ResourceStatusSlot& slot, uint64_t tick) {
    slot.publish({tick, platform::monotonic_now_ns(), static_cast<double>(tick * 2), tick % 31,
                  tick % 2, (tick + 1) % 2, static_cast<double>(tick * 3)});
}

bool wait_success(uint32_t pid) {
    int status;
    pid_t waited;
    do {
        waited = waitpid(static_cast<pid_t>(pid), &status, 0);
    } while (waited == -1 && errno == EINTR);
    return waited == static_cast<pid_t>(pid) && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

int active_reader(const std::string& path, int ready_fd) {
    const auto deadline = platform::monotonic_now_ns() + 500'000'000;
    int checked = 0;
    while (checked < 3 && platform::monotonic_now_ns() < deadline) {
        const auto content = read_document(path, 5);
        if (content.find("\"snapshot_status\":\"unavailable\"") != std::string::npos) continue;
        if (!coherent(content)) return 1;
        ++checked;
    }
    if (checked != 3) return 1;
    const int binding = open(path.c_str(), O_RDONLY);
    if (binding < 0 || write(ready_fd, "r", 1) != 1) return 1;
    close(ready_fd);
    const auto shutdown_deadline = platform::monotonic_now_ns() + 1'000'000'000;
    while (access(path.c_str(), F_OK) == 0 && platform::monotonic_now_ns() < shutdown_deadline) {
        const auto content = read_document(path, 5);
        if (content.empty()) break;
        if (content.back() == '\n' && !coherent(content) &&
            content.find("\"snapshot_status\":\"unavailable\"") == std::string::npos) return 1;
    }
    char byte;
    const bool removed = access(path.c_str(), F_OK) == -1 && read(binding, &byte, 1) == -1;
    close(binding);
    return removed ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 4 && std::string(argv[1]) == "--read-status") {
        return read_document(argv[2], 7).find("\"snapshot_status\":\"" + std::string(argv[3]) + "\"") !=
            std::string::npos ? 0 : 1;
    }
    if (argc == 4 && std::string(argv[1]) == "--active-reader") return active_reader(argv[2], std::atoi(argv[3]));
    const int cycles = argc == 2 ? std::atoi(argv[1]) : 100;
    if (cycles < 2 || cycles > 500) return 2;
    const uint32_t self = platform::current_pid();
    // A numeric PID and handle can match even when waitpid reports ECHILD.
    platform::ChildProcessHandle nonchild{self, self, true};
    if (platform::request_process_stop(nonchild) || nonchild.running || nonchild.pid != 0) return 1;

    const std::string ns = "lifecycle_" + std::to_string(self);
    const std::string path = "/dev/nereus_rt_" + ns;
    const std::string shm_path = "/dev/shmem/nereus_rt_" + ns + "_state";
    if (setenv("NEREUS_RT_NS", std::string(4096, 'n').c_str(), 1) != 0) return 2;
    if (platform::start_qnx_resource_manager(nullptr)) {
        platform::stop_qnx_resource_manager();
        return 1;
    }
    if (setenv("NEREUS_RT_NS", ns.c_str(), 1) != 0) return 2;

    platform::SharedStateRegion owner, second_owner, client;
    if (!owner.open_or_create("state", true) || second_owner.open_or_create("state", true) ||
        !client.open_or_create("state", false)) return 1;
    struct stat mapping{};
    if (stat(shm_path.c_str(), &mapping) != 0 || (mapping.st_mode & 0777) != 0600 || mapping.st_uid != geteuid()) return 1;
    auto& slot = owner.ptr()->resource_status;
    int passed = 0;
    std::puts("cycle,profile,shutdown_ns,pass");
    for (int i = 0; i < cycles; ++i) {
        if (!platform::start_qnx_resource_manager(&owner)) return 1;
        const bool active = i % 2 != 0;
        bool ok = true;
        std::atomic<bool> stop_publisher{false};
        platform::ChildProcessHandle reader;
        std::thread publisher;
        if (i == 0) {
            const auto check_status = [&](const char* status) {
                platform::ChildProcessHandle child;
                return platform::spawn_service_process(argv[0], "--read-status " + path + " " + status, child) &&
                    wait_success(child.pid);
            };
            ok &= check_status("unavailable");
            slot.publish({1, 1, 2.0, 1, 0, 0, 3.0});
            ok &= check_status("stale");
        }
        if (active) {
            publish(slot, 1);
            publisher = std::thread([&] {
                for (uint64_t tick = 2; !stop_publisher.load(); ++tick) {
                    publish(slot, tick);
                    platform::sleep_ms(1);
                }
            });
            int ready[2];
            if (pipe(ready) == -1) {
                ok = false;
            } else {
                fcntl(ready[0], F_SETFD, FD_CLOEXEC);
                const auto args = "--active-reader " + path + " " + std::to_string(ready[1]);
                ok &= platform::spawn_service_process(argv[0], args, reader);
                close(ready[1]);
                pollfd waiter{ready[0], POLLIN, 0};
                char signal = 0;
                ok &= poll(&waiter, 1, 600) > 0 && read(ready[0], &signal, 1) == 1 && signal == 'r';
                close(ready[0]);
            }
        } else {
            platform::sleep_ms(10);
        }

        const auto begin = platform::monotonic_now_ns();
        platform::stop_qnx_resource_manager();
        const auto elapsed = platform::monotonic_now_ns() - begin;
        stop_publisher = true;
        if (publisher.joinable()) publisher.join();
        if (reader.pid) ok &= wait_success(reader.pid);
        ok &= elapsed < 500'000'000 && access(path.c_str(), F_OK) == -1 && errno == ENOENT;
        std::printf("%d,%s,%llu,%d\n", i + 1, active ? "active" : "idle", static_cast<unsigned long long>(elapsed), ok);
        passed += ok;
    }
    client.close();
    owner.close();
    std::printf("lifecycle_passed=%d/%d active_profiles=%d\n", passed, cycles, cycles / 2);
    return passed == cycles && access(shm_path.c_str(), F_OK) == -1 && errno == ENOENT ? 0 : 1;
}
