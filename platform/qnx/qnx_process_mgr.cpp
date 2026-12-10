#include "../posix_process_lifecycle.hpp"

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <string>
#include <vector>

extern char** environ;

namespace nereus_rt::platform {

bool spawn_service_process(
    const std::string& exe_path,
    const std::string& args,
    ChildProcessHandle& out_proc
) {
    std::vector<std::string> tokens;
    tokens.push_back(exe_path);
    for (auto& t : split_command_args(args)) tokens.push_back(std::move(t));

    std::vector<char*> argv;
    argv.reserve(tokens.size() + 1);
    for (auto& t : tokens) argv.push_back(t.data());
    argv.push_back(nullptr);

    pid_t pid = -1;
    int rc = posix_spawn(&pid, exe_path.c_str(), nullptr, nullptr, argv.data(), environ);
    if (rc != 0 || pid <= 0) return false;
    out_proc.pid = static_cast<uint32_t>(pid);
    out_proc.os_handle = static_cast<int64_t>(pid);
    out_proc.running = true;
    return true;
}

}  // namespace nereus_rt::platform
