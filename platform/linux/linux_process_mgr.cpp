#include "../posix_process_lifecycle.hpp"

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <string>
#include <vector>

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

    pid_t pid = fork();
    if (pid < 0) return false;
    if (pid == 0) {
        execv(exe_path.c_str(), argv.data());
        _exit(127);
    }
    out_proc.pid = static_cast<uint32_t>(pid);
    out_proc.os_handle = static_cast<int64_t>(pid);
    out_proc.running = true;
    return true;
}

}  // namespace nereus_rt::platform
