#include "nereus_rt/platform.hpp"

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

bool is_process_alive(ChildProcessHandle& proc) {
    if (!proc.running || proc.pid == 0) return false;
    int status = 0;
    pid_t r = waitpid(static_cast<pid_t>(proc.pid), &status, WNOHANG);
    if (r == 0) return true;
    proc.running = false;
    return false;
}

bool terminate_process_hard(ChildProcessHandle& proc) {
    if (proc.pid == 0) return false;
    int rc = kill(static_cast<pid_t>(proc.pid), SIGKILL);
    int status = 0;
    waitpid(static_cast<pid_t>(proc.pid), &status, 0);
    proc.running = false;
    return rc == 0;
}

void close_process_handle(ChildProcessHandle& proc) {
    proc.running = false;
    proc.os_handle = -1;
}

}  // namespace nereus_rt::platform
