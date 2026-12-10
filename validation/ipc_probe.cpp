#include "nereus_rt/platform.hpp"

#include <atomic>
#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

namespace {
using namespace nereus_rt;

bool request(platform::IpcClient& client, uint64_t sequence, uint32_t timeout, bool expect_reply) {
    ipc::WireHeader reply;
    const uint64_t start = platform::monotonic_now_ns();
    const bool ok = client.send_receive(ipc::MsgType::PING, 0, sequence, nullptr, 0, reply,
                                        nullptr, 0, timeout);
    const double ms = static_cast<double>(platform::monotonic_now_ns() - start) / 1e6;
    const bool matched = ok && reply.seq == sequence &&
        reply.msg_type == static_cast<uint16_t>(ipc::MsgType::PONG);
    const bool passed = expect_reply ? matched : !ok && ms >= timeout * 0.75 && ms <= timeout + 50;
    std::cout << sequence << ',' << timeout << ',' << ms << ',' << ok << ','
        << matched << ',' << passed << '\n';
    return passed;
}

int delayed_round_trip() {
    const std::string endpoint = "nrt_val_timeout_" + std::to_string(platform::current_pid());
    platform::IpcServer server;
    if (!server.bind(endpoint)) return 2;
    std::atomic<bool> stop{false};
    std::thread worker([&] {
        while (!stop.load()) {
            ipc::WireHeader header;
            int64_t handle = -1;
            if (!server.receive(header, nullptr, 0, 100, handle)) continue;
            if (header.seq == 2) platform::sleep_ms(120);
            if (header.seq == 4) ++header.seq;
            header.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
            server.reply(handle, header, nullptr, 0);
        }
    });
    bool passed = true;
    platform::IpcClient client;
    if (client.connect(endpoint)) {
        passed &= request(client, 1, 50, true);
        passed &= request(client, 2, 20, false);
        platform::sleep_ms(160);
        client.disconnect();
        passed &= client.connect(endpoint);
        if (client.is_connected()) {
            passed &= request(client, 3, 50, true);
            ipc::WireHeader reply;
            passed &= !client.send_receive(ipc::MsgType::PING, 0, 4, nullptr, 0, reply, nullptr, 0, 50);
            passed &= !client.is_connected();
            passed &= client.connect(endpoint) && request(client, 5, 50, true);
        }
    } else {
        passed = false;
    }
    stop.store(true);
    worker.join();
    return passed ? 0 : 1;
}

bool deadline_in_send_phase() {
    const std::string endpoint = "nrt_val_unread_" + std::to_string(platform::current_pid());
    platform::IpcServer server;
    platform::IpcClient client;
    if (!server.bind(endpoint) || !client.connect(endpoint)) return false;
    // The local stand-in never receives the request. A payload larger than a
    // host pipe/socket buffer also exercises back-pressure before any reply.
    const std::vector<uint8_t> payload(2 * 1024 * 1024, 17);
    ipc::WireHeader header;
    const uint64_t start = platform::monotonic_now_ns();
    const bool ok = client.send_receive(ipc::MsgType::PING, 0, 1, payload.data(), payload.size(), header, nullptr, 0, 50);
    const double ms = static_cast<double>(platform::monotonic_now_ns() - start) / 1e6;
    const bool pass = !ok && ms >= 37.5 && ms <= 100;
    std::cout << "send_phase,50," << ms << ',' << ok << ",0," << pass << '\n';
    return pass;
}

#if defined(_WIN32) || defined(__linux__)
bool deadline_across_reply_segments(bool partial_header) {
    const std::string endpoint = "nrt_val_segments_" + std::to_string(platform::current_pid());
    const std::string name = "nereus_rt_" + platform::ipc_namespace_prefix() + endpoint;
    platform::IpcClient client;
#if defined(_WIN32)
    const HANDLE peer = CreateNamedPipeA(("\\\\.\\pipe\\" + name).c_str(), PIPE_ACCESS_DUPLEX,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT, 1, 4096, 4096, 100, nullptr);
    if (peer == INVALID_HANDLE_VALUE) return false;
    if (!client.connect(endpoint) || (!ConnectNamedPipe(peer, nullptr) && GetLastError() != ERROR_PIPE_CONNECTED)) {
        CloseHandle(peer);
        return false;
    }
    const auto write_segment = [peer](const uint8_t* bytes, size_t count) {
        DWORD written = 0;
        return WriteFile(peer, bytes, static_cast<DWORD>(count), &written, nullptr) && written == count;
    };
#else
    const std::string path = "/tmp/" + name + ".sock";
    sockaddr_un address{};
    if (path.size() >= sizeof(address.sun_path)) return false;
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    const int listener = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (listener < 0) return false;
    if (bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        close(listener);
        return false;
    }
    const int peer = listen(listener, 1) == 0 && client.connect(endpoint) ? accept(listener, nullptr, nullptr) : -1;
    close(listener);
    unlink(path.c_str());
    if (peer < 0) return false;
    const auto write_segment = [peer](const uint8_t* bytes, size_t count) {
        return send(peer, bytes, count, MSG_NOSIGNAL) == static_cast<ssize_t>(count);
    };
#endif
    constexpr std::array<uint8_t, 4> payload{1, 2, 3, 4};
    ipc::WireHeader header{};
    header.magic = ipc::kWireMagic;
    header.msg_type = static_cast<uint16_t>(ipc::MsgType::PONG);
    header.seq = 13;
    header.payload_bytes = payload.size();
    header.crc32 = ipc::crc32_ieee(payload.data(), payload.size());
    std::array<uint8_t, sizeof(ipc::WireHeader) + payload.size()> reply{};
    std::memcpy(reply.data(), &header, sizeof(header));
    std::memcpy(reply.data() + sizeof(header), payload.data(), payload.size());
    const size_t split = partial_header ? sizeof(header) / 2 : sizeof(header) + 2;
    bool first_sent = false;
    std::thread mock([&] {
        platform::sleep_ms(70);
        first_sent = write_segment(reply.data(), split);
        platform::sleep_ms(95);
        write_segment(reply.data() + split, reply.size() - split);
    });
    std::array<uint8_t, 4> received{};
    const uint64_t start = platform::monotonic_now_ns();
    const bool ok = client.send_receive(ipc::MsgType::PING, 0, 13, nullptr, 0, header,
        received.data(), received.size(), 120);
    const double ms = static_cast<double>(platform::monotonic_now_ns() - start) / 1e6;
    mock.join();
#if defined(_WIN32)
    CloseHandle(peer);
#else
    close(peer);
#endif
    const bool passed = first_sent && !ok && !client.is_connected() && ms >= 100 && ms <= 170;
    std::cout << (partial_header ? "partial_header" : "partial_payload") << ",120," << ms << ','
        << ok << ",0," << passed << '\n';
    return passed;
}
#endif
}

int main(int argc, char** argv) {
    std::cout << "sequence,timeout_ms,elapsed_ms,received,matched,passed\n";
    if (argc == 1) {
        bool passed = delayed_round_trip() == 0;
        passed &= deadline_in_send_phase();
#if defined(_WIN32) || defined(__linux__)
        passed &= deadline_across_reply_segments(true);
        passed &= deadline_across_reply_segments(false);
#endif
        return passed ? 0 : 1;
    }
    if (argc != 3) return 2;
    const std::string endpoint = argv[1];
    if (endpoint != "tele_svc" && endpoint != "est_svc" && endpoint != "neural_svc") return 2;
    const uint64_t count = std::stoull(argv[2]);
    if (count == 0 || count > 10000) return 2;
    platform::IpcClient client;
    if (!client.connect(endpoint)) return 1;
    bool passed = true;
    for (uint64_t seq = 1; seq <= count; ++seq) {
        passed &= request(client, seq, 50, true);
        platform::sleep_ms(2);
    }
    return passed ? 0 : 1;
}
