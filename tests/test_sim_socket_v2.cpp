#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <linux/videodev2.h>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "solaredge/Vision/SimSocketCameraSource.h"

using namespace sse::vision;

namespace {

void AppendLe32(std::vector<uint8_t>& buf, uint32_t v) {
    for (int i = 0; i < 4; ++i) buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
}

void AppendLe64(std::vector<uint8_t>& buf, uint64_t v) {
    for (int i = 0; i < 8; ++i) buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
}

uint64_t NowMonotonicNs() {
    struct timespec ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

std::vector<uint8_t> BuildSim2Frame(uint32_t w, uint32_t h, uint64_t frameId,
                                    uint64_t simTimeNs, uint64_t captureMonoNs,
                                    uint32_t calId, uint8_t fillByte) {
    const uint32_t payloadBytes = w * h * 3;
    std::vector<uint8_t> pkt;
    pkt.reserve(44 + payloadBytes);
    AppendLe32(pkt, SimSocketCameraSource::kFrameMagicV2);
    AppendLe32(pkt, w);
    AppendLe32(pkt, h);
    AppendLe64(pkt, frameId);
    AppendLe64(pkt, simTimeNs);
    AppendLe64(pkt, captureMonoNs);
    AppendLe32(pkt, calId);
    AppendLe32(pkt, payloadBytes);
    pkt.insert(pkt.end(), payloadBytes, fillByte);
    return pkt;
}

} // namespace

TEST_CASE("SimSocketCameraSource parses SIM2, drains to latest, and drops stale frames", "[sim_socket_v2]") {
    const std::string sockPath = "/tmp/test_sim2_" + std::to_string(::getpid()) + ".sock";
    ::unlink(sockPath.c_str());

    const int srvFd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    REQUIRE(srvFd >= 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sockPath.c_str(), sizeof(addr.sun_path) - 1);
    REQUIRE(::bind(srvFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(srvFd, 2) == 0);

    std::thread server([&]() {
        const int cli = ::accept(srvFd, nullptr, nullptr);
        if (cli < 0) return;
        const uint64_t nowNs = NowMonotonicNs();
        // Frame 1: stale (2000 ms old)
        const auto f1 = BuildSim2Frame(8, 6, 1, 1000, nowNs > 2000000000ULL ? nowNs - 2000000000ULL : 1, 1, 0x11);
        // Frame 2: fresh
        const auto f2 = BuildSim2Frame(8, 6, 2, 2000, nowNs, 1, 0x22);
        // Frame 3: fresher (drain-to-latest should pick frame 3)
        const auto f3 = BuildSim2Frame(8, 6, 3, 3000, nowNs, 7, 0x33);
        const ssize_t n1 = ::send(cli, f1.data(), f1.size(), 0);
        const ssize_t n2 = ::send(cli, f2.data(), f2.size(), 0);
        const ssize_t n3 = ::send(cli, f3.data(), f3.size(), 0);
        (void)n1;
        (void)n2;
        (void)n3;
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        ::close(cli);
    });

    SimSocketCameraSource cam(sockPath, 8, 6, 10, 500);
    REQUIRE(cam.openDevice());
    REQUIRE(cam.startStreaming());

    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    CameraFrame frame;
    REQUIRE(cam.grabFrame(frame, 1000));
    REQUIRE(frame.width == 8);
    REQUIRE(frame.height == 6);
    REQUIRE(frame.pixelFormat == V4L2_PIX_FMT_RGB24);
    REQUIRE(frame.frameId == 3);
    REQUIRE(frame.calibrationId == 7);
    REQUIRE(frame.data[0] == 0x33);

    cam.closeDevice();
    server.join();
    ::close(srvFd);
    ::unlink(sockPath.c_str());
}

TEST_CASE("SimSocketCameraSource rejects truncated header cleanly", "[sim_socket_v2]") {
    const std::string sockPath = "/tmp/test_sim2_trunc_" + std::to_string(::getpid()) + ".sock";
    ::unlink(sockPath.c_str());

    const int srvFd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    REQUIRE(srvFd >= 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sockPath.c_str(), sizeof(addr.sun_path) - 1);
    REQUIRE(::bind(srvFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(srvFd, 2) == 0);

    std::thread server([&]() {
        const int cli = ::accept(srvFd, nullptr, nullptr);
        if (cli < 0) return;
        std::vector<uint8_t> partial;
        AppendLe32(partial, SimSocketCameraSource::kFrameMagicV2);
        AppendLe32(partial, 8);
        AppendLe32(partial, 6);
        // Truncate right after 12 bytes and close
        const ssize_t n = ::send(cli, partial.data(), partial.size(), 0);
        (void)n;
        ::close(cli);
    });

    SimSocketCameraSource cam(sockPath, 8, 6, 10, 500);
    REQUIRE(cam.openDevice());
    REQUIRE(cam.startStreaming());

    CameraFrame frame;
    REQUIRE_FALSE(cam.grabFrame(frame, 300));
    REQUIRE_FALSE(cam.isStreaming());

    server.join();
    ::close(srvFd);
    ::unlink(sockPath.c_str());
}
