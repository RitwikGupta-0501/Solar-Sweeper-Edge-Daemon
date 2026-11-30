#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstring>
#include <linux/videodev2.h>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "solaredge/Vision/SimSocketCameraSource.h"

namespace {

void WriteLeU32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

void WriteLeU64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
    }
}

} // namespace

TEST_CASE("SimSocketCameraSource ingests RGB24 frames over Unix domain socket", "[vision][sim_camera]") {
    const std::string sockPath = "/tmp/sse_test_sim_cam_" + std::to_string(::getpid()) + ".sock";
    ::unlink(sockPath.c_str());

    int srvFd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    REQUIRE(srvFd >= 0);

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sockPath.c_str(), sizeof(addr.sun_path) - 1);
    REQUIRE(::bind(srvFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(::listen(srvFd, 1) == 0);

    std::thread serverThread([srvFd]() {
        int clientFd = ::accept(srvFd, nullptr, nullptr);
        if (clientFd >= 0) {
            const uint32_t w = 8;
            const uint32_t h = 4;
            const uint32_t payloadBytes = w * h * 3;
            std::vector<uint8_t> msg(24 + payloadBytes, 42);
            WriteLeU32(msg.data() + 0, sse::vision::SimSocketCameraSource::kFrameMagic);
            WriteLeU32(msg.data() + 4, w);
            WriteLeU32(msg.data() + 8, h);
            WriteLeU64(msg.data() + 12, 1234567ULL);
            WriteLeU32(msg.data() + 20, payloadBytes);
            ssize_t sent = ::send(clientFd, msg.data(), msg.size(), 0);
            (void)sent;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            ::close(clientFd);
        }
    });

    sse::vision::SimSocketCameraSource cam(sockPath, 8, 4, 30);
    REQUIRE(cam.openDevice());
    REQUIRE(cam.startStreaming());

    sse::vision::CameraFrame frame;
    REQUIRE(cam.grabFrame(frame, 1000));
    CHECK(frame.width == 8);
    CHECK(frame.height == 4);
    CHECK(frame.channels == 3);
    CHECK(frame.pixelFormat == V4L2_PIX_FMT_RGB24);
    CHECK(frame.timestampUs == 1234567ULL);
    REQUIRE(frame.data.size() == 8 * 4 * 3);
    CHECK(frame.data[0] == 42);

    // Next grab after server closes should return false cleanly
    REQUIRE_FALSE(cam.grabFrame(frame, 200));

    cam.closeDevice();
    serverThread.join();
    ::close(srvFd);
    ::unlink(sockPath.c_str());
}
