#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <pty.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Hardware/SerialHardwareDriver.h"

namespace {

struct PtyPair {
    int masterFd = -1;
    int slaveFd = -1;
    std::string slavePath;

    PtyPair() {
        char nameBuf[256] = {0};
        if (::openpty(&masterFd, &slaveFd, nameBuf, nullptr, nullptr) == 0) {
            slavePath = nameBuf;
        }
    }
    ~PtyPair() {
        if (masterFd >= 0) ::close(masterFd);
        if (slaveFd >= 0) ::close(slaveFd);
    }
};

std::vector<uint8_t> ReadExact(int fd, std::size_t count) {
    std::vector<uint8_t> out;
    out.reserve(count);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (out.size() < count && std::chrono::steady_clock::now() < deadline) {
        uint8_t buf[64];
        ssize_t n = ::read(fd, buf, std::min(sizeof(buf), count - out.size()));
        if (n > 0) {
            out.insert(out.end(), buf, buf + n);
        }
    }
    return out;
}

} // namespace

TEST_CASE("SerialHardwareDriver framed_packet serializes CleanCommand with valid CRC-16/CCITT-FALSE",
          "[serial][framed]") {
    PtyPair pty;
    REQUIRE(pty.masterFd >= 0);

    sse::core::EventQueue queue(64);
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    sse::config::SerialConfig cfg;
    cfg.devicePath = pty.slavePath;
    cfg.baudRate = 115200;
    cfg.timeoutMs = 300;
    cfg.protocolMode = "framed_packet";

    sse::hw::SerialHardwareDriver driver(queue, cfg);

    sse::iface::CleanCommand cmd{4, 2, 120.0f, 340.0f, 515};
    driver.beginDryClean(cmd);

    auto frame = ReadExact(pty.masterFd, 9);
    REQUIRE(frame.size() == 9);
    CHECK(frame[0] == 0xAA);
    CHECK(frame[1] == 0x55);
    CHECK(frame[2] == cfg.commands.dryClean);
    CHECK(frame[3] == 4);
    CHECK(static_cast<int8_t>(frame[4]) == 2);
    uint16_t delay = static_cast<uint16_t>(frame[5]) | (static_cast<uint16_t>(frame[6]) << 8);
    CHECK(delay == 515);

    uint16_t expectedCrc = sse::hw::SerialHardwareDriver::computeCrc16CcittFalse(&frame[2], 5);
    uint16_t actualCrc = static_cast<uint16_t>(frame[7]) | (static_cast<uint16_t>(frame[8]) << 8);
    CHECK(actualCrc == expectedCrc);

    driver.stopActuators();
    auto stopFrame = ReadExact(pty.masterFd, 9);
    REQUIRE(stopFrame.size() == 9);
    CHECK(stopFrame[2] == cfg.commands.stopActuators);
    CHECK_FALSE(sse::core::IsEstopActive());

    driver.emergencyHalt();
    auto haltFrame = ReadExact(pty.masterFd, 9);
    REQUIRE(haltFrame.size() == 9);
    CHECK(haltFrame[2] == cfg.commands.emergencyHalt);
    CHECK(sse::core::IsEstopActive());
}

TEST_CASE("SerialHardwareDriver single_byte stopActuators sends 0x03 without latching E-Stop",
          "[serial][safety]") {
    PtyPair pty;
    REQUIRE(pty.masterFd >= 0);

    sse::core::EventQueue queue(64);
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    sse::config::SerialConfig cfg;
    cfg.devicePath = pty.slavePath;
    cfg.baudRate = 115200;
    cfg.timeoutMs = 300;
    cfg.protocolMode = "single_byte";

    sse::hw::SerialHardwareDriver driver(queue, cfg);

    driver.stopActuators();
    auto b = ReadExact(pty.masterFd, 1);
    REQUIRE(b.size() == 1);
    CHECK(b[0] == 0x03);
    CHECK_FALSE(sse::core::IsEstopActive());
}
