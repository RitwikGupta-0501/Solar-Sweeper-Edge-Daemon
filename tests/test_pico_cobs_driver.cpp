#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <pty.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Hardware/PicoCobsHardwareDriver.h"

using namespace sse::hw;
using nlohmann::json;

namespace {

std::vector<uint8_t> ReadZeroDelimited(int fd, int timeoutMs = 1000) {
    std::vector<uint8_t> buf;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline) {
        uint8_t b = 0;
        const ssize_t n = ::read(fd, &b, 1);
        if (n == 1) {
            buf.push_back(b);
            if (b == 0x00) {
                return buf;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    return {};
}

} // namespace

TEST_CASE("PicoCobsHardwareDriver CRC-16/CCITT-FALSE and COBS codec match hardware contract", "[pico_cobs]") {
    const char* kCheck = "123456789";
    REQUIRE(PicoCobsHardwareDriver::computeCrc16CcittFalse(
                reinterpret_cast<const uint8_t*>(kCheck), 9) == 0x29B1u);

    PicoFrame f;
    f.version = 1;
    f.kind = PicoCobsHardwareDriver::kKindReq;
    f.opcode = PicoCobsHardwareDriver::kOpMoveAbs;
    f.boot = 1;
    f.session = 2;
    f.seq = 7;
    f.leaseMs = 250;
    f.payloadJson = R"({"x_um":450000,"v_um_s":25000,"a_um_s2":100000})";

    const auto wire = PicoCobsHardwareDriver::encodeFrame(f);
    REQUIRE(!wire.empty());
    REQUIRE(wire.back() == 0x00);

    PicoFrame decoded;
    REQUIRE(PicoCobsHardwareDriver::decodeFrame(wire.data(), wire.size(), decoded));
    REQUIRE(decoded.opcode == PicoCobsHardwareDriver::kOpMoveAbs);
    REQUIRE(decoded.boot == 1);
    REQUIRE(decoded.session == 2);
    REQUIRE(decoded.seq == 7);
    REQUIRE(decoded.leaseMs == 250);
    REQUIRE(decoded.payloadJson == f.payloadJson);

    // Corrupt a byte before delimiter -> CRC must reject
    auto corrupted = wire;
    corrupted[corrupted.size() - 3] ^= 0x01;
    REQUIRE_FALSE(PicoCobsHardwareDriver::decodeFrame(corrupted.data(), corrupted.size(), decoded));
}

TEST_CASE("PicoCobsHardwareDriver executes boot handshake, clean, keepalive, and estop over PTY", "[pico_cobs]") {
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    int masterFd = -1;
    int slaveFd = -1;
    char slaveName[128] = {0};
    REQUIRE(::openpty(&masterFd, &slaveFd, slaveName, nullptr, nullptr) == 0);
    ::fcntl(masterFd, F_SETFL, O_NONBLOCK);
    struct termios tio {};
    if (::tcgetattr(masterFd, &tio) == 0) {
        ::cfmakeraw(&tio);
        ::tcsetattr(masterFd, TCSANOW, &tio);
    }

    std::atomic<bool> simRunning{true};
    std::atomic<bool> sawMoveAbs{false};
    std::atomic<bool> sawWetZones{false};
    std::atomic<int> wetMask{0};
    std::atomic<bool> sawStop{false};
    std::atomic<bool> sawDisarm{false};
    std::atomic<int> keepaliveCount{0};

    std::thread mockPico([&]() {
        std::string state = "DISARMED";
        int ref = 0;
        int fc = 1; // start with 1 latched fault to test OP_FAULT_ACK
        while (simRunning.load()) {
            const auto raw = ReadZeroDelimited(masterFd, 100);
            if (raw.empty()) continue;
            PicoFrame req;
            if (!PicoCobsHardwareDriver::decodeFrame(raw.data(), raw.size(), req)) continue;

            PicoFrame ack;
            ack.version = 1;
            ack.kind = PicoCobsHardwareDriver::kKindAck;
            ack.opcode = req.opcode;
            ack.boot = 1;
            ack.session = req.session;
            ack.seq = req.seq;
            ack.leaseMs = 0;

            if (req.opcode == PicoCobsHardwareDriver::kOpHello) {
                ack.payloadJson = R"({"ok":1,"boot":1,"fc":)" + std::to_string(fc) + "}";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpSessionBind) {
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpFaultAck) {
                fc = 0;
                ack.payloadJson = R"({"ok":1,"ack_f":"*"})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpArmPrepare) {
                state = "READY_UNHOMED";
                ack.payloadJson = R"({"ok":1,"st":"READY_UNHOMED"})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpHome) {
                state = "READY_HOMED";
                ref = 1;
                ack.payloadJson = R"({"ok":1,"st":"READY_HOMED"})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpKeepalive) {
                keepaliveCount.fetch_add(1);
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpMoveAbs) {
                sawMoveAbs.store(true);
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpRoller) {
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpWetZones) {
                sawWetZones.store(true);
                const auto j = json::parse(req.payloadJson);
                wetMask.store(j.value("mask", 0));
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpStop) {
                sawStop.store(true);
                ack.payloadJson = R"({"ok":1})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpDisarm) {
                sawDisarm.store(true);
                state = "DISARMED";
                ack.payloadJson = R"({"ok":1,"st":"DISARMED"})";
            } else if (req.opcode == PicoCobsHardwareDriver::kOpStatus) {
                const auto j = json::parse(req.payloadJson);
                const int pg = j.value("page", 0);
                if (pg == 0) {
                    ack.payloadJson = R"({"ok":1,"pg":0,"st":")" + state + R"(","ref":)" +
                                      std::to_string(ref) + R"(,"fc":)" + std::to_string(fc) + "}";
                } else {
                    ack.payloadJson = R"({"ok":1,"pg":2,"wm":0,"rc":0,"rpm":0})";
                }
            } else {
                ack.payloadJson = R"({"ok":1})";
            }

            const auto respBytes = PicoCobsHardwareDriver::encodeFrame(ack);
            const ssize_t wn = ::write(masterFd, respBytes.data(), respBytes.size());
            (void)wn;
        }
    });

    sse::core::EventQueue queue(64);
    sse::config::SerialConfig cfg;
    cfg.devicePath = slaveName;
    cfg.protocolMode = "pico_cobs";

    PicoCobsHardwareDriver driver(queue, cfg);
    driver.requestSelfTest();

    sse::core::EventVariant ev;
    REQUIRE(queue.waitPop(ev, std::chrono::milliseconds(3000)));
    REQUIRE(std::holds_alternative<sse::events::EvBootHardwareReady>(ev));

    sse::iface::CleanCommand cmd;
    cmd.sectorId = 2;
    cmd.targetNozzleId = 1;
    driver.beginWetClean(cmd);

    REQUIRE(queue.waitPop(ev, std::chrono::milliseconds(3000)));
    REQUIRE(std::holds_alternative<sse::events::EvCleanComplete>(ev));
    REQUIRE(std::get<sse::events::EvCleanComplete>(ev).sectorId == 2);
    REQUIRE(sawMoveAbs.load());
    REQUIRE(sawWetZones.load());
    REQUIRE(wetMask.load() == (1 << 1));

    driver.emergencyHalt();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    REQUIRE(sawStop.load());
    REQUIRE(sawDisarm.load());
    REQUIRE(driver.isHaltConfirmed());
    REQUIRE(sse::core::IsEstopActive());

    driver.shutdown();
    simRunning.store(false);
    mockPico.join();
    ::close(slaveFd);
    ::close(masterFd);
    sse::core::g_estop_flag.store(false, std::memory_order_release);
}
