#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <variant>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Hardware/SerialHardwareDriver.h"

namespace {

struct PtyPair {
    int masterFd = -1;
    std::string slavePath;

    PtyPair() {
        masterFd = posix_openpt(O_RDWR | O_NOCTTY);
        if (masterFd >= 0) {
            grantpt(masterFd);
            unlockpt(masterFd);
            char* name = ptsname(masterFd);
            if (name) {
                slavePath = name;
            }
            struct termios tty{};
            if (tcgetattr(masterFd, &tty) == 0) {
                cfmakeraw(&tty);
                tcsetattr(masterFd, TCSANOW, &tty);
            }
        }
    }

    ~PtyPair() {
        if (masterFd >= 0) {
            ::close(masterFd);
        }
    }
};

} // namespace

TEST_CASE("SerialHardwareDriver single_byte mode honors config opcodes, interrupts, ping timeout, and E-Stop guard",
          "[serial][single_byte]") {
    PtyPair pty;
    REQUIRE(pty.masterFd >= 0);
    REQUIRE(!pty.slavePath.empty());

    sse::core::EventQueue queue(64);
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    sse::config::SerialConfig cfg;
    cfg.devicePath = pty.slavePath;
    cfg.baudRate = 115200;
    cfg.timeoutMs = 150;
    cfg.protocolMode = "single_byte";
    cfg.commands.dryClean = 0x11;
    cfg.commands.wetClean = 0x22;
    cfg.commands.emergencyHalt = 0xEE;
    cfg.commands.ping = 0x05;

    cfg.interrupts[0xE9] = {"estop", "custom_limit_switch"};
    cfg.interrupts[0xE3] = {"warning", "overheat_warning"};
    cfg.interrupts[0xD5] = {"clean_complete", ""};
    cfg.interrupts[0xA5] = {"ack_ping", ""};

    sse::hw::SerialHardwareDriver driver(queue, cfg);

    SECTION("Boot ping sends custom opcode and waits for ack_ping") {
        driver.requestSelfTest();

        uint8_t byteRead = 0;
        ssize_t n = ::read(pty.masterFd, &byteRead, 1);
        REQUIRE(n == 1);
        CHECK(byteRead == 0x05);

        const uint8_t ack = 0xA5;
        REQUIRE(::write(pty.masterFd, &ack, 1) == 1);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvBootHardwareReady>(event));
    }

    SECTION("Boot ping emits EvBootHardwareFailed on timeout") {
        driver.requestSelfTest();

        uint8_t byteRead = 0;
        REQUIRE(::read(pty.masterFd, &byteRead, 1) == 1);
        CHECK(byteRead == 0x05);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvBootHardwareFailed>(event));
    }

    SECTION("Outbound custom opcodes and clean_complete interrupt") {
        driver.beginDryClean({2, 1, 10.0f, 20.0f, 150});
        uint8_t b = 0;
        REQUIRE(::read(pty.masterFd, &b, 1) == 1);
        CHECK(b == 0x11);

        const uint8_t done = 0xD5;
        REQUIRE(::write(pty.masterFd, &done, 1) == 1);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        REQUIRE(std::holds_alternative<sse::events::EvCleanComplete>(event));
        CHECK(std::get<sse::events::EvCleanComplete>(event).sectorId == 2);

        driver.beginWetClean({3, 2, 10.0f, 20.0f, 100});
        REQUIRE(::read(pty.masterFd, &b, 1) == 1);
        CHECK(b == 0x22);

        driver.emergencyHalt();
        CHECK(sse::core::IsEstopActive());
        REQUIRE(::read(pty.masterFd, &b, 1) == 1);
        CHECK(b == 0xEE);
    }

    SECTION("E-Stop interrupt latches g_estop_flag and blocks further actuation") {
        const uint8_t estopByte = 0xE9;
        REQUIRE(::write(pty.masterFd, &estopByte, 1) == 1);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(sse::core::IsEstopActive());
        REQUIRE(std::holds_alternative<sse::events::EvEmergencyStop>(event));
        CHECK(std::get<sse::events::EvEmergencyStop>(event).reason == "custom_limit_switch");

        // Subsequent beginDryClean must be blocked when E-Stop is active
        driver.beginDryClean({1, 0, 0.0f, 0.0f, 0});
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        int flags = fcntl(pty.masterFd, F_GETFL, 0);
        fcntl(pty.masterFd, F_SETFL, flags | O_NONBLOCK);
        uint8_t dummy = 0;
        CHECK(::read(pty.masterFd, &dummy, 1) < 0);
    }

    SECTION("Warning byte emits EvHardwareWarning without latching E-Stop") {
        const uint8_t warnByte = 0xE3;
        REQUIRE(::write(pty.masterFd, &warnByte, 1) == 1);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK_FALSE(sse::core::IsEstopActive());
        REQUIRE(std::holds_alternative<sse::events::EvHardwareWarning>(event));
        CHECK(std::get<sse::events::EvHardwareWarning>(event).reason == "overheat_warning");
    }
}

TEST_CASE("SerialHardwareDriver reopens port on requestSelfTest after disconnect", "[serial][recovery]") {
    const auto linkPath = std::filesystem::temp_directory_path() /
                          ("test_serial_link_" + std::to_string(::getpid()));
    std::error_code ec;
    std::filesystem::remove(linkPath, ec);

    auto pty1 = std::make_unique<PtyPair>();
    REQUIRE(pty1->masterFd >= 0);
    std::filesystem::create_symlink(pty1->slavePath, linkPath);

    sse::core::EventQueue queue(64);
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    sse::config::SerialConfig cfg;
    cfg.devicePath = linkPath.string();
    cfg.baudRate = 115200;
    cfg.timeoutMs = 300;
    cfg.protocolMode = "single_byte";
    cfg.interrupts[0xA0] = {"ack_ping", ""};

    sse::hw::SerialHardwareDriver driver(queue, cfg);

    // Simulate USB serial disconnect by closing PTY master
    pty1.reset();
    sse::core::EventVariant ev;
    REQUIRE(queue.waitPop(ev, std::chrono::milliseconds(500)));
    CHECK(std::holds_alternative<sse::events::EvEmergencyStop>(ev));
    CHECK(sse::core::IsEstopActive());

    // Simulate device re-appearing and Error -> Boot_Init clearing E-Stop + calling requestSelfTest()
    auto pty2 = std::make_unique<PtyPair>();
    REQUIRE(pty2->masterFd >= 0);
    std::filesystem::remove(linkPath, ec);
    std::filesystem::create_symlink(pty2->slavePath, linkPath);

    sse::core::g_estop_flag.store(false, std::memory_order_release);
    driver.requestSelfTest();

    uint8_t ping = 0xFF;
    REQUIRE(::read(pty2->masterFd, &ping, 1) == 1);
    CHECK(ping == 0x00);

    const uint8_t ackPing = 0xA0;
    REQUIRE(::write(pty2->masterFd, &ackPing, 1) == 1);

    REQUIRE(queue.waitPop(ev, std::chrono::milliseconds(500)));
    CHECK(std::holds_alternative<sse::events::EvBootHardwareReady>(ev));

    driver.shutdown();
    std::filesystem::remove(linkPath, ec);
}

TEST_CASE("SerialHardwareDriver ascii_line mode communicates over virtual serial port", "[serial][ascii_line]") {
    PtyPair pty;
    REQUIRE(pty.masterFd >= 0);
    REQUIRE(!pty.slavePath.empty());

    sse::core::EventQueue queue(64);
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    sse::config::SerialConfig cfg;
    cfg.devicePath = pty.slavePath;
    cfg.baudRate = 115200;
    cfg.timeoutMs = 300;
    cfg.protocolMode = "ascii_line";

    sse::hw::SerialHardwareDriver driver(queue, cfg);

    SECTION("Outbound command serialization") {
        driver.beginDryClean({1, 2, 10.0f, 20.0f, 350});
        char buf[32] = {0};
        ssize_t n = ::read(pty.masterFd, buf, sizeof(buf) - 1);
        REQUIRE(n > 0);
        CHECK(std::string(buf, static_cast<std::size_t>(n)) == "D1,2,350\n");

        driver.beginWetClean({2, 3, 15.0f, 25.0f, 120});
        std::memset(buf, 0, sizeof(buf));
        n = ::read(pty.masterFd, buf, sizeof(buf) - 1);
        REQUIRE(n > 0);
        CHECK(std::string(buf, static_cast<std::size_t>(n)) == "W2,3,120\n");

        driver.stopActuators();
        std::memset(buf, 0, sizeof(buf));
        n = ::read(pty.masterFd, buf, sizeof(buf) - 1);
        REQUIRE(n > 0);
        CHECK(std::string(buf, static_cast<std::size_t>(n)) == "S\n");
        CHECK_FALSE(sse::core::IsEstopActive());

        driver.emergencyHalt();
        std::memset(buf, 0, sizeof(buf));
        n = ::read(pty.masterFd, buf, sizeof(buf) - 1);
        REQUIRE(n > 0);
        CHECK(std::string(buf, static_cast<std::size_t>(n)) == "H\n");
    }

    SECTION("Inbound clean complete signal") {
        driver.beginDryClean({3, 0, 0.0f, 0.0f, 0});
        const char* signal = "C 3\n";
        REQUIRE(::write(pty.masterFd, signal, std::strlen(signal)) > 0);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        REQUIRE(std::holds_alternative<sse::events::EvCleanComplete>(event));
        CHECK(std::get<sse::events::EvCleanComplete>(event).sectorId == 3);
    }

    SECTION("Inbound hardware interrupt trips E-Stop flag and trims whitespace") {
        CHECK_FALSE(sse::core::IsEstopActive());

        const char* interrupt = "E limit_switch_hit\n";
        REQUIRE(::write(pty.masterFd, interrupt, std::strlen(interrupt)) > 0);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(sse::core::IsEstopActive());
        REQUIRE(std::holds_alternative<sse::events::EvEmergencyStop>(event));
        CHECK(std::get<sse::events::EvEmergencyStop>(event).reason == "limit_switch_hit");
    }

    SECTION("Self-test ping and ready handshake") {
        driver.requestSelfTest();
        char buf[16] = {0};
        ssize_t n = ::read(pty.masterFd, buf, sizeof(buf) - 1);
        REQUIRE(n > 0);
        CHECK(std::string(buf, static_cast<std::size_t>(n)) == "P\n");

        const char* readySig = "R\n";
        REQUIRE(::write(pty.masterFd, readySig, std::strlen(readySig)) > 0);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvBootHardwareReady>(event));
    }
}
